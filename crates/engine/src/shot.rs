//! One shot from the kick to the line, with everything in between.

use crate::ball::{Ball, Flight};
use crate::design::Design;
use crate::drive::{DT, Drive};
use crate::filter::{Filter, Forecast};
use crate::rng::Rng;
use crate::vision::{Camera, Noise, detect, expose, measure};
use crate::*;
use keeperwright_control::{Inputs, Keeper, RATE};

/// What is kicked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Kick {
    pub start: Flight,
    pub ball: Ball,
    pub seed: u64,
}

impl Kick {
    /// A shot with a chosen place and speed. The ball itself is a little different every time.
    pub fn at(x: f64, z: f64, speed: f64, spin: [f64; 2], from: V3, seed: u64) -> Option<Self> {
        let mut r = Rng::new(seed ^ 0xba11);
        let n = Ball::default();
        let ball = Ball {
            mass: n.mass * (1.0 + 0.03 * r.normal()),
            drag: n.drag * (1.0 + 0.06 * r.normal()),
            bounce: (n.bounce + 0.04 * r.normal()).clamp(0.4, 0.85),
            grip: (n.grip + 0.1 * r.normal()).clamp(0.15, 0.9),
            lift: 1.0 + 0.15 * r.normal(),
        };
        let start = ball.aim(from, x, z, speed, [spin[0], 0.0, spin[1]])?;
        Some(Self { start, ball, seed })
    }

    /// Anywhere into the goal, with a speed between the two.
    pub fn random(seed: u64, slow: f64, fast: f64) -> Self {
        let mut r = Rng::new(seed);
        loop {
            let (x, z) = (r.range(-0.44, 0.44), r.range(0.06, 0.54));
            let from = [r.range(-0.55, 0.55), SHOT_Y + r.range(-0.05, 0.05), r.range(0.05, 0.25)];
            let spin = [15.0 * r.normal(), 20.0 * r.normal()].map(|s| s.clamp(-45.0, 45.0));
            let speed = r.range(slow, fast);
            if let Some(k) = Self::at(x, z, speed, spin, from, seed) {
                return k;
            }
        }
    }

    pub fn speed(&self) -> f64 {
        len(self.start.v)
    }
}

/// How a shot ended, and if it went in, why.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Outcome {
    Saved,
    /// Even with the right place from the first picture on, this machine is too slow.
    Impossible,
    /// The machine could have made it, but it knew the place too late.
    Late,
    /// It was in time, at the wrong place.
    Wrong,
}

/// A line of the recording, every millisecond.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    pub t: f64,
    pub ball: V3,
    pub target: f64,
    pub plan: f64,
    pub x: f64,
    pub v: f64,
    pub amps: f64,
    pub volts: f64,
    pub belt: f64,
}

/// A prediction, with the moment at which it was ready.
#[derive(Clone, Copy, Debug)]
pub struct Guess {
    pub taken: f64,
    pub ready: f64,
    pub cast: Forecast,
    /// The state behind it, to draw the path.
    pub flight: Flight,
}

/// Moments in seconds after the kick.
#[derive(Clone, Copy, Debug, Default)]
pub struct Moments {
    /// First picture with the ball in flight.
    pub picture: f64,
    /// It is in the computer.
    pub arrived: f64,
    /// The prediction is sure enough to go.
    pub sure: f64,
    /// The chip has the order.
    pub order: f64,
    /// The motor has half of its current.
    pub current: f64,
    /// The carriage has moved a millimetre.
    pub moving: f64,
    /// The blocker covers the place, until the end.
    pub there: Option<f64>,
    /// The ball is at the line.
    pub ball: f64,
}

#[derive(Clone, Debug)]
pub struct Record {
    pub outcome: Outcome,
    /// Where the ball crosses.
    pub x: f64,
    pub z: f64,
    /// Middle of the blocker at that moment.
    pub keeper: f64,
    pub moments: Moments,
    pub guesses: Vec<Guess>,
    pub samples: Vec<Sample>,
    pub after: Flight,
    pub energy: f64,
}

/// A machine with its measured camera noise, ready for many shots.
#[derive(Clone, Debug)]
pub struct Rig {
    pub design: Design,
    pub cams: Vec<Camera>,
    pub noise: Vec<Noise>,
}

/// Time of the detector, the filter and the cable to the chip.
pub const THINK: f64 = 2.0e-3;
pub const CABLE: f64 = 0.4e-3;

impl Rig {
    pub fn new(design: &Design) -> Self {
        let cams: Vec<Camera> = (0..design.cameras).map(|i| Camera::mounted(design.camera(), i, design.cameras)).collect();
        let noise = cams.iter().map(|c| measure(c, design.camera())).collect();
        Self { design: design.clone(), cams, noise }
    }

    fn keeper(&self) -> Keeper {
        let d = &self.design;
        Keeper::new(d.limits(), d.plant(), d.control_gains()).ready()
    }

    /// The earliest possible moment at which a picture can lead to an order.
    pub fn delay(&self) -> f64 {
        let c = self.design.camera();
        0.5 * c.exposure + c.transfer + THINK + CABLE
    }

    pub fn play(&self, kick: &Kick, record: bool) -> Record {
        let d = &self.design;
        let kind = d.camera();
        let mut rng = Rng::new(kick.seed ^ 0x0ca3);
        let (t_ball, end, _) = kick.ball.until(kick.start, PLANE_Y, 1e-3).unwrap_or((4.0, kick.start, 0));
        let mut path = Vec::with_capacity((t_ball / 1e-3) as usize + 4);
        let mut f = kick.start;
        for _ in 0..(t_ball / 1e-3) as usize + 3 {
            path.push(f.p);
            kick.ball.step(&mut f, 1e-3);
        }
        let place = |t: f64| {
            let k = (t / 1e-3).max(0.0);
            let i = (k as usize).min(path.len() - 2);
            add(path[i], mul(sub(path[i + 1], path[i]), k - i as f64))
        };

        // Pictures and predictions. They do not depend on the motor.
        let first = rng.unit() / kind.fps + 0.5 * kind.exposure;
        let shade = 1.0 + 0.04 * rng.normal();
        let mut filter: Option<Filter> = None;
        let mut guesses: Vec<Guess> = Vec::new();
        for k in 0.. {
            let t = first + f64::from(k) / kind.fps;
            let ready = t + self.delay();
            if ready > t_ball {
                break;
            }
            let during: [V3; 5] = std::array::from_fn(|j| place(t + (j as f64 / 4.0 - 0.5) * kind.exposure));
            for (cam, noise) in self.cams.iter().zip(&self.noise) {
                if !cam.sees(during[2]) {
                    continue;
                }
                let Some(seen) = expose(cam, kind, &during, shade, &mut rng).and_then(|w| detect(&w)) else { continue };
                let f = filter.get_or_insert_with(|| Filter::start(cam, &seen, noise, t, d.drift));
                f.go_to(t);
                f.look(cam, &seen, noise);
            }
            if let Some(f) = &filter
                && let Some(cast) = f.forecast()
            {
                guesses.push(Guess { taken: t, ready, cast, flight: f.flight() });
            }
        }

        let run = self.drive(&guesses.iter().map(|g| (g.ready, g.cast.x, g.cast.sigma)).collect::<Vec<_>>(), t_ball, end.p[0], record.then_some(&path));
        let reach = d.reach();
        let hit = |x: f64| (x - end.p[0]).abs() <= reach;
        let outcome = if hit(run.at) {
            Outcome::Saved
        } else {
            let best = self.drive(&[(first + self.delay(), end.p[0], 0.0)], t_ball, end.p[0], None);
            let last = guesses.last().map_or(0.0, |g| g.cast.x);
            match (hit(best.at), hit(last)) {
                (false, _) => Outcome::Impossible,
                (true, true) => Outcome::Late,
                (true, false) => Outcome::Wrong,
            }
        };
        let moments = Moments { picture: first, arrived: first + 0.5 * kind.exposure + kind.transfer, ball: t_ball, ..run.moments };
        Record { outcome, x: end.p[0], z: end.p[2], keeper: run.at, moments, guesses, samples: run.samples, after: end, energy: run.energy }
    }

    /// Chip, motor, belt and carriage, with orders (when, where, how sure).
    fn drive(&self, orders: &[(f64, f64, f64)], t_ball: f64, x: f64, record: Option<&Vec<V3>>) -> Run {
        let d = &self.design;
        let mut keeper = self.keeper();
        let mut m = Drive::new(d);
        let mut out = Run::default();
        let per = (1.0 / f64::from(RATE) / DT).round() as usize;
        let steps = (t_ball / DT).round() as usize;
        let after = if record.is_some() { (0.12 / DT) as usize } else { 0 };
        let (mut next, mut amps, mut going) = (0, 0.0, false);
        let reach = d.reach();
        for k in 0..steps + after {
            let t = k as f64 * DT;
            if k == steps {
                out.at = m.s.x;
            }
            if k % per == 0 {
                while next < orders.len() && orders[next].0 <= t {
                    let (_, place, sigma) = orders[next];
                    if !going && sigma <= d.sure {
                        going = true;
                        out.moments.sure = orders[next].0 - CABLE;
                        out.moments.order = orders[next].0;
                    }
                    keeper.aim(if going { place as f32 } else { 0.0 });
                    next += 1;
                }
                if next == orders.len() || !going {
                    // The computer repeats itself, so the chip knows it is there.
                    keeper.aim(keeper.target());
                }
                amps = f64::from(keeper.step(&Inputs { x: m.s.xm as f32, v: m.s.vm as f32, ..Inputs::default() }));
                if going && out.moments.current == 0.0 && m.s.amps.abs() > 0.5 * d.amps() * d.push {
                    out.moments.current = t;
                }
                if out.moments.moving == 0.0 && m.s.x.abs() > 1e-3 {
                    out.moments.moving = t;
                }
                if k <= steps {
                    let covers = (m.s.x - x).abs() <= reach;
                    out.moments.there = if covers { out.moments.there.or(Some(t)) } else { None };
                }
                if let Some(path) = record {
                    let i = (t / 1e-3).round() as usize;
                    out.samples.push(Sample {
                        t,
                        ball: path[i.min(path.len() - 1)],
                        target: f64::from(keeper.target()),
                        plan: f64::from(keeper.plan.x),
                        x: m.s.x,
                        v: m.s.v,
                        amps: m.s.amps,
                        volts: m.s.volts,
                        belt: m.s.belt,
                    });
                }
            }
            m.step(amps);
            out.energy += (m.s.volts * m.s.amps).max(0.0) * DT;
        }
        if after == 0 {
            out.at = m.s.x;
        }
        out
    }
}

#[derive(Default)]
struct Run {
    at: f64,
    moments: Moments,
    samples: Vec<Sample>,
    energy: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_slow_shot_into_the_corner_is_saved() {
        let rig = Rig::new(&Design::default());
        let k = Kick::at(0.42, 0.3, 6.0, [0.0; 2], [0.0, SHOT_Y, 0.1], 3).unwrap();
        let r = rig.play(&k, true);
        assert_eq!(r.outcome, Outcome::Saved, "{:?} {} {}", r.moments, r.x, r.keeper);
        let m = r.moments;
        assert!(m.picture < m.arrived && m.arrived < m.sure && m.sure < m.order && m.order < m.current && m.there.unwrap() < m.ball, "{m:?}");
    }

    #[test]
    fn the_same_kick_gives_the_same_result() {
        let rig = Rig::new(&Design::default());
        let k = Kick::random(11, 8.0, 14.0);
        let (a, b) = (rig.play(&k, false), rig.play(&k, true));
        assert_eq!((a.keeper, a.outcome), (b.keeper, b.outcome), "recording changes nothing");
    }

    #[test]
    fn nobody_stops_a_shot_that_is_too_fast() {
        let rig = Rig::new(&Design::default());
        let k = Kick::at(-0.44, 0.3, 45.0, [0.0; 2], [0.4, SHOT_Y, 0.1], 3).unwrap();
        assert_eq!(rig.play(&k, false).outcome, Outcome::Impossible);
    }

    #[test]
    fn it_knows_how_sure_it_is() {
        // The true place has to lie within two standard deviations at least 90 times in 100. The fit is too careful with
        // most shots (nearly 90 in 100 within one, where 68 would be exact) and too sure of a few: see docs/prediction.txt.
        let rig = Rig::new(&Design::default());
        let (mut within, mut n) = ([0.0; 2], 0.0);
        for s in 0..300 {
            let r = rig.play(&Kick::random(50_000 + s, 6.0, 14.0), false);
            for g in r.guesses.iter().skip(5).step_by(6) {
                let e = (g.cast.x - r.x).abs() / g.cast.sigma;
                within[0] += f64::from(e < 1.0);
                within[1] += f64::from(e < 2.0);
                n += 1.0;
            }
        }
        let share = within.map(|w| w / n);
        assert!((0.58..0.93).contains(&share[0]) && (0.90..0.995).contains(&share[1]), "{share:?} of {n}");
    }
}
