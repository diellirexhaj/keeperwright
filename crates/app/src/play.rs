//! A shot on the stage: from the kick over the line, and what the ball does afterwards.

use glam::{Quat, Vec3};
use keeperwright_engine::ball::{Flight, RADIUS};
use keeperwright_engine::design::Design;
use keeperwright_engine::shot::{Kick, Outcome, Record, Rig, Sample};
use keeperwright_engine::{FACE_Y, V3};

use crate::stage::{Ray, Show, v};

/// Seconds that are shown after the ball is at the line.
pub const AFTER: f64 = 0.75;

pub struct Take {
    pub kick: Kick,
    pub record: Record,
    /// The ball after the line, every millisecond.
    after: Vec<V3>,
}

impl Take {
    pub fn new(rig: &Rig, kick: Kick) -> Self {
        let record = rig.play(&kick, true);
        let saved = record.outcome == Outcome::Saved;
        let mut f = record.after;
        if saved {
            // Back off the foam, a little to the side it hit
            f.v = [0.55 * f.v[0] + 6.0 * (record.x - record.keeper), -0.42 * f.v[1], 0.6 * f.v[2]];
        }
        let mut after = vec![f.p];
        for _ in 0..(AFTER / 1e-3) as usize + 2 {
            kick.ball.step(&mut f, 1e-3);
            if !saved {
                caught(&mut f, record.keeper, rig.design.blocker);
            }
            after.push(f.p);
        }
        Self { kick, record, after }
    }

    pub fn end(&self) -> f64 {
        self.record.moments.ball + AFTER
    }

    pub fn sample(&self, t: f64) -> Sample {
        let s = &self.record.samples;
        s[((t / 1e-3).round().max(0.0) as usize).min(s.len() - 1)]
    }

    pub fn ball(&self, t: f64) -> V3 {
        let line = self.record.moments.ball;
        if t < line { self.sample(t).ball } else { self.after[(((t - line) / 1e-3) as usize).min(self.after.len() - 1)] }
    }

    pub fn turned(&self, t: f64) -> Quat {
        let w = v(self.kick.start.w) + Vec3::new(-6.0, 0.0, 0.0);
        Quat::from_scaled_axis(w * t.min(self.record.moments.ball + 0.2) as f32)
    }

    /// The newest prediction that is ready at this time.
    pub fn guess(&self, t: f64) -> Option<usize> {
        self.record.guesses.iter().rposition(|g| g.ready <= t)
    }

    /// Everything that glows: the fan, older predictions behind it, and the places where pictures were taken.
    pub fn show(&self, t: f64, out: &mut Show) {
        out.ball = Some((v(self.ball(t)), self.turned(t)));
        let line = self.record.moments.ball;
        let fade = (1.0 - (t - line) / 0.10).clamp(0.0, 1.0) as f32;
        if fade <= 0.0 {
            return;
        }
        if let Some(n) = self.guess(t) {
            for i in (0..n).rev().step_by(3).take(4).collect::<Vec<_>>().into_iter().rev() {
                let g = &self.record.guesses[i];
                out.rays.push(Ray::new(&g.flight, g.cast.sigma, 0.13 * fade));
            }
            let g = &self.record.guesses[n];
            out.rays.push(Ray::new(&g.flight, g.cast.sigma, 0.95 * fade));
        }
        out.trail = self.record.guesses.iter().filter(|g| g.taken <= t).map(|g| v(self.sample(g.taken).ball)).collect();
    }

    /// Seconds to spare, or how much was missing.
    pub fn spare(&self) -> Option<f64> {
        self.record.moments.there.map(|t| self.record.moments.ball - t)
    }

    pub fn story(&self, d: &Design) -> (String, String) {
        let r = &self.record;
        let m = &r.moments;
        let ms = |t: f64| format!("{:.0} ms", 1e3 * t);
        let off = (r.keeper - r.x).abs() - d.reach();
        match r.outcome {
            Outcome::Saved => (
                "Saved".into(),
                format!("The ball needed {}. The blocker covered the place {} before it arrived.", ms(m.ball), ms(self.spare().unwrap_or(0.0))),
            ),
            Outcome::Impossible => (
                "Goal, too fast for this motor".into(),
                format!(
                    "The ball needed only {}. Even with a perfect prediction from the first picture, this motor would have come too late. It was {:.0} cm short.",
                    ms(m.ball),
                    100.0 * off
                ),
            ),
            Outcome::Late => (
                "Goal: known too late".into(),
                format!("The motor could have made it, but the prediction became sure only after {}. It was {:.0} cm short.", ms(m.sure), 100.0 * off),
            ),
            Outcome::Wrong => {
                ("Goal: wrong place".into(), format!("The blocker was in time, but {:.0} cm beside the ball. The prediction was off.", 100.0 * off))
            }
        }
    }
}

/// The net stops the ball, and the blocker is in the way from behind.
fn caught(f: &mut Flight, keeper: f64, width: f64) {
    const DT: f64 = 1e-3;
    let r = RADIUS;
    let deep = -0.325 + r - f.p[1];
    if deep > 0.0 {
        f.v[1] += (900.0 * deep - 26.0 * f.v[1]) * DT;
        f.v[0] *= 1.0 - 9.0 * DT;
        f.v[2] *= 1.0 - 9.0 * DT;
    }
    if f.p[1] < -r {
        let side = f.p[0].abs() - (0.50 - r);
        if side > 0.0 {
            f.v[0] -= (900.0 * side * f.p[0].signum() + 24.0 * f.v[0]) * DT;
        }
        let top = f.p[2] - (0.585 - r);
        if top > 0.0 {
            f.v[2] -= (900.0 * top + 24.0 * f.v[2]) * DT;
        }
    }
    if f.v[1] > 0.0 && f.p[1] > FACE_Y - 0.10 && (f.p[0] - keeper).abs() < 0.5 * width + r {
        f.v[1] = 0.0;
    }
}
