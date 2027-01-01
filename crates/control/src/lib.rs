//! The part of the goalkeeper that runs on the microcontroller: messages from the computer, a motion
//! planner that can always still stop, the position controller and the safety states. No heap, no
//! standard library, 32-bit numbers. The simulation calls exactly this code.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

pub mod link;

/// Runs this often, in hertz.
pub const RATE: f32 = 1000.0;

/// What the machine may do, in metres and seconds at the carriage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// Furthest place from the middle.
    pub travel: f32,
    pub speed: f32,
    pub accel: f32,
    /// Peak motor current in amperes.
    pub current: f32,
    /// A larger distance between plan and carriage is a fault.
    pub follow_error: f32,
}

/// What the machine is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plant {
    /// Everything that moves, seen at the belt, in kg.
    pub mass: f32,
    /// Newtons at the belt for one ampere.
    pub force_per_amp: f32,
    pub friction: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    /// Speed asked for per metre of error, 1/s.
    pub position: f32,
    /// Force per speed error, as 1/s times the mass.
    pub speed: f32,
}

/// Moves a reference to a target as fast as the limits allow, and stops there. The target may jump at any time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Planner {
    pub x: f32,
    pub v: f32,
    pub a: f32,
}

impl Planner {
    pub fn step(&mut self, target: f32, l: &Limits, dt: f32) {
        let target = if target.is_finite() { target.clamp(-l.travel, l.travel) } else { self.x };
        let gap = target - self.x;
        // The highest speed for the end of this step from which whole braking still ends at the target:
        // what this step covers, (v + w) dt / 2, and then w² / 2a have to fit into the gap.
        let side = if gap < 0.0 { -1.0 } else { 1.0 };
        let half = 0.5 * l.accel * dt;
        let room = half * half + 2.0 * l.accel * gap.abs() - l.accel * dt * self.v * side;
        let wish = (libm::sqrtf(room.max(0.0)) - half).min(l.speed) * side;
        self.a = ((wish - self.v) / dt).clamp(-l.accel, l.accel);
        let v = self.v + self.a * dt;
        self.x += 0.5 * (self.v + v) * dt;
        self.v = v;
        if gap.abs() < 2e-5 && self.v.abs() < l.accel * dt {
            (self.x, self.v, self.a) = (target, 0.0, 0.0);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    EmergencyStop,
    EndSwitch,
    FollowError,
    Overspeed,
    Sensor,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Motor without current. Needs `arm`.
    Off,
    /// Creeps to the end switch to learn where it is.
    Homing,
    Ready,
    /// The computer is silent: drive to the middle and hold.
    Lost,
    /// Motor without current until somebody looked and called `reset`.
    Fault(Fault),
}

/// What the chip reads in every step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    pub x: f32,
    pub v: f32,
    /// The stop button is pressed or its wire is broken.
    pub stop: bool,
    pub left_end: bool,
    pub right_end: bool,
}

/// The computer has to speak at least this often, in steps.
pub const PATIENCE: u32 = 100;
const HOME_SPEED: f32 = 0.08;

#[derive(Clone, Copy, Debug)]
pub struct Keeper {
    pub limits: Limits,
    pub plant: Plant,
    pub gains: Gains,
    pub plan: Planner,
    pub state: State,
    target: f32,
    silent: u32,
    /// Place of the encoder's zero, found by homing.
    zero: f32,
    pub home_at: f32,
}

impl Keeper {
    pub fn new(limits: Limits, plant: Plant, gains: Gains) -> Self {
        Self { limits, plant, gains, plan: Planner::default(), state: State::Off, target: 0.0, silent: 0, zero: 0.0, home_at: -(limits.travel + 0.02) }
    }

    /// Homed and waiting in the middle. For the simulation of single shots.
    pub fn ready(mut self) -> Self {
        self.state = State::Ready;
        self
    }

    pub fn arm(&mut self) {
        if self.state == State::Off {
            self.state = State::Homing;
        }
    }

    /// After a fault. Always homes again, because nobody knows what happened to the machine meanwhile.
    pub fn reset(&mut self) {
        if matches!(self.state, State::Fault(_)) {
            self.state = State::Off;
        }
    }

    /// A new place to go to. Also tells that the computer is alive.
    pub fn aim(&mut self, x: f32) {
        self.silent = 0;
        if x.is_finite() {
            self.target = x;
        }
    }

    pub fn target(&self) -> f32 {
        self.target
    }

    /// One step. Returns the wanted motor current in amperes.
    pub fn step(&mut self, i: &Inputs) -> f32 {
        let dt = 1.0 / RATE;
        let fail = |s: &mut Self, f| {
            s.state = State::Fault(f);
            0.0
        };
        if matches!(self.state, State::Fault(_)) {
            return 0.0;
        }
        if i.stop {
            return fail(self, Fault::EmergencyStop);
        }
        if !(i.x.is_finite() && i.v.is_finite()) {
            return fail(self, Fault::Sensor);
        }
        let x = i.x - self.zero;
        match self.state {
            State::Off | State::Fault(_) => return 0.0,
            State::Homing => {
                if i.left_end {
                    self.zero = i.x - self.home_at;
                    self.plan = Planner { x: self.home_at, v: 0.0, a: 0.0 };
                    self.target = 0.0;
                    self.silent = 0;
                    self.state = State::Ready;
                    return 0.0;
                }
                // Slow and weak: a hand in the way stops it.
                let force = self.plant.mass * self.gains.speed * (-HOME_SPEED - i.v) - self.plant.friction;
                let most = 0.15 * self.limits.current;
                return (force / self.plant.force_per_amp).clamp(-most, most);
            }
            State::Ready | State::Lost => {}
        }
        // Leaving the switch after homing is allowed, driving into it is not.
        if (i.left_end && i.v < -0.1) || (i.right_end && i.v > 0.1) {
            return fail(self, Fault::EndSwitch);
        }
        if i.v.abs() > 1.35 * self.limits.speed + 0.3 {
            return fail(self, Fault::Overspeed);
        }
        self.silent = self.silent.saturating_add(1);
        self.state = if self.silent > PATIENCE { State::Lost } else { State::Ready };
        let (target, limits) = match self.state {
            State::Lost => (0.0, Limits { speed: self.limits.speed * 0.1, accel: self.limits.accel * 0.2, ..self.limits }),
            _ => (self.target, self.limits),
        };
        self.plan.step(target, &limits, dt);
        let error = self.plan.x - x;
        if error.abs() > self.limits.follow_error {
            return fail(self, Fault::FollowError);
        }
        let speed_error = self.plan.v + self.gains.position * error - i.v;
        let moving = (self.plan.v / 0.02).clamp(-1.0, 1.0);
        let force = self.plant.mass * (self.plan.a + self.gains.speed * speed_error) + self.plant.friction * moving;
        (force / self.plant.force_per_amp).clamp(-self.limits.current, self.limits.current)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: Limits = Limits { travel: 0.36, speed: 4.5, accel: 50.0, current: 40.0, follow_error: 0.08 };
    const P: Plant = Plant { mass: 0.9, force_per_amp: 1.9, friction: 4.0 };
    const G: Gains = Gains { position: 60.0, speed: 150.0 };

    fn keeper() -> Keeper {
        Keeper::new(L, P, G)
    }

    #[test]
    fn the_planner_arrives_in_the_shortest_time_and_does_not_overshoot() {
        let mut p = Planner::default();
        let mut n = 0;
        while (p.x, p.v) != (0.3, 0.0) {
            p.step(0.3, &L, 1e-3);
            assert!(p.x <= 0.3 + 1e-4, "{p:?}");
            n += 1;
            assert!(n < 400, "{p:?}");
        }
        let best = 2.0 * (0.3f32 / 50.0).sqrt() * 1000.0;
        assert!((n as f32) < best + 12.0, "{n} steps, {best} is the shortest");
    }

    #[test]
    fn it_can_always_still_stop_before_the_end() {
        // Targets that jump around wildly, also outside the machine and to nonsense
        let mut p = Planner::default();
        let mut s = 7u32;
        let mut target = 0.0;
        for k in 0..400_000 {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            if k % (1 + (s >> 20) % 90) == 0 {
                target = if s.is_multiple_of(97) { f32::NAN } else { ((s >> 8) % 2000) as f32 / 1000.0 - 1.0 };
            }
            p.step(target, &L, 1e-3);
            assert!(p.x.abs() <= L.travel + 3e-4, "{p:?} after {k}");
            assert!(p.v.abs() <= L.speed + 1e-3 && p.a.abs() <= L.accel + 1e-3);
        }
    }

    #[test]
    fn it_homes_then_goes_to_the_middle() {
        let mut k = keeper();
        // The encoder starts at a wrong number: 0.1 m from the switch, but it says 5.
        let (mut place, mut v) = (-0.28f32, 0.0f32);
        assert_eq!(k.step(&Inputs::default()), 0.0);
        k.arm();
        for _ in 0..6000 {
            if k.state == State::Ready {
                k.aim(0.0);
            }
            let i = k.step(&Inputs { x: place + 5.28, v, left_end: place <= -0.38, ..Inputs::default() });
            let f = i * P.force_per_amp;
            let f = if v.abs() < 1e-3 && f.abs() < P.friction { 0.0 } else { f - P.friction * v.signum() };
            v += f / P.mass * 1e-3;
            place += v * 1e-3;
        }
        assert_eq!(k.state, State::Ready);
        assert!(place.abs() < 2e-3, "{place}");
    }

    #[test]
    fn faults_cut_the_current_until_reset() {
        let cases = [
            (Inputs { stop: true, ..Inputs::default() }, Fault::EmergencyStop),
            (Inputs { x: f32::NAN, ..Inputs::default() }, Fault::Sensor),
            (Inputs { x: 0.2, ..Inputs::default() }, Fault::FollowError),
            (Inputs { v: 9.0, ..Inputs::default() }, Fault::Overspeed),
            (Inputs { v: 1.0, right_end: true, ..Inputs::default() }, Fault::EndSwitch),
        ];
        for (input, fault) in cases {
            let mut k = keeper().ready();
            k.aim(0.3);
            assert!(k.step(&Inputs::default()) > 0.0);
            assert_eq!(k.step(&input), 0.0);
            assert_eq!(k.state, State::Fault(fault));
            k.aim(0.3);
            k.arm();
            assert_eq!(k.step(&Inputs::default()), 0.0, "stays off");
            k.reset();
            assert_eq!(k.state, State::Off);
        }
    }

    #[test]
    fn a_silent_computer_brings_it_to_the_middle_slowly() {
        let mut k = keeper().ready();
        k.plan.x = 0.3;
        k.aim(0.3);
        let mut fastest = 0.0f32;
        for _ in 0..3000 {
            let (x, v) = (k.plan.x, k.plan.v);
            k.step(&Inputs { x, v, ..Inputs::default() });
            fastest = fastest.max(k.plan.v.abs());
        }
        assert_eq!(k.state, State::Lost);
        assert!(k.plan.x.abs() < 1e-3 && fastest < 0.5, "{} {fastest}", k.plan.x);
        k.aim(0.1);
        k.step(&Inputs { x: k.plan.x, ..Inputs::default() });
        assert_eq!(k.state, State::Ready);
    }
}
