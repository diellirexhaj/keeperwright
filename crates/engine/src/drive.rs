//! Driver, motor, belt and carriage. Two masses with a stiff spring between them, 20 000 steps a second.

use crate::design::{BELT_DAMP, BELT_STIFF, Design};

pub const DT: f64 = 5e-5;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// Motor, as metres of belt.
    pub xm: f64,
    pub vm: f64,
    /// Carriage
    pub x: f64,
    pub v: f64,
    pub amps: f64,
    pub volts: f64,
    /// Force in the belt, in newtons.
    pub belt: f64,
}

#[derive(Clone, Debug)]
pub struct Drive {
    pub s: State,
    r: f64,
    mm: f64,
    mc: f64,
    friction: f64,
    kt: f64,
    ohm: f64,
    henry: f64,
    poles: f64,
    most: f64,
    amps: f64,
    decay: f64,
}

impl Drive {
    pub fn new(d: &Design) -> Self {
        let m = d.motor();
        Self {
            s: State::default(),
            r: d.pulley(),
            mm: d.turning(),
            mc: d.carriage(),
            friction: d.friction(),
            kt: m.kt,
            ohm: m.ohm,
            henry: m.henry,
            poles: m.pole_pairs,
            most: 0.95 * d.supply(),
            amps: d.amps(),
            decay: (-m.ohm / m.henry * DT).exp(),
        }
    }

    pub fn step(&mut self, wanted: f64) {
        let s = &mut self.s;
        let w = s.vm / self.r;
        let wanted = wanted.clamp(-self.amps, self.amps);
        // The current controller of the driver: the voltage that brings the current there within three steps,
        // as far as the supply allows. Part of it goes to the turning field.
        let field = self.poles * w * self.henry * s.amps;
        let most = (self.most * self.most - field * field).max(0.0).sqrt();
        let back = self.kt * w;
        let ideal = back + self.ohm * wanted + (wanted - s.amps) * self.henry / (3.0 * DT);
        s.volts = ideal.clamp(-most, most);
        let end = (s.volts - back) / self.ohm;
        s.amps = end + (s.amps - end) * self.decay;
        s.belt = BELT_STIFF * (s.xm - s.x) + BELT_DAMP * (s.vm - s.v);
        s.vm += (self.kt * s.amps / self.r - s.belt) / self.mm * DT;
        s.xm += s.vm * DT;
        // Friction can hold the carriage, but never push it.
        let free = s.v + s.belt / self.mc * DT;
        let hold = self.friction / self.mc * DT;
        s.v = if free.abs() <= hold { 0.0 } else { free - hold * free.signum() };
        s.x += s.v * DT;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::MOTORS;

    #[test]
    fn a_steady_current_gives_newtons_law() {
        let d = Design::default();
        let mut m = Drive::new(&d);
        let n = 600;
        (0..n).for_each(|_| m.step(20.0));
        let force = 20.0 * d.motor().kt / d.pulley() - d.friction();
        let v = force / (d.carriage() + d.turning()) * n as f64 * DT;
        assert!((m.s.v / v - 1.0).abs() < 0.02, "{} {v}", m.s.v);
        assert!((m.s.belt - (force * d.carriage() / (d.carriage() + d.turning()) + d.friction())).abs() < 2.0, "{}", m.s.belt);
    }

    #[test]
    fn it_cannot_run_faster_than_the_voltage_allows() {
        for k in 0..MOTORS.len() {
            let d = Design { motor: k, ..Design::default() };
            let mut m = Drive::new(&d);
            (0..200_000).for_each(|_| m.step(d.amps()));
            let free = 0.95 * d.supply() / d.motor().kt * d.pulley();
            assert!(m.s.v <= free * 1.001 && m.s.v > 0.2 * free, "{}: {} of {free}", d.motor().name, m.s.v);
            assert!(d.top_speed() < free);
        }
    }

    #[test]
    fn friction_holds_a_resting_carriage() {
        let mut m = Drive::new(&Design::default());
        (0..2000).for_each(|_| m.step(1.0));
        assert!(m.s.v == 0.0 && m.s.x.abs() < 1e-4);
    }
}
