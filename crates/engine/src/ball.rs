//! Flight and bounce of a soft foam ball.

use crate::*;

pub const RADIUS: f64 = 0.05;
const AIR: f64 = 1.2;
const G: f64 = 9.81;

/// What a ball is. The computer only knows the typical values; every real ball differs a little.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ball {
    pub mass: f64,
    /// Smooth sphere between Reynolds 10 000 and 200 000: close to 0.47.
    pub drag: f64,
    /// Speed after a bounce over speed before.
    pub bounce: f64,
    pub grip: f64,
    /// Factor on the sideways force of a spinning ball.
    pub lift: f64,
}

impl Default for Ball {
    fn default() -> Self {
        Self { mass: 0.030, drag: 0.47, bounce: 0.65, grip: 0.5, lift: 1.0 }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flight {
    pub p: V3,
    pub v: V3,
    /// Spin in rad/s.
    pub w: V3,
}

impl Ball {
    pub fn accel(&self, v: V3, w: V3) -> V3 {
        let speed = len(v);
        let area = std::f64::consts::PI * RADIUS * RADIUS;
        let q = 0.5 * AIR * area / self.mass;
        let mut a = mul(v, -q * self.drag * speed);
        a[2] -= G;
        let side = cross(w, v);
        let s = len(side);
        if s > 1e-9 && speed > 1e-6 {
            // Lift of a spinning sphere, 1 / (2 + v / (r w)): a common fit for sports balls.
            let spin = RADIUS * s / speed;
            let c = self.lift / (2.0 + speed / spin.max(1e-9));
            a = add(a, mul(side, q * c * speed * speed / s));
        }
        a
    }

    /// One step of Runge and Kutta, second order, with a bounce on the floor if there is one.
    pub fn step(&self, f: &mut Flight, dt: f64) -> bool {
        let a = self.accel(f.v, f.w);
        let mid = add(f.v, mul(a, 0.5 * dt));
        let b = self.accel(mid, f.w);
        let before = *f;
        f.p = add(f.p, mul(mid, dt));
        f.v = add(f.v, mul(b, dt));
        if f.p[2] >= RADIUS || f.v[2] >= 0.0 {
            return false;
        }
        // Back to the moment of the touch, bounce, and on for the rest of the step.
        let part = ((before.p[2] - RADIUS) / (before.p[2] - f.p[2]).max(1e-12)).clamp(0.0, 1.0);
        f.p = add(before.p, mul(sub(f.p, before.p), part));
        f.p[2] = RADIUS;
        f.v = add(before.v, mul(sub(f.v, before.v), part));
        self.touch(f);
        let rest = dt * (1.0 - part);
        f.p = add(f.p, mul(f.v, rest));
        f.v = add(f.v, mul(self.accel(f.v, f.w), rest));
        true
    }

    /// The floor turns the ball around, and friction trades speed for spin.
    fn touch(&self, f: &mut Flight) {
        let down = -f.v[2];
        f.v[2] = down * self.bounce;
        let slip = [f.v[0] - RADIUS * f.w[1], f.v[1] + RADIUS * f.w[0]];
        let s = slip[0].hypot(slip[1]);
        if s < 1e-9 {
            return;
        }
        // Solid ball: 2/7 of the slip goes into speed when it grips.
        let push = (self.grip * (1.0 + self.bounce) * down).min(s * 2.0 / 7.0) / s;
        f.v[0] -= push * slip[0];
        f.v[1] -= push * slip[1];
        f.w[1] += 2.5 / RADIUS * push * slip[0];
        f.w[0] -= 2.5 / RADIUS * push * slip[1];
    }

    /// Flies until the ball is at `y`. Gives the time, the state there and the bounces, or nothing if it never gets there.
    pub fn until(&self, mut f: Flight, y: f64, dt: f64) -> Option<(f64, Flight, u32)> {
        let (mut t, mut bounces) = (0.0, 0);
        if f.p[1] <= y {
            return Some((0.0, f, 0));
        }
        while t < 4.0 {
            let before = f;
            bounces += u32::from(self.step(&mut f, dt));
            if f.p[1] <= y {
                let k = (before.p[1] - y) / (before.p[1] - f.p[1]);
                f.p = add(before.p, mul(sub(f.p, before.p), k));
                f.p[1] = y;
                return Some((t + k * dt, f, bounces));
            }
            if f.v[1] > -0.3 {
                return None;
            }
            t += dt;
        }
        None
    }

    /// The start with which the ball passes the plane at (x, z). Of several ways the flattest one.
    pub fn aim(&self, from: V3, x: f64, z: f64, speed: f64, w: V3) -> Option<Flight> {
        let d = [x - from[0], from[1] - PLANE_Y];
        let mut side = d[0].atan2(d[1]);
        let mut found = None;
        for _ in 0..6 {
            let start = |up: f64| {
                let v = [side.sin() * up.cos(), -side.cos() * up.cos(), up.sin()];
                Flight { p: from, v: mul(v, speed), w }
            };
            let end = |up: f64| self.until(start(up), PLANE_Y, 2e-3).map(|e| e.1.p);
            let miss = |up: f64| end(up).map(|p| p[2] - z);
            // Between which two angles does the height pass the wanted one?
            let angle = |i: i32| (f64::from(i) * 0.5 - 10.0).to_radians();
            let mut last = miss(angle(0));
            let pair = (1..110).find_map(|i| {
                let now = miss(angle(i));
                let both = matches!((last, now), (Some(a), Some(b)) if a * b <= 0.0).then(|| (angle(i - 1), angle(i), last.unwrap_or(0.0)));
                last = now;
                both
            })?;
            let (mut lo, mut hi, at_lo) = pair;
            for _ in 0..14 {
                let mid = 0.5 * (lo + hi);
                if miss(mid)? * at_lo > 0.0 { lo = mid } else { hi = mid }
            }
            let up = 0.5 * (lo + hi);
            let p = end(up)?;
            found = Some(start(up));
            if (p[0] - x).abs() < 1e-3 {
                break;
            }
            side += (x - p[0]) / d[1];
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_falls_as_fast_as_the_formula_says() {
        // With drag: v = vt tanh(g t / vt)
        let b = Ball::default();
        let vt = (2.0 * b.mass * G / (AIR * std::f64::consts::PI * RADIUS * RADIUS * b.drag)).sqrt();
        let mut f = Flight { p: [0.0, 0.0, 50.0], ..Flight::default() };
        (0..1000).for_each(|_| _ = b.step(&mut f, 1e-3));
        let v = vt * (G / vt).tanh();
        let h = vt * vt / G * (G / vt).cosh().ln();
        assert!((f.v[2] + v).abs() < 1e-4 && (50.0 - f.p[2] - h).abs() < 1e-4, "{} {v}, {} {h}", f.v[2], 50.0 - f.p[2]);
    }

    #[test]
    fn small_steps_change_nothing() {
        let b = Ball::default();
        let s = Flight { p: [0.3, 3.0, 0.2], v: [-1.0, -9.0, 1.0], w: [20.0, 0.0, 30.0] };
        let (t1, e1, n1) = b.until(s, PLANE_Y, 4e-3).unwrap();
        let (t2, e2, n2) = b.until(s, PLANE_Y, 1e-4).unwrap();
        assert!((t1 - t2).abs() < 1e-4 && (e1.p[0] - e2.p[0]).abs() < 1e-3 && len(sub(e1.p, e2.p)) < 1e-2 && n1 == n2, "{e1:?} {e2:?}");
    }

    #[test]
    fn spin_bends_the_right_way_and_bounces_lose_energy() {
        let b = Ball::default();
        let s = Flight { p: [0.0, 3.0, 0.5], v: [0.0, -10.0, 0.0], w: [0.0, 0.0, 40.0] };
        let (_, e, _) = b.until(s, PLANE_Y, 1e-3).unwrap();
        assert!(e.p[0] > 0.02, "the force points along w x v = (400, 0, 0): {e:?}");
        let mut f = Flight { p: [0.0, 0.0, RADIUS + 1e-4], v: [2.0, -5.0, -3.0], w: [0.0; 3] };
        let energy = |f: &Flight| 0.5 * dot(f.v, f.v) + 0.2 * RADIUS * RADIUS * dot(f.w, f.w);
        let e0 = energy(&f);
        assert!(b.step(&mut f, 1e-3));
        assert!(energy(&f) < e0 && f.v[2] > 1.8);
    }

    #[test]
    fn aiming_hits() {
        let b = Ball::default();
        for (x, z, v) in [(0.4, 0.5, 6.0), (-0.45, 0.08, 18.0), (0.0, 0.3, 10.0), (0.44, 0.54, 30.0), (-0.44, 0.12, 4.5)] {
            let s = b.aim([0.2, SHOT_Y, 0.1], x, z, v, [10.0, 0.0, -30.0]).unwrap();
            let (_, e, _) = b.until(s, PLANE_Y, 1e-3).unwrap();
            assert!((e.p[0] - x).abs() < 3e-3 && (e.p[2] - z).abs() < 5e-3 && (len(s.v) - v).abs() < 1e-9, "{e:?}");
        }
        // Without air the highest point that 4.5 m/s can reach at this distance is 25 cm.
        assert!(b.aim([0.2, SHOT_Y, 0.1], -0.44, 0.3, 4.5, [0.0; 3]).is_none());
    }
}
