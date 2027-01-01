//! The net as cloth: knots that hang on each other, pushed by the ball.

use crate::gpu::{Inst, inst};
use glam::{Mat4, Quat, Vec3, vec3};

const DEEP: f32 = 0.322;
const HIGH: f32 = 0.60;
const HALF: f32 = 0.512;
const MESH: f32 = 0.0365;
const DT: f32 = 1.0 / 480.0;

pub struct Net {
    p: Vec<Vec3>,
    old: Vec<Vec3>,
    held: Vec<bool>,
    ties: Vec<(u32, u32, f32)>,
    left: f32,
}

impl Net {
    pub fn new() -> Self {
        let mut n = Self { p: Vec::new(), old: Vec::new(), held: Vec::new(), ties: Vec::new(), left: 0.0 };
        // One sheet around the back: left side, back, right side. One sheet on top.
        let around = 2.0 * DEEP + 2.0 * HALF;
        let (cols, rows) = ((around / MESH).round() as usize, (HIGH / MESH).round() as usize);
        let sheet = |s: f32, z: f32| {
            let y = -0.018;
            if s < DEEP {
                vec3(-HALF, y - s, z)
            } else if s < DEEP + 2.0 * HALF {
                vec3(-HALF + s - DEEP, y - DEEP, z)
            } else {
                vec3(HALF, y - DEEP + (s - DEEP - 2.0 * HALF), z)
            }
        };
        n.sheet(
            cols,
            rows,
            |i, j| sheet(around * i as f32 / cols as f32, HIGH * j as f32 / rows as f32),
            |i, j, c, r| i == 0 || i == c || j == r || (j == 0 && i % 4 == 0),
        );
        let (tc, tr) = ((2.0 * HALF / MESH).round() as usize, (DEEP / MESH).round() as usize);
        n.sheet(
            tc,
            tr,
            |i, j| vec3(-HALF + 2.0 * HALF * i as f32 / tc as f32, -0.018 - DEEP * j as f32 / tr as f32, HIGH),
            |i, j, c, r| i == 0 || i == c || j == 0 || j == r,
        );
        for _ in 0..900 {
            n.step(None);
        }
        n
    }

    fn sheet(&mut self, cols: usize, rows: usize, at: impl Fn(usize, usize) -> Vec3, held: impl Fn(usize, usize, usize, usize) -> bool) {
        let first = self.p.len();
        for j in 0..=rows {
            for i in 0..=cols {
                self.p.push(at(i, j));
                self.held.push(held(i, j, cols, rows));
            }
        }
        self.old = self.p.clone();
        let id = |i: usize, j: usize| (first + j * (cols + 1) + i) as u32;
        for j in 0..=rows {
            for i in 0..=cols {
                for (a, b) in [(i + 1, j), (i, j + 1)] {
                    if a <= cols && b <= rows {
                        let d = self.p[id(i, j) as usize].distance(self.p[id(a, b) as usize]);
                        // A little loose, as nets are
                        self.ties.push((id(i, j), id(a, b), d * 1.05));
                    }
                }
            }
        }
    }

    fn step(&mut self, ball: Option<(Vec3, f32)>) {
        for i in 0..self.p.len() {
            if self.held[i] {
                continue;
            }
            let v = (self.p[i] - self.old[i]) * 0.993;
            self.old[i] = self.p[i];
            self.p[i] += v - Vec3::Z * 9.81 * DT * DT;
        }
        for _ in 0..5 {
            for (a, b, l) in &self.ties {
                let (a, b) = (*a as usize, *b as usize);
                let d = self.p[b] - self.p[a];
                let len = d.length();
                if len > *l {
                    let (wa, wb) = (f32::from(!self.held[a]), f32::from(!self.held[b]));
                    if wa + wb > 0.0 {
                        let c = d * ((len - l) / len / (wa + wb));
                        self.p[a] += c * wa;
                        self.p[b] -= c * wb;
                    }
                }
            }
            if let Some((c, r)) = ball {
                for i in 0..self.p.len() {
                    let d = self.p[i] - c;
                    if !self.held[i] && d.length_squared() < r * r {
                        self.p[i] = c + d.normalize_or(Vec3::NEG_Y) * r;
                    }
                }
            }
        }
        for p in &mut self.p {
            p.z = p.z.max(0.003);
        }
    }

    /// Goes on by `dt` seconds with the ball moving from one place to another.
    pub fn run(&mut self, dt: f32, from: Vec3, to: Vec3, r: f32) {
        self.left += dt.min(0.1);
        let n = (self.left / DT) as usize;
        for k in 0..n {
            let c = from.lerp(to, (k + 1) as f32 / n as f32);
            self.step((c.y < 0.1).then_some((c, r)));
        }
        self.left -= n as f32 * DT;
    }

    /// How far the net is pushed back behind its frame near a place. The ball feels this as a force.
    pub fn draw(&self, thread: usize, knot: usize, out: &mut [Vec<Inst>]) {
        const C: [f32; 3] = [0.72, 0.73, 0.74];
        for (a, b, _) in &self.ties {
            let (a, b) = (self.p[*a as usize], self.p[*b as usize]);
            let d = b - a;
            let l = d.length().max(1e-6);
            let m = Mat4::from_scale_rotation_translation(vec3(0.0011, 0.0011, l), Quat::from_rotation_arc(Vec3::Z, d / l), a);
            out[thread].push(inst(m, C, 0.0, 0.75, 0.0, 0, 0));
        }
        for p in &self.p {
            out[knot].push(inst(Mat4::from_translation(*p) * Mat4::from_scale(Vec3::splat(0.0021)), C, 0.0, 0.75, 0.0, 0, 0));
        }
    }

    pub fn threads(&self) -> usize {
        self.ties.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_hangs_still_and_gives_way_to_a_ball() {
        let mut n = Net::new();
        let before = n.p.clone();
        n.run(0.05, Vec3::Y, Vec3::Y, 0.05);
        let most = n.p.iter().zip(&before).map(|(a, b)| a.distance(*b)).fold(0.0, f32::max);
        assert!(most < 0.02, "{most}");
        let at = vec3(0.0, -0.36, 0.3);
        n.run(0.05, vec3(0.0, -0.2, 0.3), at, 0.05);
        assert!(n.p.iter().zip(&n.held).filter(|(_, h)| !**h).all(|(p, _)| p.distance(at) > 0.045));
        assert!(n.p.iter().any(|p| p.y < -0.385), "pushed back");
        assert!(n.p.iter().all(|p| p.is_finite() && p.length() < 2.0));
    }
}
