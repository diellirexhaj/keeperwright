//! Where will the ball cross, and how sure is that?
//!
//! Every picture gives three numbers: left-right, up-down and size. With each new one, a whole flight is fitted to all
//! pictures so far: place and speed at the first picture, two spins, and how much too large the ball looks, because the
//! light is a little different every day. The fit starts from several guesses, because a ball that bounces and one that
//! does not can look the same for a while. As long as more than one answer fits, all of them count, and the prediction
//! says that it is not sure.
//!
//! A Kalman filter was here before. It keeps one straight line instead of the curve, and the kink of a bounce led it to
//! a wrong path of which it was very sure. `cargo run --release --example prediction` measures both kinds of shots.

use crate::ball::{Ball, Flight, RADIUS};
use crate::vision::{Camera, Noise, Seen};
use crate::*;

const N: usize = 9;
type Vec9 = [f64; N];
type Mat9 = [[f64; N]; N];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Forecast {
    /// Seconds from the moment of the last picture.
    pub left: f64,
    pub x: f64,
    pub z: f64,
    /// One standard deviation of x.
    pub sigma: f64,
    pub bounces: u32,
}

/// What one picture said.
#[derive(Clone, Debug)]
struct Mark {
    t: f64,
    cam: Camera,
    seen: Seen,
    noise: Noise,
    /// How many pictures this one stands for
    weight: f64,
}

/// One answer that fits.
#[derive(Clone, Debug)]
struct Lane {
    s: Vec9,
    p: Mat9,
    cost: f64,
}

#[derive(Clone, Debug)]
pub struct Filter {
    ball: Ball,
    /// Moment of the first picture, and of the newest
    t0: f64,
    pub t: f64,
    prior: Vec9,
    /// Inverse of the spread of the prior
    known: Mat9,
    marks: Vec<Mark>,
    lanes: Vec<Lane>,
    /// Unknown forces, as the spread of the speed per square root of a second.
    pub drift: f64,
    pub pictures: u32,
}

fn flight(s: &Vec9) -> Flight {
    Flight { p: [s[0], s[1], s[2].max(RADIUS)], v: [s[3], s[4], s[5]], w: [s[7], 0.0, s[6]] }
}

const NUDGE: Vec9 = [1e-3, 1e-3, 1e-3, 1e-2, 1e-2, 1e-2, 0.5, 0.5, 1e-3];
/// Longest step of the flight
const STEP: f64 = 4e-3;
/// So many pictures are kept. Then every second old one goes, and its neighbour counts twice.
const MOST: usize = 40;

/// Inverse of a symmetric positive matrix, by Gauss and Jordan.
fn inverse(a: &Mat9) -> Option<Mat9> {
    let mut a = *a;
    let mut b = [[0.0; N]; N];
    for (i, row) in b.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for c in 0..N {
        let p = (c..N).max_by(|i, j| a[*i][c].abs().total_cmp(&a[*j][c].abs()))?;
        a.swap(c, p);
        b.swap(c, p);
        let d = a[c][c];
        if d.abs() < 1e-300 || !d.is_finite() {
            return None;
        }
        for k in 0..N {
            a[c][k] /= d;
            b[c][k] /= d;
        }
        for i in (0..N).filter(|i| *i != c) {
            let f = a[i][c];
            for k in 0..N {
                a[i][k] -= f * a[c][k];
                b[i][k] -= f * b[c][k];
            }
        }
    }
    Some(b)
}

fn times(m: &Mat9, v: &Vec9) -> Vec9 {
    std::array::from_fn(|i| (0..N).map(|k| m[i][k] * v[k]).sum())
}

impl Filter {
    /// Starts with the first picture. The ball lies on the line from which the shots come, give or take 6 cm.
    pub fn start(cam: &Camera, seen: &Seen, noise: &Noise, t: f64, drift: f64) -> Self {
        let ray = sub(cam.back(seen, 1.0), cam.at);
        let k = (SHOT_Y - 0.05 - cam.at[1]) / ray[1];
        let p = add(cam.at, mul(ray, k));
        let speed = 14.0;
        // Most shots go somewhere into the goal.
        let left = (p[1] - PLANE_Y) / speed;
        let prior = [p[0], p[1], p[2].max(RADIUS), -p[0] / left, -speed, 1.5, 0.0, 0.0, 0.0];
        let mut m = [[0.0; N]; N];
        // The error along the ray moves all three numbers together.
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = 0.10f64.powi(2) * ray[i] * ray[j] / (ray[1] * ray[1]);
            }
            m[i][i] += 0.02f64.powi(2);
        }
        for (i, sd) in [2.6, 7.0, 3.0, 20.0, 20.0, noise.light].into_iter().enumerate() {
            m[i + 3][i + 3] = sd * sd;
        }
        let known = inverse(&m).unwrap_or([[0.0; N]; N]);
        let lanes = [0.2, 2.5, 6.0].map(|up| {
            let mut s = prior;
            s[5] = up;
            Lane { s, p: m, cost: 0.0 }
        });
        Self { ball: Ball::default(), t0: t, t, prior, known, marks: Vec::new(), lanes: lanes.to_vec(), drift, pictures: 0 }
    }

    /// The answer that fits best.
    fn best(&self) -> &Lane {
        &self.lanes[0]
    }

    fn fly(&self, f: &mut Flight, dt: f64) -> u32 {
        let n = (dt / STEP).ceil().max(1.0);
        (0..n as usize).map(|_| u32::from(self.ball.step(f, dt / n))).sum()
    }

    /// Place and speed at the newest picture.
    pub fn flight(&self) -> Flight {
        let mut f = flight(&self.best().s);
        if self.t > self.t0 {
            self.fly(&mut f, self.t - self.t0);
        }
        f
    }

    pub fn go_to(&mut self, t: f64) {
        self.t = self.t.max(t);
    }

    /// Where the pictures should show the ball, for one flight.
    fn views(&self, s: &Vec9) -> Option<Vec<[f64; 3]>> {
        let mut f = flight(s);
        let mut t = self.t0;
        self.marks
            .iter()
            .map(|m| {
                if m.t > t {
                    self.fly(&mut f, m.t - t);
                    t = m.t;
                }
                m.cam.project(f.p).map(|z| [z.u, z.v, z.r * (1.0 + s[8])])
            })
            .collect()
    }

    /// How surely each number of a picture is known. Old pictures count less: the air may have moved the ball since.
    fn trust(&self) -> Vec<[f64; 3]> {
        self.marks
            .iter()
            .map(|m| {
                let r = m.seen.r;
                let moved = self.drift * ((self.t - m.t).powi(3) / 3.0).sqrt() * r / RADIUS;
                let place = m.weight / (m.noise.place.powi(2) + moved * moved);
                [place, place, m.weight / (m.noise.radius * r).powi(2)]
            })
            .collect()
    }

    fn cost(&self, s: &Vec9, views: &[[f64; 3]], trust: &[[f64; 3]]) -> f64 {
        let d: Vec9 = std::array::from_fn(|i| s[i] - self.prior[i]);
        let q = times(&self.known, &d);
        let mut c: f64 = (0..N).map(|i| d[i] * q[i]).sum();
        for ((m, v), w) in self.marks.iter().zip(views).zip(trust) {
            let seen = [m.seen.u, m.seen.v, m.seen.r];
            c += (0..3).map(|k| w[k] * (seen[k] - v[k]).powi(2)).sum::<f64>();
        }
        c
    }

    /// Gauss and Newton, with a brake for steps that make it worse.
    fn fit(&self, lane: &Lane, trust: &[[f64; 3]], rounds: usize) -> Option<Lane> {
        let mut s = lane.s;
        let mut views = self.views(&s)?;
        let mut cost = self.cost(&s, &views, trust);
        let mut brake = 1e-3;
        let mut p = lane.p;
        for _ in 0..rounds {
            let mut a = self.known;
            let d: Vec9 = std::array::from_fn(|i| self.prior[i] - s[i]);
            let mut b = times(&self.known, &d);
            let side: Vec<Vec<[f64; 3]>> = (0..N)
                .map(|j| {
                    let mut q = s;
                    q[j] += NUDGE[j];
                    self.views(&q)
                })
                .collect::<Option<_>>()?;
            for (n, m) in self.marks.iter().enumerate() {
                let seen = [m.seen.u, m.seen.v, m.seen.r];
                for k in 0..3 {
                    let h: Vec9 = std::array::from_fn(|j| (side[j][n][k] - views[n][k]) / NUDGE[j]);
                    let (w, gap) = (trust[n][k], seen[k] - views[n][k]);
                    for i in 0..N {
                        b[i] += w * h[i] * gap;
                        for j in 0..N {
                            a[i][j] += w * h[i] * h[j];
                        }
                    }
                }
            }
            p = inverse(&a)?;
            let before = cost;
            for _ in 0..4 {
                let mut braked = a;
                for (i, row) in braked.iter_mut().enumerate() {
                    row[i] *= 1.0 + brake;
                }
                let step = times(&inverse(&braked)?, &b);
                let mut next: Vec9 = std::array::from_fn(|i| s[i] + step[i]);
                next[2] = next[2].max(RADIUS);
                // A shot always comes closer.
                next[4] = next[4].min(-1.0);
                if let Some(v) = self.views(&next) {
                    let c = self.cost(&next, &v, trust);
                    if c <= cost {
                        (s, views, cost) = (next, v, c);
                        brake *= 0.1;
                        break;
                    }
                }
                brake = (brake * 20.0).min(1e6);
            }
            if before - cost < 1e-3 * (1.0 + cost) {
                break;
            }
        }
        Some(Lane { s, p, cost })
    }

    /// Takes in one picture.
    pub fn look(&mut self, cam: &Camera, seen: &Seen, noise: &Noise) {
        self.marks.push(Mark { t: self.t, cam: *cam, seen: *seen, noise: *noise, weight: 1.0 });
        self.pictures += 1;
        if self.marks.len() > MOST {
            // The first and the newest ones stay as they are.
            let mut k = 1;
            while k + 9 < self.marks.len() {
                self.marks[k].weight += self.marks[k + 1].weight;
                self.marks.remove(k + 1);
                k += 1;
            }
        }
        let trust = self.trust();
        let rounds = if self.pictures < 6 { 6 } else { 3 };
        let mut lanes: Vec<Lane> = self.lanes.iter().filter_map(|l| self.fit(l, &trust, rounds)).collect();
        if lanes.is_empty() {
            return;
        }
        lanes.sort_by(|a, b| a.cost.total_cmp(&b.cost));
        let mut kept: Vec<Lane> = Vec::new();
        for l in lanes {
            let same = |k: &Lane| (0..6).all(|i| (l.s[i] - k.s[i]).abs() < 0.3 * l.p[i][i].max(0.0).sqrt() + 1e-6);
            let far = kept.first().is_some_and(|k| l.cost > k.cost + 16.0);
            if !far && !kept.iter().any(same) {
                kept.push(l);
            }
        }
        self.lanes = kept;
    }

    /// Flies one answer ahead to the line.
    fn ahead(&self, lane: &Lane) -> Option<Forecast> {
        let run = |s: &Vec9| self.ball.until(flight(s), PLANE_Y, STEP);
        let (all, end, _) = run(&lane.s)?;
        let mut g = [0.0; N];
        for j in 0..N {
            let mut s = lane.s;
            s[j] += NUDGE[j];
            g[j] = (run(&s)?.1.p[0] - end.p[0]) / NUDGE[j];
        }
        let q = times(&lane.p, &g);
        let var: f64 = (0..N).map(|i| g[i] * q[i]).sum();
        let mut now = flight(&lane.s);
        if self.t > self.t0 {
            self.fly(&mut now, self.t - self.t0);
        }
        let bounces = self.ball.until(now, PLANE_Y, STEP).map_or(0, |e| e.2);
        let left = all - (self.t - self.t0);
        // What may still happen on the way, and 5 % of the sideways speed for every bounce.
        let still = self.drift * self.drift * left.max(0.0).powi(3) / 3.0 + f64::from(bounces) * (0.05 * now.v[0] * left).powi(2);
        Some(Forecast { left, x: end.p[0], z: end.p[2], sigma: (var.max(0.0) + still).sqrt(), bounces })
    }

    /// Where the ball will cross. Several answers that fit make the prediction less sure.
    pub fn forecast(&self) -> Option<Forecast> {
        let least = self.best().cost;
        let all: Vec<(f64, Forecast)> = self.lanes.iter().filter_map(|l| Some(((-0.5 * (l.cost - least)).exp(), self.ahead(l)?))).collect();
        let sum: f64 = all.iter().map(|a| a.0).sum();
        let first = all.first()?.1;
        let x = all.iter().map(|(w, f)| w * f.x).sum::<f64>() / sum;
        let var = all.iter().map(|(w, f)| w * (f.sigma * f.sigma + (f.x - x).powi(2))).sum::<f64>() / sum;
        Some(Forecast { x, sigma: var.sqrt(), ..first })
    }
}
