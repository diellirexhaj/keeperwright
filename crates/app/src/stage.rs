//! Puts the machine, the net, the ball and the prediction into one picture.

use crate::gpu::{Eye, Glow, Scene, inst};
use crate::machine::{MOTOR, Machine, Pose};
use crate::net::Net;
use glam::{Mat4, Quat, Vec3, Vec4, vec3};
use keeperwright_engine::ball::{Ball, Flight, RADIUS};
use keeperwright_engine::{GOAL_H, PLANE_Y, V3};

pub fn v(p: V3) -> Vec3 {
    vec3(p[0] as f32, p[1] as f32, p[2] as f32)
}

/// One prediction to draw.
#[derive(Clone, Debug)]
pub struct Ray {
    pub path: Vec<Vec3>,
    pub sigma: f32,
    pub strength: f32,
}

impl Ray {
    pub fn new(flight: &Flight, sigma: f64, strength: f32) -> Self {
        let ball = Ball::default();
        let mut f = *flight;
        let mut path = vec![v(f.p)];
        for _ in 0..400 {
            ball.step(&mut f, 6e-3);
            path.push(v(f.p));
            if f.p[1] < PLANE_Y || f.v[1] > -0.3 {
                break;
            }
        }
        Self { path, sigma: sigma as f32, strength }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Show {
    pub ball: Option<(Vec3, Quat)>,
    pub rays: Vec<Ray>,
    pub trail: Vec<Vec3>,
    /// Where the shooter aims
    pub cross: Option<(f32, f32, f32)>,
    pub cut: f32,
    pub night: f32,
}

pub const VIOLET: Vec3 = vec3(0.42, 0.16, 1.0);

pub struct Stage {
    pub machine: Machine,
    pub net: Net,
    pub scene: Scene,
}

impl Stage {
    pub fn new() -> Self {
        Self { machine: Machine::new(), net: Net::new(), scene: Scene::default() }
    }

    pub fn build(&mut self, pose: &Pose, show: &Show, eye: &Eye) -> &Scene {
        let s = &mut self.scene;
        self.machine.pose(pose, &mut s.insts);
        s.insts[self.machine.floor].push(inst(Mat4::IDENTITY, [0.016, 0.034, 0.036], 0.0, 0.4, 0.0, 0, 4));
        if pose.apart < 0.02 && pose.only.is_none() {
            self.net.draw(self.machine.thread, self.machine.knot, &mut s.insts);
        }
        if let Some((p, q)) = show.ball {
            let m = Mat4::from_scale_rotation_translation(Vec3::splat(RADIUS as f32), q, p);
            s.insts[self.machine.ball].push(inst(m, [0.86, 0.86, 0.83], 0.0, 0.55, 0.0, 0, 1));
        }
        s.night = show.night;
        s.cuts = cuts(pose, show.cut);
        s.glow.clear();
        for r in &show.rays {
            fan(&mut s.glow, r, eye);
        }
        for (i, p) in show.trail.iter().enumerate() {
            let k = 0.25 + 0.75 * (i + 1) as f32 / show.trail.len() as f32;
            disc(&mut s.glow, *p, 0.0085, vec3(0.30, 0.75, 1.0) * 0.9 * k, eye);
        }
        if let Some((x, z, spread)) = show.cross {
            target(&mut s.glow, vec3(x, PLANE_Y as f32 + 0.002, z), spread);
        }
        s
    }
}

/// Planes that open the parts. `k` from 0 (closed) to 1 (open to the middle).
fn cuts(pose: &Pose, k: f32) -> [Vec4; 4] {
    let plane = |c: Vec3, n: Vec3, r: f32| {
        let n = n.normalize();
        n.extend(-n.dot(c) - r * (1.0 - k) * 1.2)
    };
    if k <= 0.001 {
        return [Vec4::new(0.0, 0.0, 0.0, -1.0); 4];
    }
    [
        plane(MOTOR, vec3(0.35, 0.0, 1.0), 0.032),
        plane(vec3(0.0, -0.35, 1.25), vec3(1.0, 0.12, 0.25), 0.036),
        plane(vec3(pose.x, 0.02, 0.70 + 0.0078), vec3(0.0, 0.0, 1.0), 0.02),
        plane(vec3(0.285, -0.150, 0.78), vec3(0.0, 1.0, 0.7), 0.075),
    ]
}

fn quad(out: &mut Vec<Glow>, p: [Vec3; 4], c: [Vec3; 4]) {
    for i in [0, 1, 2, 0, 2, 3] {
        out.push(Glow { p: p[i].to_array(), c: c[i].to_array() });
    }
}

fn disc(out: &mut Vec<Glow>, at: Vec3, r: f32, c: Vec3, eye: &Eye) {
    let f = (eye.to - eye.at).normalize();
    let a = f.any_orthonormal_vector();
    let b = f.cross(a);
    for i in 0..12 {
        let d = |i: i32| {
            let t = std::f32::consts::TAU * i as f32 / 12.0;
            at + (a * t.cos() + b * t.sin()) * r
        };
        for (p, k) in [(at, 1.0), (d(i), 0.0), (d(i + 1), 0.0)] {
            out.push(Glow { p: p.to_array(), c: (c * k).to_array() });
        }
    }
}

/// The predicted path, as wide as the prediction is unsure.
fn fan(out: &mut Vec<Glow>, r: &Ray, eye: &Eye) {
    let n = r.path.len();
    if n < 2 {
        return;
    }
    const SIDE: usize = 10;
    let wide = (2.6 * r.sigma).min(0.62);
    let along = |i: usize| i as f32 / (n - 1) as f32;
    // The same light over a wider fan is weaker
    let weak = (0.035 / wide.max(0.012)).sqrt().min(1.3);
    for i in 0..n - 1 {
        let (a, b) = (r.path[i], r.path[i + 1]);
        let half = |i: usize| 0.004 + wide * along(i).powf(1.15);
        for k in 0..SIDE {
            let u = |k: usize| k as f32 / SIDE as f32 * 2.0 - 1.0;
            let c = |i: usize, k: usize| VIOLET * (r.strength * weak * (0.45 + 0.75 * along(i)) * (-3.2 * u(k).powi(2)).exp() - 0.035 * r.strength).max(0.0);
            let p = |q: Vec3, i: usize, k: usize| q + Vec3::X * half(i) * u(k);
            quad(out, [p(a, i, k), p(a, i, k + 1), p(b, i + 1, k + 1), p(b, i + 1, k)], [c(i, k), c(i, k + 1), c(i + 1, k + 1), c(i + 1, k)]);
        }
        // The most likely path as a line that faces the viewer
        let side = (b - a).cross(eye.at - a).normalize_or(Vec3::X) * 0.0022;
        let c = vec3(0.80, 0.62, 1.0) * r.strength * 1.5;
        quad(out, [a - side, a + side, b + side, b - side], [c; 4]);
    }
    // A curtain in the goal: how likely every place is
    let end = r.path[n - 1];
    let y = PLANE_Y as f32;
    for k in 0..24 {
        let u = |k: usize| k as f32 / 24.0 * 2.0 - 1.0;
        let c = |k: usize| VIOLET * (r.strength * weak * 1.1 * (-3.4 * u(k).powi(2)).exp() - 0.03 * r.strength).max(0.0);
        let p = |k: usize, z: f32| vec3(end.x + wide * u(k), y, z);
        let top = GOAL_H as f32 - 0.01;
        let mid = end.z.clamp(0.05, top);
        quad(out, [p(k, 0.004), p(k + 1, 0.004), p(k + 1, mid), p(k, mid)], [c(k) * 0.15, c(k + 1) * 0.15, c(k + 1), c(k)]);
        quad(out, [p(k, mid), p(k + 1, mid), p(k + 1, top), p(k, top)], [c(k), c(k + 1), c(k + 1) * 0.15, c(k) * 0.15]);
    }
}

/// Aiming ring on the goal plane.
fn target(out: &mut Vec<Glow>, at: Vec3, spread: f32) {
    let c = vec3(0.35, 1.0, 0.55) * 1.6;
    let ring = |out: &mut Vec<Glow>, r: f32, w: f32, from: f32, to: f32| {
        let n = 40;
        for i in 0..n {
            let p = |i: i32, r: f32| {
                let t = from + (to - from) * i as f32 / n as f32;
                at + vec3(t.cos(), 0.0, t.sin()) * r
            };
            quad(out, [p(i, r - w), p(i + 1, r - w), p(i + 1, r + w), p(i, r + w)], [c; 4]);
        }
    };
    let q = std::f32::consts::FRAC_PI_2;
    for k in 0..4 {
        ring(out, RADIUS as f32 + spread, 0.0022, q * (k as f32 + 0.12), q * (k as f32 + 0.88));
    }
    ring(out, 0.005, 0.0026, 0.0, 4.0 * q);
}
