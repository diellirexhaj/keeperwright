//! The camera, down to the pixels: a small window of the picture is drawn with blur and noise, and a
//! detector finds the ball in it, as it would in a real picture.

use crate::ball::RADIUS;
use crate::design::CameraKind;
use crate::rng::Rng;
use crate::*;

/// A pinhole camera. `turn` has the directions right, down and forward as rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub at: V3,
    pub turn: [V3; 3],
    /// Focal length in pixels.
    pub f: f64,
    pub size: [f64; 2],
}

/// What the detector says: middle and radius in pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seen {
    pub u: f64,
    pub v: f64,
    pub r: f64,
}

/// How much the detector errs, measured with test pictures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Noise {
    pub place: f64,
    /// As a share of the radius, new in every picture.
    pub radius: f64,
    /// Also a share of the radius, but the same in all pictures of a shot: it comes from the light.
    pub light: f64,
}

pub const TILT: f64 = 0.91;
/// On an arm in front of the rail. Straight above the goal, the rail and the head of the keeper would hide the ball.
pub const MAST: V3 = [0.0, 0.25, 1.25];

/// The part of the machine that a camera cannot look through: rail, electronics and crossbar, as one box. The head of the keeper
/// moves and is left out, so a camera behind the rail would see even less than this says.
const BLOCK: [V3; 2] = [[-0.70, -0.30, 0.56], [0.70, 0.14, 0.83]];

/// Does the straight line between two points pass through the machine?
fn blocked(a: V3, b: V3) -> bool {
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let d = b[i] - a[i];
        if d.abs() < 1e-12 {
            if a[i] < BLOCK[0][i] || a[i] > BLOCK[1][i] {
                return false;
            }
            continue;
        }
        let (p, q) = ((BLOCK[0][i] - a[i]) / d, (BLOCK[1][i] - a[i]) / d);
        (from, to) = (from.max(p.min(q)), to.min(p.max(q)));
    }
    from < to
}

impl Camera {
    /// Above the goal, looking at the field. Two cameras stand 0.9 m apart.
    pub fn mounted(kind: &CameraKind, which: usize, of: usize) -> Self {
        let mut at = MAST;
        if of == 2 {
            at[0] = if which == 0 { -0.45 } else { 0.45 };
        }
        let (s, c) = TILT.sin_cos();
        // 62 degrees from top to bottom
        let f = 0.5 * kind.size[1] / 31f64.to_radians().tan();
        Self { at, turn: [[1.0, 0.0, 0.0], [0.0, -s, -c], [0.0, c, -s]], f, size: kind.size }
    }

    /// Right, down, forward.
    pub fn local(&self, p: V3) -> V3 {
        let d = sub(p, self.at);
        self.turn.map(|r| dot(r, d))
    }

    pub fn project(&self, p: V3) -> Option<Seen> {
        let q = self.local(p);
        (q[2] > 0.05).then(|| Seen { u: 0.5 * self.size[0] + self.f * q[0] / q[2], v: 0.5 * self.size[1] + self.f * q[1] / q[2], r: self.f * RADIUS / q[2] })
    }

    pub fn sees(&self, p: V3) -> bool {
        !blocked(self.at, p) && self.project(p).is_some_and(|s| s.u > s.r && s.v > s.r && s.u < self.size[0] - s.r && s.v < self.size[1] - s.r)
    }

    /// The place on the ray through a pixel at a distance along the view.
    pub fn back(&self, s: &Seen, depth: f64) -> V3 {
        let d = [(s.u - 0.5 * self.size[0]) / self.f, (s.v - 0.5 * self.size[1]) / self.f, 1.0];
        add(self.at, mul([0, 1, 2].map(|i| (0..3).map(|k| self.turn[k][i] * d[k]).sum()), depth))
    }
}

/// Largest window: the ball close to a camera with many pixels.
const MOST: usize = 96;

/// A small part of the picture around the ball. Grey values from 0 to 1.
#[derive(Clone, Debug)]
pub struct Window {
    pub n: usize,
    /// Left and upper edge in the picture.
    pub u0: f64,
    pub v0: f64,
    /// Pixels of the window for one pixel of the camera. Below one for very large balls.
    pub scale: f64,
    pub px: Vec<f32>,
}

/// Light of the background and of the ball.
const DARK: f64 = 0.16;
const BRIGHT: f64 = 0.78;

/// Draws the window. `path` are places of the ball during the exposure.
pub fn expose(cam: &Camera, kind: &CameraKind, path: &[V3], shade: f64, rng: &mut Rng) -> Option<Window> {
    let dots: Vec<Seen> = path.iter().filter_map(|p| cam.project(*p)).collect();
    if dots.is_empty() || dots.len() < path.len() {
        return None;
    }
    let mean = |f: fn(&Seen) -> f64| dots.iter().map(f).sum::<f64>() / dots.len() as f64;
    let (u, v, r) = (mean(|s| s.u), mean(|s| s.v), mean(|s| s.r));
    let spread = dots.iter().map(|s| (s.u - u).hypot(s.v - v)).fold(0.0, f64::max);
    let wide = 2.0 * (r + spread + 5.0);
    let scale = (MOST as f64 / wide).min(1.0);
    let n = ((wide * scale).ceil() as usize).min(MOST);
    // The tracker puts the window where it expects the ball, which is never exactly right.
    let u0 = (u - 0.5 * wide + rng.range(-1.5, 1.5)).floor();
    let v0 = (v - 0.5 * wide + rng.range(-1.5, 1.5)).floor();
    let ball = BRIGHT * shade;
    // Electrons for full light. A short exposure collects fewer.
    let full = (9000.0 * kind.exposure / 1e-3).min(10_000.0) * kind.light / (scale * scale);
    let soft = 1.4;
    let mut px = vec![0.0; n * n];
    for j in 0..n {
        for i in 0..n {
            let (x, y) = (u0 + (i as f64 + 0.5) / scale, v0 + (j as f64 + 0.5) / scale);
            let mut cover = 0.0;
            for d in &dots {
                cover += ((d.r - (x - d.u).hypot(y - d.v)) / soft + 0.5).clamp(0.0, 1.0);
            }
            cover /= dots.len() as f64;
            let light = DARK + (ball - DARK) * cover;
            let e = light * full;
            let noise = (e + 36.0).sqrt() * rng.normal();
            px[j * n + i] = (((e + noise) / full * 255.0).round() / 255.0).clamp(0.0, 1.0) as f32;
        }
    }
    Some(Window { n, u0, v0, scale, px })
}

/// Finds the ball: subtract the known background, cut at a quarter of the contrast, take the middle of what is left.
/// Its area gives the radius, and motion blur does not change the sum of the light.
pub fn detect(w: &Window) -> Option<Seen> {
    let contrast = BRIGHT - DARK;
    let (mut s, mut su, mut sv, mut seed) = (0.0, 0.0, 0.0, 0);
    for j in 0..w.n {
        for i in 0..w.n {
            let c = (f64::from(w.px[j * w.n + i]) - DARK) / contrast;
            if c > 0.10 {
                s += c;
                su += c * (i as f64 + 0.5);
                sv += c * (j as f64 + 0.5);
                seed += usize::from(c > 0.3);
            }
        }
    }
    (seed >= 6).then(|| Seen { u: w.u0 + su / s / w.scale, v: w.v0 + sv / s / w.scale, r: (s / std::f64::consts::PI).sqrt() / w.scale })
}

/// Takes test pictures with known places and compares. This is what a calibration does on the real machine.
pub fn measure(cam: &Camera, kind: &CameraKind) -> Noise {
    let mut rng = Rng::new(0xca11);
    let (mut place, mut radius, mut light, mut n) = (0.0, 0.0, 0.0, 0.0);
    for _ in 0..240 {
        let p = [rng.range(-0.6, 0.6), rng.range(0.6, 2.0), rng.range(0.1, 0.6)];
        let v = [rng.range(-1.0, 1.0), rng.range(-24.0, -5.0), rng.range(-2.0, 2.0)];
        let path: Vec<V3> = (0..5).map(|k| add(p, mul(v, (k as f64 / 4.0 - 0.5) * kind.exposure))).collect();
        let shade = 1.0 + 0.04 * rng.normal();
        let mut look = |shade| expose(cam, kind, &path, shade, &mut rng).and_then(|w| detect(&w));
        let (Some(t), Some(s), Some(other)) = (cam.project(p), look(1.0), look(shade)) else { continue };
        place += 0.5 * ((s.u - t.u).powi(2) + (s.v - t.v).powi(2));
        radius += (s.r / t.r - 1.0).powi(2);
        light += (other.r / t.r - 1.0).powi(2);
        n += 1.0;
    }
    // Both kinds are in the second picture, one of them in the first.
    let (radius, both) = (radius / n, light / n);
    Noise { place: (place / n).sqrt().max(0.05), radius: radius.sqrt().max(0.01), light: (both - radius).max(1e-4).sqrt() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::CAMERAS;

    #[test]
    fn there_and_back() {
        let cam = Camera::mounted(&CAMERAS[2], 0, 1);
        let p = [0.3, 1.5, 0.4];
        let s = cam.project(p).unwrap();
        assert!(len(sub(cam.back(&s, cam.local(p)[2]), p)) < 1e-9);
        // Right, down and forward form a right-handed set, so the picture is not mirrored.
        assert!(len(sub(cross(cam.turn[0], cam.turn[1]), cam.turn[2])) < 1e-12);
        assert!(s.u > 0.5 * cam.size[0]);
    }

    #[test]
    fn every_camera_sees_the_whole_flight() {
        for kind in &CAMERAS {
            let cam = Camera::mounted(kind, 0, 1);
            for p in [[-0.6, 2.05, 0.05], [0.6, 2.05, 0.3], [0.45, 0.6, 0.55], [-0.45, 0.6, 0.05], [0.0, 1.4, 0.7]] {
                assert!(cam.sees(p), "{} {p:?} {:?}", kind.name, cam.project(p));
            }
        }
    }

    #[test]
    fn the_machine_hides_the_ball_from_a_camera_behind_it() {
        let behind = Camera { at: [0.0, -0.35, 1.25], ..Camera::mounted(&CAMERAS[2], 0, 1) };
        assert!(blocked(behind.at, [0.2, 0.6, 0.05]) && !behind.sees([0.2, 0.6, 0.05]));
        assert!(!blocked(behind.at, [0.0, 2.0, 0.05]));
        for x in [-0.45, 0.0, 0.45] {
            assert!(!blocked(MAST, [x, 0.16, 0.05]), "nothing stands in front of the arm");
        }
    }

    #[test]
    fn the_detector_is_better_than_a_pixel() {
        for kind in &CAMERAS {
            let n = measure(&Camera::mounted(kind, 0, 1), kind);
            assert!(n.place < 0.6 && n.radius < 0.06, "{}: {n:?}", kind.name);
        }
    }
}
