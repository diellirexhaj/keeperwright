//! Where is the camera? Found from marks whose places are known: posts, crossbar and tape on the floor.

use crate::vision::{Camera, Seen};
use crate::*;

/// Marks that every pitch has: feet and corners of the goal, and four crosses of tape.
pub const MARKS: [(&str, V3); 8] = [
    ("left cross, 0.7 m", [-0.5, 0.7, 0.0]),
    ("right cross, 0.7 m", [0.5, 0.7, 0.0]),
    ("left cross, 1.4 m", [-0.5, 1.4, 0.0]),
    ("right cross, 1.4 m", [0.5, 1.4, 0.0]),
    ("left end of the shot line", [-0.5, 2.0, 0.0]),
    ("right end of the shot line", [0.5, 2.0, 0.0]),
    ("ball on a 40 cm stick, 1 m", [0.0, 1.0, 0.4]),
    ("ball on a 40 cm stick, 1.8 m", [0.3, 1.8, 0.4]),
];

#[derive(Clone, Copy, Debug)]
pub struct Fit {
    pub camera: Camera,
    /// Mean distance between mark and fit in pixels.
    pub error: f64,
    pub rounds: u32,
}

/// Turns the camera around its own axes, small angles.
fn turned(t: &[V3; 3], by: V3) -> [V3; 3] {
    let a = len(by);
    if a < 1e-15 {
        return *t;
    }
    let k = mul(by, 1.0 / a);
    let (s, c) = a.sin_cos();
    // Every column of the matrix is a vector in the camera's own directions.
    let mut out = *t;
    for i in 0..3 {
        let col = [t[0][i], t[1][i], t[2][i]];
        let r = add(add(mul(col, c), mul(cross(k, col), s)), mul(k, dot(k, col) * (1.0 - c)));
        for j in 0..3 {
            out[j][i] = r[j];
        }
    }
    out
}

fn moved(c: &Camera, d: &[f64; 7]) -> Camera {
    Camera { at: add(c.at, [d[0], d[1], d[2]]), turn: turned(&c.turn, [d[3], d[4], d[5]]), f: c.f * d[6].exp(), size: c.size }
}

/// Gauss and Newton with a brake (Levenberg, Marquardt) for place, direction and focal length.
pub fn solve(guess: &Camera, marks: &[(V3, [f64; 2])]) -> Option<Fit> {
    if marks.len() < 4 {
        return None;
    }
    let gaps = |c: &Camera| -> Option<Vec<f64>> {
        let mut out = Vec::with_capacity(2 * marks.len());
        for (p, seen) in marks {
            let Seen { u, v, .. } = c.project(*p)?;
            out.extend([seen[0] - u, seen[1] - v]);
        }
        Some(out)
    };
    let sum = |g: &[f64]| g.iter().map(|e| e * e).sum::<f64>();
    let mut cam = *guess;
    let mut g = gaps(&cam)?;
    let mut brake = 1e-2;
    let mut rounds = 0;
    while rounds < 200 {
        rounds += 1;
        let mut a = [[0.0; 8]; 7];
        let columns: Vec<Vec<f64>> = (0..7)
            .map(|j| {
                let mut d = [0.0; 7];
                d[j] = 1e-6;
                gaps(&moved(&cam, &d)).map(|h| h.iter().zip(&g).map(|(h, g)| (g - h) / 1e-6).collect())
            })
            .collect::<Option<_>>()?;
        for i in 0..7 {
            for j in 0..7 {
                a[i][j] = columns[i].iter().zip(&columns[j]).map(|(x, y)| x * y).sum();
            }
            a[i][i] *= 1.0 + brake;
            a[i][i] += 1e-9;
            a[i][7] = columns[i].iter().zip(&g).map(|(x, y)| x * y).sum();
        }
        let d = gauss(a)?;
        let next = moved(&cam, &d);
        match gaps(&next) {
            Some(h) if sum(&h) < sum(&g) => {
                let small = sum(&g) - sum(&h) < 1e-12 * sum(&g).max(1e-12);
                (cam, g) = (next, h);
                brake = (brake * 0.3f64).max(1e-9);
                if small {
                    break;
                }
            }
            _ => {
                brake *= 5.0;
                if brake > 1e9 {
                    break;
                }
            }
        }
    }
    Some(Fit { camera: cam, error: (sum(&g) / marks.len() as f64).sqrt(), rounds })
}

fn gauss(mut a: [[f64; 8]; 7]) -> Option<[f64; 7]> {
    for i in 0..7 {
        let p = (i..7).max_by(|x, y| a[*x][i].abs().total_cmp(&a[*y][i].abs()))?;
        a.swap(i, p);
        if a[i][i].abs() < 1e-14 {
            return None;
        }
        for r in 0..7 {
            if r != i {
                let k = a[r][i] / a[i][i];
                for c in i..8 {
                    a[r][c] -= k * a[i][c];
                }
            }
        }
    }
    Some(std::array::from_fn(|i| a[i][7] / a[i][i]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::CAMERAS;
    use crate::rng::Rng;

    #[test]
    fn it_finds_a_camera_that_was_mounted_badly() {
        let ideal = Camera::mounted(&CAMERAS[2], 0, 1);
        let mut r = Rng::new(5);
        for _ in 0..40 {
            let truth = moved(&ideal, &std::array::from_fn(|i| if i < 3 { 0.05 } else { 0.06 } * r.normal()));
            let marks: Vec<_> = MARKS.iter().map(|(_, p)| truth.project(*p).map(|s| (*p, [s.u + 0.3 * r.normal(), s.v + 0.3 * r.normal()])).unwrap()).collect();
            let fit = solve(&ideal, &marks).unwrap();
            assert!(fit.error < 1.0 && len(sub(fit.camera.at, truth.at)) < 0.05, "{fit:?} {truth:?}");
            // What counts: the same pixel leads to the same place on the floor of the goal.
            let s = truth.project([0.4, 1.0, 0.05]).unwrap();
            let p = fit.camera.back(&s, fit.camera.local([0.4, 1.0, 0.05])[2]);
            assert!((p[0] - 0.4).abs() < 0.012, "{p:?}");
        }
    }
}
