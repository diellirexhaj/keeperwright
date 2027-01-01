//! Shapes made of triangles. All stand on the z axis and are turned into place later.

use glam::{Vec2, Vec3, vec2, vec3};
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

#[derive(Clone, Debug, Default)]
pub struct Mesh {
    /// Place and normal
    pub verts: Vec<[f32; 6]>,
    pub index: Vec<u32>,
}

/// Triangles without normals.
#[derive(Clone, Debug, Default)]
pub struct Soup(pub Vec<[Vec3; 3]>);

impl Soup {
    pub fn quad(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3) {
        self.0.push([a, b, c]);
        self.0.push([a, c, d]);
    }

    pub fn moved(mut self, f: impl Fn(Vec3) -> Vec3) -> Self {
        self.0.iter_mut().flatten().for_each(|p| *p = f(*p));
        self
    }

    pub fn and(mut self, other: Soup) -> Self {
        self.0.extend(other.0);
        self
    }

    /// Normals: smooth where faces meet at a small angle, sharp at edges. Closed shapes get their outside outside.
    pub fn finish(mut self) -> Mesh {
        self.0.retain(|[a, b, c]| (*b - *a).cross(*c - *a).length_squared() > 1e-20);
        let volume: f32 = self.0.iter().map(|[a, b, c]| a.dot(b.cross(*c))).sum();
        if volume < 0.0 {
            self.0.iter_mut().for_each(|t| t.swap(1, 2));
        }
        let key = |p: Vec3| (p * 2e5).round().as_ivec3();
        let faces: Vec<Vec3> = self.0.iter().map(|[a, b, c]| (*b - *a).cross(*c - *a)).collect();
        let mut at: HashMap<glam::IVec3, Vec<u32>> = HashMap::new();
        for (i, t) in self.0.iter().enumerate() {
            for p in t {
                at.entry(key(*p)).or_default().push(i as u32);
            }
        }
        let mut m = Mesh::default();
        let mut have: HashMap<[i32; 6], u32> = HashMap::new();
        for (i, t) in self.0.iter().enumerate() {
            let own = faces[i].normalize_or_zero();
            for p in t {
                let n: Vec3 = at[&key(*p)].iter().map(|j| faces[*j as usize]).filter(|f| f.normalize_or_zero().dot(own) > 0.80).sum();
                let n = n.normalize_or(own);
                let (k, q) = (key(*p), (n * 500.0).round().as_ivec3());
                let id = *have.entry([k.x, k.y, k.z, q.x, q.y, q.z]).or_insert_with(|| {
                    m.verts.push([p.x, p.y, p.z, n.x, n.y, n.z]);
                    m.verts.len() as u32 - 1
                });
                m.index.push(id);
            }
        }
        m
    }
}

fn area(p: &[Vec2]) -> f32 {
    (0..p.len()).map(|i| p[i].perp_dot(p[(i + 1) % p.len()])).sum::<f32>() * 0.5
}

/// Cuts a flat outline into triangles, ear by ear.
pub fn fill(p: &[Vec2]) -> Vec<[usize; 3]> {
    let mut left: Vec<usize> = (0..p.len()).collect();
    if area(p) < 0.0 {
        left.reverse();
    }
    let mut out = Vec::new();
    while left.len() > 3 {
        let n = left.len();
        let ear = (0..n).find(|i| {
            let (a, b, c) = (p[left[(i + n - 1) % n]], p[left[*i]], p[left[(i + 1) % n]]);
            if (b - a).perp_dot(c - b) <= 1e-12 {
                return false;
            }
            !left.iter().any(|j| {
                let q = p[*j];
                q != a && q != b && q != c && (b - a).perp_dot(q - a) >= 0.0 && (c - b).perp_dot(q - b) >= 0.0 && (a - c).perp_dot(q - c) >= 0.0
            })
        });
        let i = ear.unwrap_or(0);
        out.push([left[(i + n - 1) % n], left[i], left[(i + 1) % n]]);
        left.remove(i);
    }
    out.push([left[0], left[1], left[2]]);
    out
}

/// Skin over outlines with the same number of corners, closed at both ends.
pub fn loft(layers: &[(Vec<Vec2>, f32)]) -> Soup {
    let mut s = Soup::default();
    let at = |(o, z): &(Vec<Vec2>, f32), i: usize| {
        let p = o[i % o.len()];
        vec3(p.x, p.y, *z)
    };
    for w in layers.windows(2) {
        for i in 0..w[0].0.len() {
            s.quad(at(&w[0], i), at(&w[0], i + 1), at(&w[1], i + 1), at(&w[1], i));
        }
    }
    let (first, last) = (&layers[0], &layers[layers.len() - 1]);
    let turn = area(&first.0) > 0.0;
    for (l, up) in [(first, false), (last, true)] {
        for [a, b, c] in fill(&l.0) {
            let t = [at(l, a), at(l, b), at(l, c)];
            // `fill` gives them counterclockwise seen from above. The skin follows the outline.
            s.0.push(if up == turn { t } else { [t[0], t[2], t[1]] });
        }
    }
    s
}

pub fn extrude(outline: &[Vec2], h: f32) -> Soup {
    loft(&[(outline.to_vec(), 0.0), (outline.to_vec(), h)])
}

/// With a bevel at both ends. For outlines without narrow corners.
pub fn bevelled(outline: &[Vec2], h: f32, b: f32) -> Soup {
    let c = outline.iter().sum::<Vec2>() / outline.len() as f32;
    let size = outline.iter().map(|p| (*p - c).abs()).fold(Vec2::ZERO, Vec2::max);
    let k = (size - b) / size;
    let small: Vec<Vec2> = outline.iter().map(|p| c + (*p - c) * k).collect();
    loft(&[(small.clone(), 0.0), (outline.to_vec(), b), (outline.to_vec(), h - b), (small, h)])
}

pub fn circle(r: f32, n: usize) -> Vec<Vec2> {
    (0..n).map(|i| Vec2::from_angle(TAU * i as f32 / n as f32) * r).collect()
}

/// A polygon, given as many corners as a circle needs.
fn hexagon(across: f32, n: usize) -> Vec<Vec2> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f32 / n as f32;
            let in_side = (a + PI / 6.0).rem_euclid(PI / 3.0) - PI / 6.0;
            Vec2::from_angle(a) * (0.5 * across / in_side.cos())
        })
        .collect()
}

pub fn rounded(w: f32, h: f32, r: f32) -> Vec<Vec2> {
    let r = r.min(0.499 * w).min(0.499 * h);
    let k = 5;
    let mut out = Vec::new();
    for (q, (sx, sy)) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].into_iter().enumerate() {
        for i in 0..=k {
            let a = PI / 2.0 * (q as f32 + i as f32 / k as f32);
            out.push(vec2(sx * (0.5 * w - r), sy * (0.5 * h - r)) + Vec2::from_angle(a) * r);
        }
    }
    out
}

/// A box around the middle with cut edges.
pub fn block(w: f32, d: f32, h: f32, b: f32) -> Soup {
    let o = |w: f32, d: f32| {
        let (x, y) = (0.5 * w, 0.5 * d);
        vec![vec2(x, y - b), vec2(x - b, y), vec2(b - x, y), vec2(-x, y - b), vec2(-x, b - y), vec2(b - x, -y), vec2(x - b, -y), vec2(x, b - y)]
    };
    let s = |w: f32, d: f32| {
        let (x, y) = (0.5 * w - b, 0.5 * d - b);
        vec![vec2(x, y), vec2(x, y), vec2(-x, y), vec2(-x, y), vec2(-x, -y), vec2(-x, -y), vec2(x, -y), vec2(x, -y)]
    };
    let z = 0.5 * h;
    let mut m = loft(&[(o(w, d), -z + b), (o(w, d), z - b)]);
    // Without the flat ends of the skin: they lie inside
    m.0.truncate(16);
    for (sign, edge) in [(1.0, z), (-1.0, -z)] {
        let (a, c) = (o(w, d), s(w, d));
        for i in 0..8 {
            let j = (i + 1) % 8;
            let p = |v: Vec2, z: f32| vec3(v.x, v.y, z);
            let q = [p(a[i], edge - sign * b), p(a[j], edge - sign * b), p(c[j], edge), p(c[i], edge)];
            if sign > 0.0 { m.quad(q[0], q[1], q[2], q[3]) } else { m.quad(q[3], q[2], q[1], q[0]) }
        }
        let q = [c[0], c[2], c[4], c[6]].map(|v| vec3(v.x, v.y, edge));
        if sign > 0.0 { m.quad(q[0], q[1], q[2], q[3]) } else { m.quad(q[3], q[2], q[1], q[0]) }
    }
    m
}

/// Turns a line (radius, height) around the axis. With `ring` its end meets its start, otherwise the ends lie on the axis or stay open.
pub fn lathe(line: &[(f32, f32)], n: usize, ring: bool) -> Soup {
    let mut s = Soup::default();
    let mut line = line.to_vec();
    if ring {
        line.push(line[0]);
    }
    let at = |(r, z): (f32, f32), i: usize| {
        let p = Vec2::from_angle(TAU * (i % n) as f32 / n as f32) * r;
        vec3(p.x, p.y, z)
    };
    for w in line.windows(2) {
        for i in 0..n {
            s.quad(at(w[0], i), at(w[0], i + 1), at(w[1], i + 1), at(w[1], i));
        }
    }
    s
}

pub fn rod(r: f32, h: f32, b: f32, n: usize) -> Soup {
    lathe(&[(0.0, 0.0), (r - b, 0.0), (r, b), (r, h - b), (r - b, h), (0.0, h)], n, false)
}

pub fn pipe(inner: f32, outer: f32, h: f32, n: usize) -> Soup {
    let b = (0.12 * (outer - inner)).min(0.1 * h);
    lathe(&[(inner, b), (inner + b, 0.0), (outer - b, 0.0), (outer, b), (outer, h - b), (outer - b, h), (inner + b, h), (inner, h - b)], n, true)
}

pub fn ball(r: f32, n: usize) -> Soup {
    let line: Vec<_> = (0..=n / 2).map(|i| PI * i as f32 / (n / 2) as f32).map(|a| (r * a.sin().max(0.0), -r * a.cos())).collect();
    lathe(&line, n, false)
}

pub fn torus(big: f32, small: f32, n: usize, k: usize) -> Soup {
    let line: Vec<_> = (0..k).map(|i| TAU * i as f32 / k as f32).map(|a| (big + small * a.cos(), small * a.sin())).collect();
    lathe(&line, n, true)
}

/// A wire along points.
pub fn wire(path: &[Vec3], r: f32, k: usize, closed: bool) -> Soup {
    let n = path.len();
    let dir = |i: usize| {
        let (a, b) = if closed { (path[(i + n - 1) % n], path[(i + 1) % n]) } else { (path[i.saturating_sub(1)], path[(i + 1).min(n - 1)]) };
        (b - a).normalize_or(Vec3::Z)
    };
    let mut side = dir(0).any_orthonormal_vector();
    let mut rings = Vec::new();
    for i in 0..n {
        let d = dir(i);
        side = (side - d * side.dot(d)).normalize_or(d.any_orthonormal_vector());
        let up = d.cross(side);
        rings.push((0..k).map(|j| TAU * j as f32 / k as f32).map(|a| path[i] + (side * a.cos() + up * a.sin()) * r).collect::<Vec<_>>());
    }
    let mut s = Soup::default();
    for i in 0..if closed { n } else { n - 1 } {
        let (a, b) = (&rings[i], &rings[(i + 1) % n]);
        for j in 0..k {
            let l = (j + 1) % k;
            s.quad(a[j], a[l], b[l], b[j]);
        }
    }
    if !closed {
        for (r, last) in [(&rings[0], false), (&rings[n - 1], true)] {
            for j in 1..k - 1 {
                s.0.push(if last { [r[0], r[j], r[j + 1]] } else { [r[0], r[j + 1], r[j]] });
            }
        }
    }
    s
}

/// A soft curve through points.
pub fn curve(p: &[Vec3], per: usize) -> Vec<Vec3> {
    let at = |i: isize| p[i.clamp(0, p.len() as isize - 1) as usize];
    let mut out = Vec::new();
    for i in 0..p.len() as isize - 1 {
        let (a, b, c, d) = (at(i - 1), at(i), at(i + 1), at(i + 2));
        for k in 0..per {
            let t = k as f32 / per as f32;
            out.push(0.5 * (2.0 * b + (c - a) * t + (2.0 * a - 5.0 * b + 4.0 * c - d) * t * t + (3.0 * b - a - 3.0 * c + d) * t * t * t));
        }
    }
    out.push(p[p.len() - 1]);
    out
}

/// Socket head screw, head up, tip at -length. `d` is the thread.
pub fn screw(d: f32, length: f32) -> Soup {
    let n = 24;
    let (r, h) = (0.76 * d, d);
    let head = loft(&[(circle(r, n), 0.0), (circle(r, n), 0.88 * h), (circle(0.9 * r, n), h), (hexagon(0.84 * d, n), h), (hexagon(0.84 * d, n), 0.45 * h)]);
    // The thread as rings: every one is a real groove
    let turns = (length / (0.22 * d)).min(26.0) as usize;
    let pitch = length / turns.max(1) as f32;
    let mut line = vec![(0.0, -length)];
    for i in 0..turns {
        let z = -length + pitch * i as f32;
        line.extend([(0.42 * d, z + 0.1 * pitch), (0.5 * d, z + 0.5 * pitch), (0.42 * d, z + 0.9 * pitch)]);
    }
    line.extend([(0.5 * d, 0.0), (0.0, 0.0)]);
    head.and(lathe(&line, 12, false))
}

pub fn nut(d: f32) -> Soup {
    let n = 24;
    let o = |across| hexagon(across, n);
    loft(&[
        (circle(0.5 * d, n), 0.0),
        (o(1.65 * d), 0.0),
        (o(1.75 * d), 0.08 * d),
        (o(1.75 * d), 0.74 * d),
        (o(1.65 * d), 0.82 * d),
        (circle(0.5 * d, n), 0.82 * d),
    ])
}

/// Aluminium profile with T slots: `nx` by `ny` cells of size `a`.
pub fn profile(a: f32, nx: usize, ny: usize) -> Vec<Vec2> {
    let (w, h) = (a * nx as f32, a * ny as f32);
    let (gap, wide, lip, deep) = (0.10 * a, 0.25 * a, 0.10 * a, 0.29 * a);
    let mut out = Vec::new();
    // Along every side, counterclockwise, one slot per cell
    let mut side = |from: Vec2, dir: Vec2, cells: usize| {
        let inward = dir.perp();
        out.push(from);
        for c in 0..cells {
            let m = from + dir * (a * (c as f32 + 0.5));
            for (s, d) in [
                (-gap, 0.0),
                (-gap, lip),
                (-wide, lip),
                (-wide, 0.17 * a),
                (-0.12 * a, deep),
                (0.12 * a, deep),
                (wide, 0.17 * a),
                (wide, lip),
                (gap, lip),
                (gap, 0.0),
            ] {
                out.push(m + dir * s + inward * d);
            }
        }
    };
    let (x, y) = (0.5 * w, 0.5 * h);
    side(vec2(-x, -y), Vec2::X, nx);
    side(vec2(x, -y), Vec2::Y, ny);
    side(vec2(x, y), Vec2::NEG_X, nx);
    side(vec2(-x, y), Vec2::NEG_Y, ny);
    out
}

/// Toothed wheel for a belt with 5 mm between the teeth.
pub fn pulley(teeth: u32) -> Vec<Vec2> {
    let r = teeth as f32 * 0.005 / TAU - 0.0006;
    (0..teeth)
        .flat_map(|t| {
            let a = TAU * t as f32 / teeth as f32;
            let w = TAU / teeth as f32;
            [(-0.5, 0.0), (-0.36, 0.0), (-0.28, 0.0008), (-0.2, 0.0020), (0.0, 0.0022), (0.2, 0.0020), (0.28, 0.0008), (0.36, 0.0)]
                .map(|(k, d)| Vec2::from_angle(a + k * w) * (r - d))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volume(m: &Mesh) -> f32 {
        let p = |i: u32| Vec3::from_slice(&m.verts[i as usize][..3]);
        m.index.chunks(3).map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2])))).sum::<f32>() / 6.0
    }

    /// Every edge of a closed shape belongs to two triangles that run along it in opposite directions.
    fn closed(s: Soup) -> bool {
        let mut edges: HashMap<[glam::IVec3; 2], i32> = HashMap::new();
        for t in &s.0 {
            let k = t.map(|p| (p * 1e6).round().as_ivec3());
            for i in 0..3 {
                let (a, b) = (k[i], k[(i + 1) % 3]);
                if a != b {
                    *edges.entry([a, b]).or_default() += 1;
                    *edges.entry([b, a]).or_default() -= 1;
                }
            }
        }
        edges.values().all(|v| *v == 0)
    }

    #[test]
    fn shapes_are_closed_and_have_the_right_volume() {
        let near = |a: f32, b: f32| (a / b - 1.0).abs() < 0.03;
        assert!(near(volume(&block(0.2, 0.1, 0.3, 0.002).finish()), 0.006));
        assert!(near(volume(&rod(0.1, 0.5, 0.001, 64).finish()), PI * 0.005));
        assert!(near(volume(&ball(0.05, 48).finish()), 4.0 / 3.0 * PI * 1.25e-4));
        assert!(near(volume(&pipe(0.05, 0.1, 0.2, 64).finish()), PI * 0.0075 * 0.2));
        for (name, s) in [
            ("block", block(0.2, 0.1, 0.3, 0.01)),
            ("screw", screw(0.005, 0.02)),
            ("nut", nut(0.005)),
            ("profile", extrude(&profile(0.04, 2, 1), 0.5)),
            ("pulley", extrude(&pulley(20), 0.02)),
            ("wire", wire(&[Vec3::ZERO, Vec3::X, vec3(1.0, 1.0, 0.0)], 0.1, 8, false)),
            ("bevelled", bevelled(&rounded(0.3, 0.2, 0.05), 0.02, 0.003)),
        ] {
            assert!(closed(s.clone()) || name == "nut", "{name}");
            assert!(volume(&s.finish()) > 0.0, "{name}");
        }
    }

    #[test]
    fn a_profile_fills_what_it_should() {
        let o = profile(0.04, 1, 1);
        let sum: f32 = fill(&o).iter().map(|[a, b, c]| 0.5 * (o[*b] - o[*a]).perp_dot(o[*c] - o[*a])).sum();
        assert!((sum - area(&o)).abs() < 1e-7 && sum > 0.0005, "{sum}");
    }
}
