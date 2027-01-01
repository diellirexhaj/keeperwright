//! The goalkeeper as separate parts, in metres. Every part knows its place, its material, how it moves and
//! where it goes when the machine is pulled apart.

use crate::gpu::{Inst, inst};
use crate::mesh::*;
use glam::{Mat4, Quat, Vec2, Vec3, Vec4, vec2, vec3};
use keeperwright_engine::vision;
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Group {
    Goal,
    Frame,
    Rail,
    Keeper,
    Motor,
    Belt,
    Camera,
    Electronics,
    Cables,
    Safety,
}

pub const GROUPS: [(Group, &str, &str); 10] = [
    (Group::Motor, "Motor", "Turns current into force. Cut open: magnets, copper coils and 60 steel sheets"),
    (Group::Belt, "Belt and pulleys", "Turns rotation into a straight line: 100 mm for one turn"),
    (Group::Rail, "Rail and carriage", "Steel balls run in circles inside the block, so it slides almost without friction"),
    (Group::Keeper, "Blocker", "Foam on two carbon tubes. As light as possible, every gram costs time"),
    (Group::Camera, "Camera and lamp", "Takes 200 pictures a second. The lamp makes the short exposure possible"),
    (Group::Electronics, "Electronics", "Supply, motor driver, controller, brake resistor, fuses"),
    (Group::Safety, "Safety", "Stop button and end switches. They cut the power without asking the software"),
    (Group::Cables, "Cables", "Motor, encoder, camera and the chain that follows the carriage"),
    (Group::Frame, "Frame", "Aluminium profiles, corner brackets and screws"),
    (Group::Goal, "Goal and net", "1.0 m wide, 0.6 m high"),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    Fixed,
    Carriage,
    /// With the carriage, and turned towards the ball
    Head,
    /// Around an axis along y through this point, for one metre of belt this many radians
    Turn(Vec3, f32),
    /// Place on the belt
    Belt(f32),
    Chain(usize),
    Led(usize),
    Fan(Vec3),
}

#[derive(Clone, Copy, Debug)]
pub struct Stuff {
    pub color: [f32; 3],
    pub rough: f32,
    pub metal: f32,
    pub pattern: u32,
    pub light: f32,
}

const fn stuff(color: [f32; 3], rough: f32, metal: f32, pattern: u32) -> Stuff {
    Stuff { color, rough, metal, pattern, light: 0.0 }
}

const ALU: Stuff = stuff([0.62, 0.64, 0.66], 0.34, 1.0, 3);
const DARK_ALU: Stuff = stuff([0.055, 0.058, 0.065], 0.36, 0.75, 3);
const STEEL: Stuff = stuff([0.60, 0.59, 0.57], 0.20, 1.0, 3);
const BLACK_STEEL: Stuff = stuff([0.085, 0.085, 0.09], 0.32, 0.9, 0);
const CHROME: Stuff = stuff([0.82, 0.83, 0.84], 0.08, 1.0, 0);
const COPPER: Stuff = stuff([0.86, 0.36, 0.13], 0.24, 1.0, 0);
const BRASS: Stuff = stuff([0.83, 0.60, 0.22], 0.26, 1.0, 0);
const GOLD: Stuff = stuff([0.72, 0.43, 0.09], 0.35, 1.0, 3);
const RUBBER: Stuff = stuff([0.022, 0.022, 0.024], 0.72, 0.0, 0);
const PLASTIC: Stuff = stuff([0.030, 0.031, 0.034], 0.42, 0.0, 0);
const WHITE: Stuff = stuff([0.78, 0.78, 0.76], 0.30, 0.0, 0);
const CARBON: Stuff = stuff([0.035, 0.037, 0.040], 0.3, 0.0, 2);
const FOAM: Stuff = stuff([0.90, 0.20, 0.018], 0.80, 0.0, 6);
const ORANGE: Stuff = stuff([0.88, 0.19, 0.016], 0.38, 0.0, 0);
const BOARD: Stuff = stuff([0.012, 0.075, 0.045], 0.36, 0.0, 5);
const BOARD_BLACK: Stuff = stuff([0.014, 0.015, 0.020], 0.34, 0.0, 5);
const RED: Stuff = stuff([0.62, 0.012, 0.012], 0.28, 0.0, 0);
const YELLOW: Stuff = stuff([0.85, 0.52, 0.02], 0.36, 0.0, 0);
const MAGNET: Stuff = stuff([0.55, 0.55, 0.57], 0.18, 1.0, 0);
const LAMINATE: Stuff = stuff([0.36, 0.36, 0.38], 0.38, 1.0, 0);
const GLASS: Stuff = stuff([0.08, 0.10, 0.20], 0.03, 0.55, 0);
const BLUE: Stuff = stuff([0.02, 0.10, 0.42], 0.35, 0.0, 0);
const GREEN: Stuff = stuff([0.03, 0.30, 0.07], 0.35, 0.0, 0);
const GREY: Stuff = stuff([0.30, 0.31, 0.32], 0.45, 0.0, 0);

#[derive(Clone, Debug)]
pub struct Part {
    pub group: Group,
    pub name: &'static str,
    pub mesh: usize,
    pub at: Mat4,
    pub stuff: Stuff,
    /// Where it goes when pulled apart
    pub out: Vec3,
    pub motion: Motion,
    /// Which cut opens it, 0 for none
    pub cut: u32,
}

/// What moves, at one moment.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    /// Carriage and belt in metres
    pub x: f32,
    pub belt: f32,
    pub apart: f32,
    pub ball: Vec3,
    /// Predicted place and how sure, for the row of lamps
    pub aim: Option<(f32, f32)>,
    pub fan: f32,
    pub only: Option<Group>,
}

pub struct Machine {
    pub meshes: Vec<Mesh>,
    pub parts: Vec<Part>,
    pub ball: usize,
    pub thread: usize,
    pub floor: usize,
    pub knot: usize,
    names: HashMap<String, usize>,
}

const BEAM_Z: f32 = 0.70;
const BELT_Z: f32 = 0.80;
const BELT_Y: f32 = 0.075;
const WHEEL_X: f32 = 0.62;
pub const WHEEL_R: f32 = 0.1 / TAU;
const SPAN: f32 = 2.0 * WHEEL_X;
pub const LOOP: f32 = 2.0 * SPAN + TAU * WHEEL_R;
pub const LEDS: usize = 72;
const LINKS: usize = 46;
const LINK: f32 = 0.0145;
const BEND: f32 = 0.022;
pub const MOTOR: Vec3 = vec3(-WHEEL_X, 0.005, BELT_Z);

fn t(x: f32, y: f32, z: f32) -> Mat4 {
    Mat4::from_translation(vec3(x, y, z))
}

/// Turns the z axis of a shape into this direction.
fn to(d: Vec3) -> Mat4 {
    Mat4::from_quat(Quat::from_rotation_arc(Vec3::Z, d))
}

/// Place on the belt's loop and direction there. Starts on top at the left, goes right.
fn on_belt(s: f32) -> (Vec3, f32) {
    let s = s.rem_euclid(LOOP);
    let half = PI * WHEEL_R;
    let r = WHEEL_R;
    if s < SPAN {
        (vec3(-WHEEL_X + s, BELT_Y, BELT_Z + r), 0.0)
    } else if s < SPAN + half {
        let a = (s - SPAN) / r;
        (vec3(WHEEL_X + r * a.sin(), BELT_Y, BELT_Z + r * a.cos()), a)
    } else if s < 2.0 * SPAN + half {
        (vec3(WHEEL_X - (s - SPAN - half), BELT_Y, BELT_Z - r), PI)
    } else {
        let a = PI + (s - 2.0 * SPAN - half) / r;
        (vec3(-WHEEL_X + r * a.sin(), BELT_Y, BELT_Z + r * a.cos()), a)
    }
}

/// Links of the cable chain: from the middle of the beam along it, around, and back to the carriage.
fn on_chain(k: usize, x: f32) -> (Vec3, f32) {
    let long = LINKS as f32 * LINK;
    let turn = (long - PI * BEND + x) * 0.5;
    let s = (k as f32 + 0.5) * LINK;
    let (y, z) = (-0.002, 0.7475);
    if s < turn {
        (vec3(s, y, z), 0.0)
    } else if s < turn + PI * BEND {
        let a = (s - turn) / BEND;
        (vec3(turn + BEND * a.sin(), y, z + BEND * (1.0 - a.cos())), -a)
    } else {
        (vec3(turn - (s - turn - PI * BEND), y, z + 2.0 * BEND), PI)
    }
}

struct Put {
    group: Group,
    out: Vec3,
    motion: Motion,
    cut: u32,
    base: Mat4,
}

impl Machine {
    fn mesh(&mut self, name: impl Into<String>, make: impl FnOnce() -> Soup) -> usize {
        let name = name.into();
        if let Some(i) = self.names.get(&name) {
            return *i;
        }
        self.meshes.push(make().finish());
        self.names.insert(name, self.meshes.len() - 1);
        self.meshes.len() - 1
    }

    fn put(&mut self, p: &Put, name: &'static str, mesh: usize, at: Mat4, stuff: Stuff) {
        self.parts.push(Part { group: p.group, name, mesh, at: p.base * at, stuff, out: p.out, motion: p.motion, cut: p.cut });
    }

    fn boxy(&mut self, p: &Put, name: &'static str, size: [f32; 3], at: Vec3, s: Stuff) {
        let b = (0.06 * size[0].min(size[1]).min(size[2])).clamp(0.00012, 0.0015);
        let m = self.mesh(format!("box {size:?}"), || block(size[0], size[1], size[2], b));
        self.put(p, name, m, Mat4::from_translation(at), s);
    }

    /// Stands on `at` and points to `dir`.
    fn rod(&mut self, p: &Put, name: &'static str, r: f32, h: f32, at: Vec3, dir: Vec3, s: Stuff) {
        let m = self.mesh(format!("rod {r} {h}"), || rod(r, h, (0.12 * r).min(0.001), if r > 0.012 { 48 } else { 20 }));
        self.put(p, name, m, Mat4::from_translation(at) * to(dir), s);
    }

    fn screw(&mut self, p: &Put, d: f32, l: f32, at: Vec3, dir: Vec3) {
        let m = self.mesh(format!("screw {d} {l}"), || screw(d, l));
        let q = Put { group: p.group, out: p.out + p.base.transform_vector3(dir).normalize_or_zero() * 0.045, motion: p.motion, cut: 0, base: p.base };
        self.put(&q, "Socket head screw", m, Mat4::from_translation(at) * to(dir), if d > 0.0045 { BLACK_STEEL } else { STEEL });
    }

    fn cable(&mut self, p: &Put, name: &'static str, r: f32, path: &[Vec3], s: Stuff) {
        let id = self.parts.len();
        let path = curve(path, 10);
        let m = self.mesh(format!("cable {id}"), || wire(&path, r, 10, false));
        self.put(p, name, m, Mat4::IDENTITY, s);
    }

    /// Ball bearing along z, standing on `at`.
    fn bearing(&mut self, p: &Put, bore: f32, outer: f32, w: f32, at: Mat4) {
        let th = (outer - bore) * 0.5;
        let mid = 0.5 * (outer + bore);
        let b = 0.29 * th;
        let race = |inner: f32, out: f32, groove_out: bool| {
            let (a, c) = (inner, out);
            let mut line = vec![(a, 0.0), (c, 0.0)];
            let arc: Vec<_> = (0..=6).map(|i| (i as f32 / 6.0 - 0.5) * 2.2).map(|q| (q.cos(), 0.5 * w + b * 1.04 * q.sin())).collect();
            if groove_out {
                line.extend(arc.iter().map(|(k, z)| (mid - b * 1.04 * k, *z)));
                line.extend([(c, w), (a, w)]);
            } else {
                line.extend([(c, w), (a, w)]);
                line.extend(arc.iter().rev().map(|(k, z)| (mid + b * 1.04 * k, *z)));
            }
            lathe(&line, 40, true)
        };
        let gap = 0.42 * b;
        let i = self.mesh(format!("inner race {bore} {outer}"), || race(bore, mid - gap, true));
        let o = self.mesh(format!("outer race {bore} {outer}"), || race(mid + gap, outer, false));
        self.put(p, "Bearing, inner ring", i, at, CHROME);
        self.put(p, "Bearing, outer ring", o, at, CHROME);
        let n = ((TAU * mid) / (2.5 * b)) as usize;
        let m = self.mesh(format!("bead {b}"), || ball(b, 16));
        for k in 0..n {
            let q = Vec2::from_angle(TAU * k as f32 / n as f32) * mid;
            self.put(p, "Bearing ball", m, at * t(q.x, q.y, 0.5 * w), CHROME);
        }
        let cage = self.mesh(format!("cage {mid}"), || pipe(mid - 0.28 * b, mid + 0.28 * b, 0.5 * w, 40));
        self.put(p, "Bearing cage", cage, at * t(0.0, 0.0, 0.25 * w), BRASS);
    }

    pub fn new() -> Self {
        let mut m = Self { meshes: Vec::new(), parts: Vec::new(), ball: 0, thread: 0, floor: 0, knot: 0, names: HashMap::new() };
        m.ball = m.mesh("ball", || ball(1.0, 48));
        m.thread = m.mesh("thread", || lathe(&[(1.0, 0.0), (1.0, 1.0)], 5, false));
        m.knot = m.mesh("knot", || ball(1.0, 6));
        m.floor = m.mesh("floor", || {
            let mut s = Soup::default();
            s.quad(vec3(-9.0, -8.0, 0.0), vec3(9.0, -8.0, 0.0), vec3(9.0, 10.0, 0.0), vec3(-9.0, 10.0, 0.0));
            s
        });
        m.goal();
        m.frame();
        m.rail();
        m.keeper();
        m.motor();
        m.belt();
        m.camera();
        m.electronics();
        m.cables();
        m.safety();
        m
    }

    fn goal(&mut self) {
        let mut p = Put { group: Group::Goal, out: vec3(0.0, -0.16, 0.0), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        for s in [-1.0, 1.0] {
            self.rod(&p, "Post", 0.018, 0.600, vec3(s * 0.518, 0.0, 0.0), Vec3::Z, WHITE);
            self.rod(&p, "Post foot", 0.026, 0.006, vec3(s * 0.518, 0.0, 0.0), Vec3::Z, DARK_ALU);
            self.rod(&p, "Net bow", 0.006, 0.60, vec3(s * 0.518, -0.34, 0.0), Vec3::Z, WHITE);
            self.rod(&p, "Net bow", 0.006, 0.322, vec3(s * 0.518, -0.34, 0.600), Vec3::Y, WHITE);
            self.rod(&p, "Net bow", 0.006, 0.322, vec3(s * 0.518, -0.34, 0.006), Vec3::Y, WHITE);
            for z in [0.0f32, 0.6] {
                let k = self.mesh("bow joint", || ball(0.0085, 16));
                self.put(&p, "Net joint", k, t(s * 0.518, -0.34, z.max(0.007)), WHITE);
            }
        }
        self.rod(&p, "Crossbar", 0.018, 1.072, vec3(-0.536, 0.0, 0.618), Vec3::X, WHITE);
        self.rod(&p, "Net bow", 0.006, 1.036, vec3(-0.518, -0.34, 0.600), Vec3::X, WHITE);
        let hook = self.mesh("hook", || torus(0.006, 0.0014, 14, 6));
        p.out = vec3(0.0, -0.12, 0.0);
        for i in 0..23 {
            self.put(&p, "Net hook", hook, t(-0.495 + 0.045 * i as f32, -0.018, 0.612) * Mat4::from_rotation_y(PI / 2.0), PLASTIC);
        }
        for i in 0..13 {
            for s in [-1.0, 1.0] {
                self.put(&p, "Net hook", hook, t(s * 0.512, -0.018, 0.03 + 0.045 * i as f32), PLASTIC);
            }
        }
    }

    /// A length of aluminium profile from `at` along `dir`, turned around itself by `turn`.
    fn bar(&mut self, p: &Put, cells: usize, l: f32, at: Vec3, dir: Vec3, turn: f32) {
        let k = self.mesh(format!("bar {cells} {l}"), || extrude(&profile(0.04, cells, 1), l));
        self.put(p, "Aluminium profile", k, Mat4::from_translation(at) * to(dir) * Mat4::from_rotation_z(turn), ALU);
        let core = self.mesh("bore", || rod(0.0034, 0.0004, 0.0001, 16));
        let cap = |c: usize| (c as f32 - 0.5 * (cells as f32 - 1.0)) * 0.04;
        for c in 0..cells {
            for z in [-0.0003, l] {
                self.put(p, "Threaded bore", core, Mat4::from_translation(at) * to(dir) * Mat4::from_rotation_z(turn) * t(cap(c), 0.0, z), RUBBER);
            }
        }
    }

    /// Corner bracket in the xz plane between a bar below and one beside it, with screws and nuts.
    fn bracket(&mut self, p: &Put, at: Vec3, along: Vec3, up: Vec3) {
        let y = up.cross(along);
        let turn = Mat4::from_cols(along.extend(0.0), y.extend(0.0), up.extend(0.0), at.extend(1.0));
        let k = self.mesh("bracket", || {
            let leg = |w: f32, h: f32| block(w, 0.034, h, 0.0008);
            let rib = extrude(&[vec2(0.004, 0.004), vec2(0.034, 0.004), vec2(0.004, 0.034)], 0.003);
            leg(0.036, 0.0045)
                .moved(|v| v + vec3(0.018, 0.0, 0.00225))
                .and(leg(0.0045, 0.0315).moved(|v| v + vec3(0.00225, 0.0, 0.02025)))
                .and(rib.clone().moved(|v| vec3(v.x, 0.0155 - v.z, v.y)))
                .and(rib.moved(|v| vec3(v.x, -0.0125 - v.z, v.y)))
        });
        let q = Put { group: p.group, out: p.out + (along + up) * 0.05, motion: p.motion, cut: 0, base: Mat4::IDENTITY };
        self.put(&q, "Corner bracket", k, turn, ALU);
        self.screw(&q, 0.006, 0.010, at + along * 0.021 + up * 0.0045, up);
        self.screw(&q, 0.006, 0.010, at + up * 0.021 + along * 0.0045, along);
    }

    fn frame(&mut self) {
        let mut p = Put { group: Group::Frame, out: Vec3::ZERO, motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        // The beam is two cells high
        self.bar(&p, 2, 1.40, vec3(-0.70, 0.0, BEAM_Z), Vec3::X, 0.0);
        for s in [-1.0f32, 1.0] {
            p.out = vec3(s * 0.12, 0.0, 0.0);
            self.bar(&p, 1, 0.62, vec3(s * 0.64, 0.0, 0.04), Vec3::Z, 0.0);
            p.out = vec3(s * 0.12, 0.0, -0.0);
            self.bar(&p, 1, 0.60, vec3(s * 0.64, -0.42, 0.02), Vec3::Y, 0.0);
            for y in [-1.0f32, 1.0] {
                self.bracket(&p, vec3(s * 0.64, 0.02 * y, 0.04), Vec3::Y * y, Vec3::Z);
            }
            self.bracket(&p, vec3(s * 0.62, 0.0, 0.66), Vec3::X * -s, -Vec3::Z);
            for (y, f) in [(-0.38, 1.0), (0.14, 1.0f32)] {
                let foot = self.mesh("foot", || lathe(&[(0.0, 0.0), (0.017, 0.0), (0.019, 0.002), (0.016, 0.009), (0.0, 0.009)], 28, false));
                let q = Put { group: Group::Frame, out: vec3(s * 0.12, 0.0, -0.0), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
                self.put(&q, "Rubber foot", foot, t(s * 0.64, y * f, -0.0085), RUBBER);
            }
            let cap = self.mesh("cap", || bevelled(&rounded(0.04, 0.04, 0.003), 0.004, 0.001));
            for (y, d) in [(0.18, Vec3::Y), (-0.42, Vec3::NEG_Y)] {
                self.put(&p, "End cap", cap, t(s * 0.64, y, 0.02) * to(d), PLASTIC);
            }
            let cap = self.mesh("cap 2", || bevelled(&rounded(0.08, 0.04, 0.003), 0.004, 0.001));
            self.put(&p, "End cap", cap, t(s * 0.70, 0.0, BEAM_Z) * to(Vec3::X * s), PLASTIC);
        }
        p.out = vec3(0.0, -0.14, 0.0);
        self.bar(&p, 1, 1.24, vec3(-0.62, -0.40, 0.02), Vec3::X, 0.0);
        self.bar(&p, 1, 1.20, vec3(0.0, -0.40, 0.04), Vec3::Z, 0.0);
        for s in [-1.0f32, 1.0] {
            self.bracket(&p, vec3(0.02 * s, -0.40, 0.04), Vec3::X * s, Vec3::Z);
            self.bracket(&p, vec3(s * 0.62, -0.38, 0.02), Vec3::X * -s, Vec3::Y);
        }
        let cap = self.mesh("cap", || bevelled(&rounded(0.04, 0.04, 0.003), 0.004, 0.001));
        self.put(&p, "End cap", cap, t(0.0, -0.40, 1.24), PLASTIC);
        // Row of lamps in the slot of the beam
        p.out = vec3(0.0, 0.10, -0.03);
        self.boxy(&p, "Lamp strip, board", [1.08, 0.0012, 0.010], vec3(0.0, 0.0210, 0.672), BOARD_BLACK);
        for i in 0..LEDS {
            let q = Put { motion: Motion::Led(i), ..p_copy(&p) };
            let x = (i as f32 + 0.5) / LEDS as f32 * 1.08 - 0.54;
            self.boxy(&q, "Lamp of the strip", [0.0062, 0.0016, 0.0062], vec3(x, 0.0224, 0.672), WHITE);
        }
    }

    fn rail(&mut self) {
        let mut p = Put { group: Group::Rail, out: vec3(0.0, 0.14, 0.0), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        // Profile of a 15 mm guide rail, foot on the beam, along x
        let shape = [
            (-7.5, 0.0),
            (7.5, 0.0),
            (7.5, 5.2),
            (5.6, 7.6),
            (5.6, 9.2),
            (7.5, 11.4),
            (7.5, 14.2),
            (6.7, 15.0),
            (-6.7, 15.0),
            (-7.5, 14.2),
            (-7.5, 11.4),
            (-5.6, 9.2),
            (-5.6, 7.6),
            (-7.5, 5.2),
        ]
        .map(|(x, y)| vec2(x, y) * 1e-3);
        let r = self.mesh("rail", || extrude(&shape, 1.0));
        // Shape x becomes -z, shape y becomes y, length becomes x
        let turn =
            Mat4::from_cols(Vec4::new(0.0, 0.0, -1.0, 0.0), Vec4::new(0.0, 1.0, 0.0, 0.0), Vec4::new(1.0, 0.0, 0.0, 0.0), Vec4::new(-0.5, 0.02, BEAM_Z, 1.0));
        self.put(&p, "Guide rail, 15 mm", r, turn, STEEL);
        for i in 0..17 {
            let x = -0.48 + 0.06 * i as f32;
            let k = self.mesh("rail hole", || pipe(0.0024, 0.0040, 0.0003, 20));
            self.put(&p, "Counterbore", k, t(x, 0.0351, BEAM_Z) * to(Vec3::Y), BLACK_STEEL);
            self.screw(&p, 0.004, 0.012, vec3(x, 0.0312, BEAM_Z), Vec3::Y);
            let n = self.mesh("slot nut", || block(0.012, 0.004, 0.009, 0.001));
            let q = Put { out: vec3(0.0, 0.07, 0.0), ..p_copy(&p) };
            self.put(&q, "Slot nut", n, t(x, 0.012, BEAM_Z), STEEL);
        }
        for s in [-1.0f32, 1.0] {
            self.boxy(&p, "Rubber stop", [0.012, 0.018, 0.026], vec3(s * 0.488, 0.044, BEAM_Z), RED);
        }

        // The block: steel body with the outline of a horseshoe, end caps, four rows of balls
        p.motion = Motion::Carriage;
        p.cut = 3;
        p.out = vec3(0.0, 0.22, 0.0);
        let shoe: Vec<Vec2> = [
            (-17.0, 4.0),
            (-9.0, 4.0),
            (-9.0, 6.0),
            (-6.6, 8.4),
            (-9.0, 11.0),
            (-9.0, 16.4),
            (9.0, 16.4),
            (9.0, 11.0),
            (6.6, 8.4),
            (9.0, 6.0),
            (9.0, 4.0),
            (17.0, 4.0),
            (17.0, 26.5),
            (15.5, 28.0),
            (-15.5, 28.0),
            (-17.0, 26.5),
        ]
        .map(|(x, y)| vec2(x, y) * 1e-3)
        .to_vec();
        let along = |x: f32| {
            Mat4::from_cols(Vec4::new(0.0, 0.0, -1.0, 0.0), Vec4::new(0.0, 1.0, 0.0, 0.0), Vec4::new(1.0, 0.0, 0.0, 0.0), Vec4::new(x, 0.02, BEAM_Z, 1.0))
        };
        let b = self.mesh("block body", || extrude(&shoe, 0.040));
        self.put(&p, "Block, steel body", b, along(-0.020), STEEL);
        let c = self.mesh("block cap", || extrude(&shoe, 0.009));
        let seal = self.mesh("block seal", || extrude(&shoe, 0.0016));
        for s in [-1.0f32, 1.0] {
            let q = Put { out: vec3(s * 0.05, 0.22, 0.0), ..p_copy(&p) };
            self.put(&q, "Block, end cap", c, along(if s > 0.0 { 0.0202 } else { -0.0292 }), GREEN);
            let q = Put { out: vec3(s * 0.075, 0.22, 0.0), ..p_copy(&p) };
            self.put(&q, "Block, seal", seal, along(if s > 0.0 { 0.0293 } else { -0.0309 }), RUBBER);
            self.screw(&q, 0.002, 0.008, vec3(s * 0.031, 0.043, BEAM_Z + 0.011), Vec3::X * s);
            self.screw(&q, 0.002, 0.008, vec3(s * 0.031, 0.043, BEAM_Z - 0.011), Vec3::X * s);
        }
        let bead = self.mesh("rail ball", || ball(0.0016, 14));
        let q = Put { cut: 0, out: vec3(0.0, 0.18, 0.0), ..p_copy(&p) };
        for (z, y, back) in [(0.0078f32, 0.0262f32, 0.0045f32), (-0.0078, 0.0262, 0.0045), (0.0078, 0.0322, -0.0), (-0.0078, 0.0322, -0.0)] {
            // Loaded row along the rail, and the way back through the block
            let side = z.signum() * 0.0052;
            for i in 0..12 {
                let x = -0.0185 + 0.00335 * i as f32;
                self.put(&q, "Rail ball, loaded", bead, t(x, y, BEAM_Z + z), CHROME);
                self.put(&q, "Rail ball, on the way back", bead, t(x, y + back, BEAM_Z + z + side), CHROME);
            }
            for s in [-1.0f32, 1.0] {
                for k in 0..2 {
                    let a = PI * (k as f32 + 0.75) / 2.5;
                    self.put(
                        &q,
                        "Rail ball, turning",
                        bead,
                        t(s * (0.0200 + 0.0026 * a.sin()), y + back * 0.5 * (1.0 - a.cos()), BEAM_Z + z + side * 0.5 * (1.0 - a.cos())),
                        CHROME,
                    );
                }
            }
        }

        // The plate that carries everything
        p.cut = 0;
        p.out = vec3(0.0, 0.30, 0.0);
        let plate = self.mesh("carriage plate", || bevelled(&rounded(0.130, 0.150, 0.010), 0.006, 0.0006));
        self.put(&p, "Carriage plate", plate, t(0.0, 0.048, 0.720) * Mat4::from_rotation_x(-PI / 2.0), DARK_ALU);
        for (x, z) in [(-0.013, -0.013), (0.013, -0.013), (-0.013, 0.013), (0.013, 0.013)] {
            self.screw(&p, 0.004, 0.012, vec3(x, 0.054, BEAM_Z + z), Vec3::Y);
        }
        // Belt clamp: a toothed jaw behind and a lid in front
        p.out = vec3(0.0, 0.36, 0.02);
        self.boxy(&p, "Belt clamp, jaw", [0.060, 0.011, 0.026], vec3(0.0, 0.0600, 0.784), ALU);
        for z in [0.7765, 0.7915] {
            self.boxy(&p, "Belt clamp, lid", [0.060, 0.018, 0.0060], vec3(0.0, 0.0750, z + if z > 0.784 { 0.0012 } else { -0.0012 }), ALU);
        }
        for x in [-0.022, 0.0, 0.022] {
            self.screw(&p, 0.004, 0.016, vec3(x, 0.0750, 0.7957), Vec3::Z);
        }
        // Arm for the cable chain, over the belt to the back
        p.out = vec3(0.0, 0.26, 0.08);
        self.boxy(&p, "Chain arm", [0.022, 0.060, 0.003], vec3(0.046, 0.022, 0.7965), DARK_ALU);
    }

    fn keeper(&mut self) {
        let mut p = Put { group: Group::Keeper, out: vec3(0.0, 0.46, 0.0), motion: Motion::Carriage, cut: 0, base: Mat4::IDENTITY };
        let tube = self.mesh("carbon tube", || pipe(0.0068, 0.008, 0.700, 32));
        for s in [-1.0f32, 1.0] {
            let x = s * 0.045;
            self.put(&p, "Carbon tube", tube, t(x, 0.068, 0.045), CARBON);
            let q = Put { out: vec3(0.0, 0.40, 0.0), ..p_copy(&p) };
            for z in [0.664, 0.726] {
                self.boxy(&q, "Tube clamp", [0.026, 0.0135, 0.018], vec3(x, 0.0610, z), ORANGE);
                self.boxy(&q, "Tube clamp, lid", [0.026, 0.0065, 0.018], vec3(x, 0.0775, z), ORANGE);
                for d in [-0.0105, 0.0105] {
                    self.screw(&q, 0.003, 0.020, vec3(x + d, 0.0808, z), Vec3::Y);
                }
            }
            // Roller in the floor guide
            let q = Put { out: vec3(0.0, 0.46, -0.0), ..p_copy(&p) };
            self.rod(&q, "Roller pin", 0.003, 0.040, vec3(x, 0.068, 0.012), Vec3::Z, STEEL);
            self.bearing(&q, 0.003, 0.0085, 0.006, t(x, 0.068, 0.012));
        }
        let q = Put { group: Group::Keeper, out: vec3(0.0, 0.20, 0.0), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        for s in [-1.0f32, 1.0] {
            self.boxy(&q, "Floor guide", [1.00, 0.003, 0.016], vec3(0.0, 0.068 + s * 0.0108, 0.008), ALU);
        }
        self.boxy(&q, "Floor guide, bottom", [1.00, 0.0246, 0.002], vec3(0.0, 0.068, 0.001), ALU);

        // Body: honeycomb plate, foam, number and gloves
        p.out = vec3(0.0, 0.54, 0.0);
        let back = self.mesh("back plate", || bevelled(&rounded(0.226, 0.546, 0.035), 0.003, 0.0004));
        self.put(&p, "Back plate", back, t(0.0, 0.0790, 0.320) * Mat4::from_rotation_x(-PI / 2.0), Stuff { pattern: 8, ..CARBON });
        p.out = vec3(0.0, 0.66, 0.0);
        let hole = |r: f32, z0: f32, z1: f32| pipe(r - 0.0012, r, z1 - z0, 6);
        let comb = self.mesh("honeycomb cell", || hole(0.0098, 0.0, 0.0050));
        for i in 0..13 {
            for j in 0..32 {
                let x = -0.102 + 0.0170 * i as f32;
                let z = 0.064 + 0.0166 * j as f32 + if i % 2 == 1 { 0.0083 } else { 0.0 };
                if z < 0.578 && !(x.abs() > 0.09 && !(0.085..0.555).contains(&z)) {
                    let q = Put { out: vec3(0.0, 0.60, 0.0), ..p_copy(&p) };
                    self.put(&q, "Honeycomb cell", comb, t(x, 0.0820, z) * Mat4::from_rotation_x(-PI / 2.0) * Mat4::from_rotation_z(0.0), GREY);
                }
            }
        }
        let foam = self.mesh("foam", || {
            let o = |k: f32| rounded(0.240 - k, 0.560 - k, 0.040 - 0.3 * k);
            loft(&[(o(0.002), 0.0), (o(0.0), 0.001), (o(0.0), 0.008), (o(0.004), 0.0112), (o(0.012), 0.013)])
        });
        self.put(&p, "Foam plate", foam, t(0.0, 0.0870, 0.320) * Mat4::from_rotation_x(-PI / 2.0), FOAM);
        // A shirt: dark shoulders, a stripe and the number 1
        let flat = |x: f32, y: f32, z: f32| t(x, y, z) * Mat4::from_rotation_x(-PI / 2.0);
        let one = self.mesh("one", || {
            extrude(
                &[
                    vec2(-0.012, -0.055),
                    vec2(0.014, -0.055),
                    vec2(0.014, 0.055),
                    vec2(-0.004, 0.055),
                    vec2(-0.034, 0.032),
                    vec2(-0.022, 0.016),
                    vec2(-0.012, 0.024),
                ],
                0.0012,
            )
        });
        p.out = vec3(0.0, 0.70, 0.0);
        self.put(&p, "Number", one, Mat4::from_cols(Vec4::new(-1.0, 0.0, 0.0, 0.0), Vec4::Z, Vec4::Y, Vec4::new(-0.004, 0.0998, 0.330, 1.0)), WHITE);
        for z in [0.115, 0.135, 0.155] {
            self.boxy(&p, "Stripe", [0.236, 0.0012, 0.0075], vec3(0.0, 0.1002, z), PLASTIC);
        }
        let shoulder = self.mesh("shoulder", || {
            extrude(
                &[
                    vec2(-0.112, 0.0),
                    vec2(-0.03, 0.0),
                    vec2(0.0, -0.030),
                    vec2(0.03, 0.0),
                    vec2(0.112, 0.0),
                    vec2(0.112, 0.038),
                    vec2(0.100, 0.050),
                    vec2(-0.100, 0.050),
                    vec2(-0.112, 0.038),
                ],
                0.0010,
            )
        });
        self.put(&p, "Collar", shoulder, Mat4::from_cols(Vec4::new(-1.0, 0.0, 0.0, 0.0), Vec4::Z, Vec4::Y, Vec4::new(0.0, 0.0998, 0.536, 1.0)), PLASTIC);
        // Gloves: palm, four fingers and a thumb each
        for s in [-1.0f32, 1.0] {
            let q = Put { out: vec3(s * 0.06, 0.76, 0.0), ..p_copy(&p) };
            let palm = self.mesh("palm", || bevelled(&rounded(0.050, 0.046, 0.014), 0.007, 0.002));
            self.put(&q, "Glove, palm", palm, flat(s * 0.084, 0.0985, 0.440), WHITE);
            self.boxy(&q, "Glove, cuff", [0.044, 0.008, 0.012], vec3(s * 0.084, 0.1020, 0.412), PLASTIC);
            for f in 0..4 {
                let l = [0.030, 0.036, 0.034, 0.026][f];
                let k = self.mesh(format!("finger {f}"), || rod(0.0056, l, 0.004, 16));
                let x = s * (0.084 + (f as f32 - 1.5) * 0.0125);
                self.put(&q, "Glove, finger", k, t(x, 0.1015, 0.456) * Mat4::from_rotation_y(s * (f as f32 - 1.5) * 0.09), WHITE);
            }
            let k = self.mesh("thumb", || rod(0.0060, 0.027, 0.004, 16));
            self.put(&q, "Glove, thumb", k, t(s * 0.064, 0.1015, 0.437) * Mat4::from_rotation_y(-s * 0.95), WHITE);
        }

        // Neck and head. The eyes show where the ball is.
        p.out = vec3(0.0, 0.62, 0.14);
        self.boxy(&p, "Neck", [0.034, 0.006, 0.125], vec3(0.0, 0.0950, 0.775), DARK_ALU);
        self.boxy(&p, "Neck, foot", [0.034, 0.040, 0.006], vec3(0.0, 0.0750, 0.7135), DARK_ALU);
        p.motion = Motion::Head;
        let skull = self.mesh("skull", || {
            let o = |w: f32, h: f32, r: f32| rounded(w, h, r);
            loft(&[
                (o(0.050, 0.044, 0.018), 0.0),
                (o(0.078, 0.064, 0.026), 0.008),
                (o(0.088, 0.072, 0.030), 0.024),
                (o(0.088, 0.072, 0.030), 0.048),
                (o(0.076, 0.062, 0.028), 0.064),
                (o(0.046, 0.038, 0.018), 0.073),
            ])
        });
        self.put(&p, "Head, printed", skull, t(0.0, 0.100, 0.838), ORANGE);
        let visor = self.mesh("visor", || bevelled(&rounded(0.066, 0.030, 0.012), 0.006, 0.002));
        p.out = vec3(0.0, 0.70, 0.14);
        self.put(&p, "Visor", visor, flat(0.0, 0.1325, 0.874), stuff([0.01, 0.011, 0.014], 0.06, 0.3, 0));
        for s in [-1.0f32, 1.0] {
            let eye = self.mesh("eye", || rod(0.0068, 0.0016, 0.0006, 24));
            p.out = vec3(0.0, 0.74, 0.14);
            self.put(&p, "Eye lamp", eye, flat(s * 0.016, 0.1380, 0.874), Stuff { light: 7.0, ..stuff([0.55, 0.85, 1.0], 0.4, 0.0, 0) });
            let ear = self.mesh("ear", || rod(0.015, 0.008, 0.002, 28));
            p.out = vec3(s * 0.05, 0.62, 0.14);
            self.put(&p, "Ear cap", ear, t(s * 0.0425, 0.100, 0.874) * to(Vec3::X * s), PLASTIC);
        }
    }

    fn motor(&mut self) {
        // Along +y: end of the shaft with the pulley in front, encoder at the back.
        let base = Mat4::from_translation(vec3(-WHEEL_X, 0.0, BELT_Z)) * to(Vec3::Y);
        let axis = vec3(-WHEEL_X, 0.0, BELT_Z);
        let turn = Motion::Turn(axis, 1.0 / WHEEL_R);
        let still = |y: f32, cut| Put { group: Group::Motor, out: vec3(0.0, y, 0.0), motion: Motion::Fixed, cut, base };
        let spin = |y: f32, cut| Put { group: Group::Motor, out: vec3(0.0, y, 0.0), motion: turn, cut, base };

        // Plate on the beam
        let p = Put { group: Group::Motor, out: vec3(0.0, 0.06, 0.0), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        let plate = self.mesh("motor plate", || {
            let o = rounded(0.092, 0.150, 0.012);
            bevelled(&o, 0.006, 0.0005)
        });
        self.put(&p, "Motor plate", plate, t(-WHEEL_X, 0.045, 0.765) * Mat4::from_rotation_x(-PI / 2.0), DARK_ALU);
        for x in [-0.03, 0.03] {
            self.boxy(&p, "Spacer", [0.024, 0.0250, 0.034], vec3(-WHEEL_X + x, 0.0325, 0.712), ALU);
            self.screw(&p, 0.006, 0.030, vec3(-WHEEL_X + x, 0.051, 0.712), Vec3::Y);
        }
        for k in 0..4 {
            let q = Vec2::from_angle(PI / 4.0 + PI / 2.0 * k as f32) * 0.0155;
            self.screw(&p, 0.004, 0.012, vec3(-WHEEL_X + q.x, 0.051, BELT_Z + q.y), Vec3::Y);
        }

        // Standing part: flange, tube, stator
        let flange = self.mesh("motor flange", || {
            lathe(&[(0.0085, 0.0), (0.0235, 0.0), (0.0245, 0.001), (0.0245, 0.006), (0.0125, 0.008), (0.0125, 0.0100), (0.0085, 0.0100)], 56, true)
                .moved(|v| vec3(v.x, v.y, -v.z))
        });
        self.put(&still(0.02, 1), "Motor flange", flange, t(0.0, 0.0, 0.045), ALU);
        let tube = self.mesh("stator tube", || pipe(0.0085, 0.0112, 0.046, 40));
        self.put(&still(-0.02, 1), "Bearing tube", tube, t(0.0, 0.0, -0.011), ALU);

        let teeth = 12;
        let steel = self.mesh("stator sheet", || {
            let mut o = Vec::new();
            for k in 0..teeth {
                let c = TAU * k as f32 / teeth as f32;
                let w = TAU / teeth as f32;
                // Thin neck, wide shoe
                for (r, half) in [
                    (0.0125, -0.5f32),
                    (0.0130, -0.20),
                    (0.0184, -0.135),
                    (0.0193, -0.42),
                    (0.0205, -0.43),
                    (0.0205, 0.0),
                    (0.0205, 0.43),
                    (0.0193, 0.42),
                    (0.0184, 0.135),
                    (0.0130, 0.20),
                ] {
                    o.push(Vec2::from_angle(c + half * w) * r);
                }
            }
            // As a ring: outside with teeth, inside round
            let n = o.len();
            let inner: Vec<Vec2> = o.iter().map(|p| p.normalize() * 0.0112).collect();
            let (h, at) = (0.00044, |p: Vec2, z: f32| vec3(p.x, p.y, z));
            let mut s = Soup::default();
            for i in 0..n {
                let j = (i + 1) % n;
                s.quad(at(o[i], 0.0), at(o[j], 0.0), at(o[j], h), at(o[i], h));
                s.quad(at(inner[j], 0.0), at(inner[i], 0.0), at(inner[i], h), at(inner[j], h));
                s.quad(at(o[i], h), at(o[j], h), at(inner[j], h), at(inner[i], h));
                s.quad(at(o[j], 0.0), at(o[i], 0.0), at(inner[i], 0.0), at(inner[j], 0.0));
            }
            s
        });
        for k in 0..60 {
            let q = still(-0.052 - 0.00035 * (k as f32), 1);
            self.put(&q, "Stator, one sheet of steel", steel, t(0.0, 0.0, -0.0060 + 0.0005 * k as f32), LAMINATE);
        }
        // A coil: two layers of wire around a tooth, radius along x
        let coil = self.mesh("coil", || {
            let mut path = Vec::new();
            for layer in 0..2 {
                let grow = 0.00085 * layer as f32;
                let turns = 6;
                for i in 0..turns * 16 {
                    let f = i as f32 / (turns * 16) as f32;
                    let f = if layer == 0 { f } else { 1.0 - f };
                    let a = TAU * i as f32 / 16.0;
                    let (c, s) = (a.cos(), a.sin());
                    // Nearly a rectangle
                    let k = (c.abs().powi(6) + s.abs().powi(6)).powf(-1.0 / 6.0);
                    let wide = 0.0019 + 0.0007 * f + grow;
                    path.push(vec3(0.0134 + 0.0046 * f, wide * c * k, (0.0161 + grow) * s * k));
                }
            }
            wire(&path, 0.00042, 6, false)
        });
        for k in 0..teeth {
            let q = still(-0.062, 1);
            self.put(&q, "Copper coil", coil, Mat4::from_rotation_z(TAU * k as f32 / teeth as f32) * t(0.0, 0.0, 0.0090), COPPER);
        }
        let ring = self.mesh("star ring", || torus(0.0150, 0.0011, 40, 8));
        for (i, z) in [-0.0085, -0.0097].into_iter().enumerate() {
            self.put(&still(-0.085 - 0.004 * i as f32, 1), "Winding connection", ring, t(0.0, 0.0, z), COPPER);
        }

        // Turning part: bell with 14 magnets, shaft, lid with openings
        let bell = self.mesh("bell", || pipe(0.0230, 0.0250, 0.0400, 72));
        self.put(&spin(-0.150, 1), "Bell", bell, t(0.0, 0.0, -0.0110), BLACK_STEEL);
        let magnet = self.mesh("magnet", || {
            let w = TAU / 14.0 * 0.43;
            let o: Vec<Vec2> = (0..=6)
                .map(|i| Vec2::from_angle(w * (i as f32 / 3.0 - 1.0)) * 0.0229)
                .chain((0..=6).rev().map(|i| Vec2::from_angle(w * (i as f32 / 3.0 - 1.0)) * 0.0210))
                .collect();
            extrude(&o, 0.032)
        });
        for k in 0..14 {
            let q = spin(-0.110, 1);
            let s = if k % 2 == 0 { MAGNET } else { stuff([0.40, 0.42, 0.50], 0.2, 1.0, 0) };
            self.put(&q, "Magnet", magnet, Mat4::from_rotation_z(TAU * k as f32 / 14.0) * t(0.0, 0.0, -0.0060), s);
        }
        let hub = self.mesh("bell hub", || pipe(0.0040, 0.0105, 0.0070, 40));
        self.put(&spin(-0.175, 1), "Bell, hub", hub, t(0.0, 0.0, -0.0180), ALU);
        let rim = self.mesh("bell rim", || pipe(0.0195, 0.0250, 0.0050, 72));
        self.put(&spin(-0.175, 1), "Bell, rim", rim, t(0.0, 0.0, -0.0160), ALU);
        let spoke = self.mesh("bell spoke", || block(0.0110, 0.0042, 0.0045, 0.0008));
        for k in 0..7 {
            self.put(&spin(-0.175, 1), "Bell, spoke", spoke, Mat4::from_rotation_z(TAU * k as f32 / 7.0) * t(0.0148, 0.0, -0.0138), ALU);
        }
        self.rod(&spin(0.0, 0), "Shaft, 8 mm", 0.0040, 0.110, vec3(0.0, 0.0, -0.0220), Vec3::Z, CHROME);
        let clip = self.mesh("circlip", || torus(0.0046, 0.0005, 24, 6));
        self.put(&spin(0.055, 0), "Circlip", clip, t(0.0, 0.0, 0.0523), STEEL);
        for (z, y) in [(0.0365, 0.030), (-0.0105, -0.040)] {
            self.bearing(&still(y, 1), 0.0040, 0.0083, 0.0050, t(0.0, 0.0, z));
        }

        // Encoder: magnet on the shaft, chip on a round board
        let q = spin(-0.200, 0);
        self.rod(&q, "Encoder magnet", 0.0030, 0.0025, vec3(0.0, 0.0, -0.0246), Vec3::Z, MAGNET);
        let q = still(-0.225, 0);
        let disc = self.mesh("encoder board", || rod(0.0160, 0.0016, 0.0002, 48));
        self.put(&q, "Encoder board", disc, t(0.0, 0.0, -0.0290), BOARD);
        self.boxy(&q, "Encoder chip", [0.0050, 0.0044, 0.0012], vec3(0.0, 0.0, -0.0268), PLASTIC);
        for i in 0..6 {
            self.boxy(&q, "Resistor", [0.0016, 0.0008, 0.0005], vec3(-0.008 + 0.0032 * i as f32, 0.0085, -0.0271), PLASTIC);
        }
        for k in 0..3 {
            let a = Vec2::from_angle(TAU * k as f32 / 3.0 + 0.5) * 0.0135;
            self.rod(&q, "Encoder post", 0.0014, 0.074, vec3(a.x * 2.02, a.y * 2.02, -0.029), Vec3::Z, BRASS);
        }
        let cap = self.mesh("encoder cap", || {
            lathe(&[(0.0, -0.0040), (0.0270, -0.0040), (0.0290, -0.0020), (0.0290, 0.0060), (0.0275, 0.0060), (0.0275, -0.0010), (0.0, -0.0010)], 56, false)
        });
        self.put(&still(-0.265, 1), "Encoder cap", cap, t(0.0, 0.0, -0.0330), PLASTIC);
    }

    fn belt(&mut self) {
        let p = Put { group: Group::Belt, out: vec3(0.0, 0.10, 0.10), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        let n = (LOOP / 0.005).round() as usize;
        let pitch = LOOP / n as f32;
        let back = self.mesh("belt back", || block(0.00515, 0.0150, 0.0014, 0.0001));
        let tooth = self.mesh("belt tooth", || {
            let o: Vec<Vec2> = (0..=8).map(|i| PI * i as f32 / 8.0).map(|a| vec2(0.00148 * a.cos(), -0.0021 * a.sin())).collect();
            extrude(&o, 0.0150).moved(|v| vec3(v.x, v.z - 0.0075, v.y))
        });
        for i in 0..n {
            let q = Put { motion: Motion::Belt(i as f32 * pitch), ..p_copy(&p) };
            self.put(&q, "Belt, back", back, t(0.0, 0.0, 0.0007), RUBBER);
            self.put(&q, "Belt, tooth", tooth, Mat4::IDENTITY, stuff([0.05, 0.05, 0.055], 0.6, 0.0, 0));
        }
        for (s, y) in [(-1.0f32, 0.08), (1.0, 0.05)] {
            let axis = vec3(s * WHEEL_X, 0.0, BELT_Z);
            let base = Mat4::from_translation(axis) * to(Vec3::Y);
            let q =
                |o: f32| Put { group: Group::Belt, out: vec3(0.0, y + o, 0.0), motion: Motion::Turn(axis, 1.0 / WHEEL_R), cut: 4 * u32::from(s > 0.0), base };
            let wheel = self.mesh("pulley", || extrude(&pulley(20), 0.0170));
            self.put(&q(0.06), "Pulley, 20 teeth", wheel, t(0.0, 0.0, 0.0665), ALU);
            let f = self.mesh("pulley flange", || pipe(0.0050, 0.0190, 0.0012, 56));
            for (z, o) in [(0.0653, 0.04), (0.0835, 0.09)] {
                self.put(&q(o), "Pulley flange", f, t(0.0, 0.0, z), ALU);
            }
            if s < 0.0 {
                let h = self.mesh("pulley hub", || pipe(0.0040, 0.0110, 0.0085, 40));
                self.put(&q(0.05), "Pulley hub", h, t(0.0, 0.0, 0.0565), ALU);
                for a in [0.0, PI / 2.0] {
                    self.screw(&q(0.05), 0.003, 0.005, vec3(0.0108 * f32::cos(a), 0.0108 * f32::sin(a), 0.0608), vec3(a.cos(), a.sin(), 0.0));
                }
            }
        }
        // The wheel on the other side turns on two bearings and can be pulled to tighten the belt
        let base = Mat4::from_translation(vec3(WHEEL_X, 0.0, BELT_Z)) * to(Vec3::Y);
        let q = Put { group: Group::Belt, out: vec3(0.0, 0.12, 0.0), motion: Motion::Fixed, cut: 0, base };
        for z in [0.0675, 0.0765] {
            self.bearing(&q, 0.0040, 0.0110, 0.0070, t(0.0, 0.0, z));
        }
        self.screw(&Put { out: vec3(0.0, 0.18, 0.0), ..p_copy(&q) }, 0.008, 0.050, vec3(0.0, 0.0, 0.0855), Vec3::Z);
        let p = Put { group: Group::Belt, out: vec3(0.0, 0.03, 0.0), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        let plate = self.mesh("idler plate", || bevelled(&rounded(0.070, 0.150, 0.012), 0.006, 0.0005));
        self.put(&p, "Tensioner plate", plate, t(WHEEL_X, 0.045, 0.765) * Mat4::from_rotation_x(-PI / 2.0), DARK_ALU);
        for x in [-0.02, 0.02] {
            self.boxy(&p, "Spacer", [0.024, 0.0250, 0.034], vec3(WHEEL_X + x, 0.0325, 0.712), ALU);
            self.screw(&p, 0.006, 0.030, vec3(WHEEL_X + x, 0.051, 0.712), Vec3::Y);
        }
        let k = self.mesh("nut 8", || nut(0.008));
        self.put(&p, "Lock nut", k, t(WHEEL_X, 0.045, BELT_Z) * to(Vec3::NEG_Y), STEEL);
        self.boxy(&p, "Tensioner block", [0.014, 0.018, 0.018], vec3(WHEEL_X + 0.045, 0.040, BELT_Z), ALU);
        self.screw(&p, 0.005, 0.030, vec3(WHEEL_X + 0.052, 0.040, BELT_Z), Vec3::X);
    }

    fn camera(&mut self) {
        let at = vision::MAST.map(|v| v as f32);
        let (s, c) = (vision::TILT as f32).sin_cos();
        // z forward and down, x to the right of the picture
        let base = Mat4::from_cols(Vec4::new(1.0, 0.0, 0.0, 0.0), Vec4::new(0.0, -s, -c, 0.0), Vec4::new(0.0, c, -s, 0.0), Vec4::new(at[0], at[1], at[2], 1.0));
        let f = vec3(0.0, c, -s);
        let p = |o: f32, cut| Put { group: Group::Camera, out: f * o, motion: Motion::Fixed, cut, base };
        let case = self.mesh("camera case", || {
            // Open to the front: walls and a bottom
            let (a, b) = (rounded(0.044, 0.044, 0.005), rounded(0.039, 0.039, 0.003));
            loft(&[(a.clone(), 0.0), (a, 0.030), (b.clone(), 0.030), (b, 0.0025)])
        });
        self.put(&p(-0.07, 2), "Camera case", case, t(0.0, 0.0, -0.040), DARK_ALU);
        let front = self.mesh("camera front", || {
            let o = rounded(0.044, 0.044, 0.005);
            let hole: Vec<Vec2> = o.iter().map(|v| v.normalize() * 0.0080).collect();
            let mut s = Soup::default();
            let v = |p: Vec2, z: f32| vec3(p.x, p.y, z);
            for i in 0..o.len() {
                let j = (i + 1) % o.len();
                s.quad(v(o[i], 0.0), v(o[j], 0.0), v(o[j], 0.004), v(o[i], 0.004));
                s.quad(v(hole[j], 0.0), v(hole[i], 0.0), v(hole[i], 0.004), v(hole[j], 0.004));
                s.quad(v(o[i], 0.004), v(o[j], 0.004), v(hole[j], 0.004), v(hole[i], 0.004));
                s.quad(v(o[j], 0.0), v(o[i], 0.0), v(hole[i], 0.0), v(hole[j], 0.0));
            }
            s
        });
        self.put(&p(0.03, 2), "Camera front", front, t(0.0, 0.0, -0.010), DARK_ALU);
        for (x, y) in [(-0.0185, -0.0185), (0.0185, -0.0185), (-0.0185, 0.0185), (0.0185, 0.0185)] {
            self.screw(&p(0.05, 0), 0.0025, 0.010, vec3(x, y, -0.006), Vec3::Z);
        }
        // Sensor board
        let q = p(-0.02, 0);
        self.boxy(&q, "Camera board", [0.036, 0.036, 0.0014], vec3(0.0, 0.0, -0.020), BOARD_BLACK);
        self.boxy(&q, "Image sensor, frame", [0.0110, 0.0100, 0.0014], vec3(0.0, 0.0, -0.0186), PLASTIC);
        self.boxy(&q, "Image sensor", [0.0074, 0.0050, 0.0004], vec3(0.0, 0.0, -0.0177), stuff([0.16, 0.10, 0.30], 0.05, 0.9, 0));
        self.boxy(&q, "USB chip", [0.0080, 0.0080, 0.0012], vec3(0.0, 0.0, -0.0214), PLASTIC);
        self.boxy(&q, "USB socket", [0.0090, 0.0072, 0.0032], vec3(0.0, 0.0135, -0.0224), STEEL);
        for i in 0..14 {
            let a = TAU * i as f32 / 14.0;
            self.boxy(&q, "Capacitor", [0.0016, 0.0009, 0.0008], vec3(0.0125 * a.cos(), 0.0125 * a.sin(), -0.0189), stuff([0.35, 0.24, 0.13], 0.5, 0.0, 0));
        }
        // Lens: barrel, rings and five pieces of glass
        let barrel = self.mesh("lens barrel", || {
            lathe(
                &[
                    (0.0068, 0.0),
                    (0.0078, 0.0),
                    (0.0078, 0.0080),
                    (0.0105, 0.0085),
                    (0.0105, 0.0140),
                    (0.0098, 0.0144),
                    (0.0098, 0.0152),
                    (0.0105, 0.0156),
                    (0.0105, 0.0200),
                    (0.0125, 0.0230),
                    (0.0125, 0.0270),
                    (0.0112, 0.0270),
                    (0.0085, 0.0215),
                    (0.0068, 0.0205),
                ],
                56,
                true,
            )
        });
        self.put(&p(0.09, 2), "Lens barrel", barrel, t(0.0, 0.0, -0.0120), PLASTIC);
        let knurl = self.mesh("focus ring", || {
            extrude(&(0..96).map(|i| Vec2::from_angle(TAU * i as f32 / 96.0) * if i % 2 == 0 { 0.0118 } else { 0.0112 }).collect::<Vec<_>>(), 0.0042)
        });
        self.put(&p(0.09, 2), "Focus ring", knurl, t(0.0, 0.0, 0.0035), BLACK_STEEL);
        for (i, (z, r, a, b)) in [
            (0.0080, 0.0083, 0.0030, 0.0004),
            (0.0040, 0.0066, 0.0004, -0.0012),
            (0.0008, 0.0060, 0.0018, 0.0016),
            (-0.0032, 0.0064, -0.0010, 0.0016),
            (-0.0072, 0.0066, 0.0014, 0.0010),
        ]
        .into_iter()
        .enumerate()
        {
            let g = self.mesh(format!("glass {i}"), || {
                let mut line: Vec<(f32, f32)> = (0..=8).map(|k| k as f32 / 8.0).map(|k| (r * k, -b * (1.0 - k * k) - 0.0006)).collect();
                line.extend((0..=8).rev().map(|k| k as f32 / 8.0).map(|k| (r * k, a * (1.0 - k * k) + 0.0006)));
                lathe(&line, 40, false)
            });
            self.put(&p(0.12 + 0.022 * (4 - i) as f32, 0), "Lens glass", g, t(0.0, 0.0, z), GLASS);
        }
        // Holder on the mast and two lamp bars
        let frame = Put { group: Group::Frame, out: vec3(0.0, -0.02, 0.14), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        self.bar(&frame, 1, 0.625, vec3(0.0, -0.42, 1.262), Vec3::Y, 0.0);
        // Stays, so that the arm does not swing
        for s in [-1.0f32, 1.0] {
            self.cable(
                &frame,
                "Stay of the camera arm",
                0.0045,
                &[vec3(s * 0.021, -0.40, 0.985), vec3(s * 0.021, -0.27, 1.115), vec3(s * 0.021, -0.14, 1.245)],
                STEEL,
            );
        }
        let q = Put { group: Group::Camera, out: vec3(0.0, -0.05, 0.05), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        self.boxy(&q, "Camera arm", [0.032, 0.040, 0.005], vec3(0.0, at[1] - 0.038, 1.2400), DARK_ALU);
        for s in [-1.0f32, 1.0] {
            self.boxy(&q, "Camera cheek", [0.003, 0.034, 0.040], vec3(s * 0.0240, at[1] - 0.026, 1.262), DARK_ALU);
            self.screw(&q, 0.003, 0.006, vec3(s * 0.0256, at[1] - 0.022, 1.268), Vec3::X * s);
        }
        self.boxy(&q, "Lamp arm", [0.50, 0.012, 0.012], vec3(0.0, at[1] - 0.062, 1.289), DARK_ALU);
        for s in [-1.0f32, 1.0] {
            let lamp = Mat4::from_cols(base.x_axis, base.y_axis, base.z_axis, Vec4::new(s * 0.165, at[1] - 0.045, 1.289, 1.0));
            let q = Put { group: Group::Camera, out: f * 0.08 + vec3(s * 0.05, 0.0, 0.0), motion: Motion::Fixed, cut: 0, base: lamp };
            self.boxy(&q, "Lamp, heat sink", [0.170, 0.026, 0.006], vec3(0.0, 0.0, 0.0), DARK_ALU);
            for k in 0..17 {
                self.boxy(&q, "Lamp, fin", [0.0018, 0.026, 0.010], vec3(-0.080 + 0.010 * k as f32, 0.0, -0.0075), DARK_ALU);
            }
            self.boxy(&q, "Lamp, board", [0.164, 0.018, 0.0012], vec3(0.0, 0.0, 0.0036), WHITE);
            for k in 0..14 {
                self.boxy(
                    &q,
                    "Lamp, LED",
                    [0.0052, 0.0052, 0.0012],
                    vec3(-0.0748 + 0.0115 * k as f32, 0.0, 0.0048),
                    Stuff { light: 9.0, ..stuff([1.0, 0.95, 0.86], 0.5, 0.0, 0) },
                );
            }
        }
    }

    /// Chip with legs on two or four sides.
    fn chip(&mut self, p: &Put, name: &'static str, w: f32, d: f32, h: f32, at: Vec3, legs: [usize; 2]) {
        self.boxy(p, name, [w, d, h], at + vec3(0.0, 0.0, 0.5 * h + 0.0002), PLASTIC);
        let leg = self.mesh("leg", || block(0.0011, 0.00030, 0.00035, 0.00004));
        for (n, size, out, turn) in [(legs[0], w, d, true), (legs[1], d, w, false)] {
            for i in 0..n {
                let k = (i as f32 + 0.5) / n as f32 * 0.92 - 0.46;
                for s in [-1.0f32, 1.0] {
                    let (x, y) = if turn { (k * size, s * (0.5 * out + 0.0004)) } else { (s * (0.5 * out + 0.0004), k * size) };
                    let r = if turn { Mat4::from_rotation_z(PI / 2.0) } else { Mat4::IDENTITY };
                    self.put(p, "Chip leg", leg, Mat4::from_translation(at + vec3(x, y, 0.0003)) * r, STEEL);
                }
            }
        }
    }

    /// Small parts in rows: resistors and capacitors.
    fn smd(&mut self, p: &Put, from: Vec3, step: Vec3, n: usize) {
        let body = self.mesh("smd body", || block(0.0011, 0.0010, 0.0005, 0.00005));
        let end = self.mesh("smd end", || block(0.00035, 0.00102, 0.00055, 0.00005));
        for i in 0..n {
            let at = from + step * i as f32;
            let s = if i % 3 == 0 { stuff([0.35, 0.24, 0.13], 0.5, 0.0, 0) } else { PLASTIC };
            self.put(p, "Small part, body", body, Mat4::from_translation(at), s);
            for x in [-0.0007, 0.0007] {
                self.put(p, "Small part, contact", end, Mat4::from_translation(at + vec3(x, 0.0, 0.0)), STEEL);
            }
        }
    }

    fn can(&mut self, p: &Put, r: f32, h: f32, at: Vec3) {
        let k = self.mesh(format!("can {r} {h}"), || {
            lathe(
                &[
                    (0.0, 0.0),
                    (0.94 * r, 0.0),
                    (r, 0.03 * h),
                    (r, 0.07 * h),
                    (0.92 * r, 0.10 * h),
                    (r, 0.13 * h),
                    (r, 0.96 * h),
                    (0.93 * r, h),
                    (0.80 * r, h),
                    (0.78 * r, 0.985 * h),
                    (0.0, 0.985 * h),
                ],
                32,
                false,
            )
        });
        self.put(p, "Capacitor", k, Mat4::from_translation(at), stuff([0.02, 0.03, 0.09], 0.3, 0.0, 0));
        self.rod(p, "Capacitor, top", 0.78 * r, 0.0003, at + vec3(0.0, 0.0, 0.985 * h), Vec3::Z, ALU);
        self.boxy(p, "Capacitor, stripe", [0.10 * r, 0.5 * r, 0.8 * h], at + vec3(0.965 * r, 0.0, 0.53 * h), GREY);
    }

    fn electronics(&mut self) {
        let up = |z: f32| Put { group: Group::Electronics, out: vec3(0.0, -0.05, z), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        let z0 = 0.7575;
        let tray = self.mesh("tray", || bevelled(&rounded(0.84, 0.245, 0.010), 0.003, 0.0005));
        self.put(&up(0.06), "Electronics tray", tray, t(0.0, -0.152, 0.7545), DARK_ALU);
        for s in [-1.0f32, 1.0] {
            self.boxy(&up(0.06), "Tray edge", [0.003, 0.245, 0.018], vec3(s * 0.42, -0.152, 0.763), DARK_ALU);
            self.boxy(&up(0.03), "Tray support", [0.030, 0.22, 0.006], vec3(s * 0.30, -0.13, 0.7475), ALU);
            for y in [-0.05, -0.24] {
                self.screw(&up(0.06), 0.005, 0.012, vec3(s * 0.30, y, 0.7575), Vec3::Z);
            }
        }

        // Power supply: perforated cover over transformer, choke, capacitors
        let c = vec3(0.285, -0.150, z0);
        let q = up(0.12);
        self.boxy(&q, "Supply, bottom", [0.215, 0.115, 0.002], c + vec3(0.0, 0.0, 0.001), ALU);
        self.boxy(&q, "Supply, board", [0.200, 0.106, 0.0016], c + vec3(0.0, 0.0, 0.007), stuff([0.16, 0.085, 0.02], 0.5, 0.0, 5));
        let b = c + vec3(0.0, 0.0, 0.0078);
        self.boxy(&q, "Transformer, core", [0.042, 0.036, 0.030], b + vec3(0.0, 0.0, 0.015), BLACK_STEEL);
        self.boxy(&q, "Transformer, winding", [0.030, 0.046, 0.022], b + vec3(0.0, 0.0, 0.015), stuff([0.75, 0.50, 0.05], 0.4, 0.0, 0));
        let choke = self.mesh("choke", || torus(0.010, 0.0045, 32, 12));
        self.put(&q, "Choke", choke, Mat4::from_translation(b + vec3(0.050, 0.030, 0.006)), YELLOW);
        for k in 0..18 {
            let w = self.mesh("choke wire", || torus(0.0053, 0.0008, 16, 6));
            let a = TAU * k as f32 / 18.0;
            self.put(
                &q,
                "Choke, winding",
                w,
                Mat4::from_translation(b + vec3(0.050 + 0.010 * a.cos(), 0.030 + 0.010 * a.sin(), 0.006))
                    * Mat4::from_rotation_z(a)
                    * Mat4::from_rotation_x(PI / 2.0),
                COPPER,
            );
        }
        for (x, y) in [(-0.055, 0.025), (-0.055, -0.020), (0.052, -0.014), (0.075, -0.014)] {
            self.can(&q, 0.0105, 0.030, b + vec3(x, y, 0.0));
        }
        for (x, n) in [(-0.028, 7), (0.030, 7)] {
            self.boxy(&q, "Heat sink, foot", [0.004, 0.090, 0.030], b + vec3(x, 0.0, 0.015), ALU);
            for k in 0..n {
                self.boxy(&q, "Heat sink, fin", [0.010, 0.0016, 0.030], b + vec3(x + 0.006 * f32::signum(x), -0.040 + 0.0133 * k as f32, 0.015), ALU);
            }
        }
        self.smd(&q, b + vec3(-0.090, -0.045, 0.0004), vec3(0.0045, 0.0, 0.0), 12);
        // Cover with rows of holes, in the wall that the cut opens
        let q = Put { cut: 4, ..up(0.24) };
        let lid = self.mesh("supply cover", || {
            let a = rounded(0.215, 0.115, 0.002);
            let s = loft(&[(a.clone(), 0.048), (a.clone(), 0.0)]);
            // No bottom: only the skin and the lid
            let keep: Vec<_> = s.0.into_iter().filter(|t| !t.iter().all(|p| p.z < 1e-6)).collect();
            Soup(keep)
        });
        self.put(&q, "Supply, cover", lid, Mat4::from_translation(c + vec3(0.0, 0.0, 0.002)), ALU);
        let hole = self.mesh("vent", || extrude(&circle(0.0024, 6), 0.0003));
        for i in 0..24 {
            for j in 0..11 {
                let x = -0.088 + 0.0072 * i as f32 + if j % 2 == 1 { 0.0036 } else { 0.0 };
                self.put(&q, "Vent opening", hole, Mat4::from_translation(c + vec3(x, -0.036 + 0.0066 * j as f32, 0.0500)), RUBBER);
            }
        }
        let q = up(0.12);
        for k in 0..7 {
            let at = c + vec3(-0.1165, -0.040 + 0.0105 * k as f32, 0.012);
            self.boxy(&q, "Supply, terminal", [0.012, 0.0095, 0.014], at, PLASTIC);
            self.screw(&q, 0.003, 0.004, at + vec3(0.0, 0.0, 0.0065), Vec3::Z);
        }

        // Motor driver
        let c = vec3(-0.300, -0.095, z0 + 0.008);
        let q = up(0.16);
        for (x, y) in [(-0.046, -0.030), (0.046, -0.030), (-0.046, 0.030), (0.046, 0.030)] {
            self.rod(&up(0.10), "Spacer bolt", 0.0025, 0.008, vec3(c.x + x, c.y + y, z0), Vec3::Z, BRASS);
            self.screw(&q, 0.003, 0.006, c + vec3(x, y, 0.0016), Vec3::Z);
        }
        self.boxy(&q, "Motor driver, board", [0.102, 0.070, 0.0016], c + vec3(0.0, 0.0, 0.0008), BOARD_BLACK);
        let b = c + vec3(0.0, 0.0, 0.0016);
        for k in 0..6 {
            let at = b + vec3(-0.036 + 0.0125 * k as f32, 0.014, 0.0);
            self.chip(&q, "Power transistor", 0.0092, 0.0080, 0.0022, at, [4, 0]);
        }
        self.boxy(&up(0.20), "Driver, heat sink foot", [0.080, 0.018, 0.004], b + vec3(-0.004, 0.014, 0.0048), ALU);
        for k in 0..13 {
            self.boxy(&up(0.20), "Driver, heat sink fin", [0.0018, 0.018, 0.012], b + vec3(-0.0415 + 0.00625 * k as f32, 0.014, 0.0126), ALU);
        }
        for k in 0..4 {
            self.can(&q, 0.0062, 0.021, b + vec3(-0.036 + 0.0145 * k as f32, -0.006, 0.0));
        }
        self.chip(&q, "Driver chip", 0.0100, 0.0100, 0.0013, b + vec3(0.034, -0.010, 0.0), [12, 12]);
        self.chip(&q, "Current amplifier", 0.0050, 0.0040, 0.0013, b + vec3(0.034, 0.004, 0.0), [4, 0]);
        self.smd(&q, b + vec3(-0.044, -0.0185, 0.0003), vec3(0.0037, 0.0, 0.0), 22);
        self.smd(&q, b + vec3(-0.044, -0.0220, 0.0003), vec3(0.0037, 0.0, 0.0), 22);
        for k in 0..5 {
            let at = b + vec3(-0.036 + 0.016 * k as f32, 0.0300, 0.0045);
            self.boxy(&q, "Screw terminal", [0.013, 0.009, 0.009], at, ORANGE);
            self.screw(&q, 0.003, 0.004, at + vec3(0.0, 0.0, 0.0040), Vec3::Z);
        }
        self.rod(&q, "Lamp: power", 0.0012, 0.0010, b + vec3(0.046, -0.022, 0.0), Vec3::Z, Stuff { light: 6.0, ..stuff([0.1, 1.0, 0.25], 0.4, 0.0, 0) });

        // Controller on its carrier board
        let c = vec3(-0.305, -0.205, z0 + 0.008);
        for (x, y) in [(-0.040, -0.022), (0.040, -0.022), (-0.040, 0.022), (0.040, 0.022)] {
            self.rod(&up(0.10), "Spacer bolt", 0.0025, 0.008, vec3(c.x + x, c.y + y, z0), Vec3::Z, BRASS);
            self.screw(&q, 0.003, 0.006, c + vec3(x, y, 0.0016), Vec3::Z);
        }
        self.boxy(&q, "Carrier board", [0.090, 0.054, 0.0016], c + vec3(0.0, 0.0, 0.0008), BOARD);
        let b = c + vec3(-0.008, 0.0, 0.0016);
        let pin = self.mesh("pin", || rod(0.0004, 0.0085, 0.0001, 8));
        for s in [-1.0f32, 1.0] {
            self.boxy(&q, "Socket strip", [0.051, 0.0025, 0.0060], b + vec3(0.0, s * 0.0089, 0.0030), PLASTIC);
            for k in 0..20 {
                self.put(&q, "Pin", pin, Mat4::from_translation(b + vec3(-0.0241 + 0.00254 * k as f32, s * 0.0089, 0.0)), BRASS);
            }
        }
        let o = up(0.20);
        let b2 = b + vec3(0.0, 0.0, 0.0068);
        self.boxy(&o, "Controller board", [0.051, 0.021, 0.0010], b2, GREEN);
        self.chip(&o, "Controller chip", 0.0070, 0.0070, 0.0009, b2 + vec3(0.002, 0.0, 0.0005), [14, 14]);
        self.chip(&o, "Memory", 0.0040, 0.0030, 0.0008, b2 + vec3(-0.009, 0.003, 0.0005), [4, 0]);
        self.boxy(&o, "Crystal", [0.0032, 0.0025, 0.0009], b2 + vec3(0.010, -0.0040, 0.0010), STEEL);
        self.boxy(&o, "USB socket", [0.0075, 0.0080, 0.0028], b2 + vec3(-0.0235, 0.0, 0.0019), STEEL);
        self.smd(&o, b2 + vec3(0.013, -0.002, 0.0008), vec3(0.0, 0.0021, 0.0), 4);
        self.smd(&o, b2 + vec3(0.017, -0.004, 0.0008), vec3(0.0, 0.0021, 0.0), 5);
        self.rod(&o, "Lamp: alive", 0.0010, 0.0008, b2 + vec3(-0.016, 0.0055, 0.0005), Vec3::Z, Stuff { light: 6.0, ..stuff([0.15, 1.0, 0.3], 0.4, 0.0, 0) });
        for k in 0..6 {
            self.boxy(&q, "Plug", [0.0060, 0.0065, 0.0070], c + vec3(0.0355, -0.017 + 0.0068 * k as f32, 0.0051), WHITE);
        }

        // Rail with fuses, relay and terminals
        let y = -0.225;
        self.boxy(&up(0.08), "Mounting rail", [0.360, 0.035, 0.0015], vec3(-0.030, y, z0 + 0.0055), STEEL);
        for s in [-1.0f32, 1.0] {
            self.boxy(&up(0.08), "Mounting rail, edge", [0.360, 0.0015, 0.0060], vec3(-0.030, y + s * 0.0135, z0 + 0.0030), STEEL);
        }
        let z = z0 + 0.0065;
        for k in 0..2 {
            let x = -0.195 + 0.019 * k as f32;
            self.boxy(&q, "Fuse switch", [0.0176, 0.062, 0.048], vec3(x, y, z + 0.024), WHITE);
            self.boxy(&q, "Fuse switch, front", [0.0176, 0.040, 0.012], vec3(x, y, z + 0.054), WHITE);
            self.boxy(&q, "Fuse switch, lever", [0.0110, 0.0075, 0.013], vec3(x, y + 0.006, z + 0.063), BLUE);
        }
        self.boxy(&q, "Safety relay", [0.0360, 0.066, 0.056], vec3(-0.146, y, z + 0.028), YELLOW);
        self.boxy(&q, "Safety relay, front", [0.0330, 0.040, 0.0100], vec3(-0.146, y, z + 0.0605), PLASTIC);
        for k in 0..3 {
            self.rod(
                &q,
                "Lamp of the relay",
                0.0014,
                0.0010,
                vec3(-0.156 + 0.010 * k as f32, y + 0.012, z + 0.0655),
                Vec3::Z,
                Stuff { light: 5.0, ..stuff([0.15, 1.0, 0.3], 0.4, 0.0, 0) },
            );
        }
        for k in 0..18 {
            let x = -0.118 + 0.0064 * k as f32;
            let s = [GREY, GREY, BLUE, GREEN, GREY, RED][k % 6];
            self.boxy(&q, "Terminal", [0.0060, 0.050, 0.030], vec3(x, y, z + 0.015), s);
            for d in [-1.0f32, 1.0] {
                self.screw(&q, 0.003, 0.004, vec3(x, y + d * 0.017, z + 0.0290), Vec3::Z);
            }
        }
        self.boxy(&q, "End clamp", [0.008, 0.046, 0.034], vec3(0.002, y, z + 0.017), PLASTIC);

        // Brake resistor in its finned gold case
        let c = vec3(0.075, -0.090, z0);
        self.boxy(&q, "Brake resistor, body", [0.110, 0.030, 0.026], c + vec3(0.0, 0.0, 0.013), GOLD);
        for k in 0..8 {
            for s in [-1.0f32, 1.0] {
                self.boxy(&q, "Brake resistor, fin", [0.110, 0.008, 0.0015], c + vec3(0.0, s * 0.0185, 0.003 + 0.0031 * k as f32), GOLD);
            }
        }
        for s in [-1.0f32, 1.0] {
            self.rod(&q, "Brake resistor, contact", 0.0022, 0.012, c + vec3(s * 0.055, 0.0, 0.013), Vec3::X * s, STEEL);
        }
        // Step-down converter
        let c = vec3(-0.090, -0.095, z0 + 0.006);
        self.boxy(&q, "Converter 5 V, board", [0.050, 0.026, 0.0014], c, BLUE);
        self.boxy(&q, "Converter, coil", [0.012, 0.012, 0.007], c + vec3(0.004, 0.0, 0.0042), BLACK_STEEL);
        self.can(&q, 0.004, 0.011, c + vec3(0.018, 0.0, 0.0007));
        self.can(&q, 0.004, 0.011, c + vec3(-0.018, 0.0, 0.0007));
        self.chip(&q, "Converter chip", 0.006, 0.005, 0.0014, c + vec3(-0.008, 0.0, 0.0007), [4, 0]);
        // Fan for driver and resistor
        let c = vec3(-0.205, -0.095, z0 + 0.0215);
        let ring = self.mesh("fan frame", || {
            let o = rounded(0.040, 0.040, 0.004);
            let i: Vec<Vec2> = o.iter().map(|v| v.normalize() * 0.0185).collect();
            let v = |p: Vec2, z: f32| vec3(p.x, p.y, z);
            let mut s = Soup::default();
            for a in 0..o.len() {
                let b = (a + 1) % o.len();
                s.quad(v(o[a], 0.0), v(o[b], 0.0), v(o[b], 0.010), v(o[a], 0.010));
                s.quad(v(i[b], 0.0), v(i[a], 0.0), v(i[a], 0.010), v(i[b], 0.010));
                s.quad(v(o[a], 0.010), v(o[b], 0.010), v(i[b], 0.010), v(i[a], 0.010));
                s.quad(v(o[b], 0.0), v(o[a], 0.0), v(i[a], 0.0), v(i[b], 0.0));
            }
            s
        });
        let turn = Mat4::from_translation(c) * to(Vec3::NEG_X);
        self.put(&q, "Fan, frame", ring, turn, PLASTIC);
        let f = Put { motion: Motion::Fan(c), ..up(0.16) };
        let hub = self.mesh("fan hub", || rod(0.0080, 0.0085, 0.001, 28));
        self.put(&f, "Fan, hub", hub, turn, PLASTIC);
        let blade = self.mesh("fan blade", || block(0.0100, 0.0085, 0.0009, 0.0002));
        for k in 0..7 {
            self.put(
                &f,
                "Fan, blade",
                blade,
                turn * Mat4::from_rotation_z(TAU * k as f32 / 7.0) * t(0.0125, 0.0, 0.0048) * Mat4::from_rotation_x(0.65),
                PLASTIC,
            );
        }
        // Cable duct with slots
        for i in 0..52 {
            for d in [-1.0f32, 1.0] {
                self.boxy(
                    &up(0.08),
                    "Cable duct, finger",
                    [0.0050, 0.0014, 0.026],
                    vec3(-0.120 + 0.0080 * i as f32 - 0.06, -0.150 + d * 0.0125, z0 + 0.013),
                    GREY,
                );
            }
        }
        self.boxy(&up(0.08), "Cable duct, bottom", [0.416, 0.026, 0.0014], vec3(0.024, -0.150, z0 + 0.0007), GREY);
    }

    fn cables(&mut self) {
        let p = Put { group: Group::Cables, out: vec3(0.0, -0.03, 0.10), motion: Motion::Fixed, cut: 0, base: Mat4::IDENTITY };
        // Three motor wires from the stator to the driver
        for (k, s) in [BLUE, YELLOW, RED].into_iter().enumerate() {
            let d = 0.0065 * k as f32;
            let end = vec3(-0.336 + 0.016 * k as f32, -0.060, 0.7735);
            self.cable(
                &p,
                "Motor wire",
                0.0024,
                &[
                    vec3(-0.612 + d, 0.030, 0.773),
                    vec3(-0.585 + d, -0.006, 0.762),
                    vec3(-0.530, -0.030 - d, 0.7580),
                    vec3(-0.440, -0.040 - d, 0.7620),
                    vec3(-0.370 + d, -0.040, 0.7850),
                    end + vec3(0.0, 0.012, 0.010),
                    end,
                ],
                s,
            );
        }
        self.cable(
            &p,
            "Encoder cable",
            0.0021,
            &[
                vec3(-0.62, -0.036, 0.788),
                vec3(-0.600, -0.055, 0.762),
                vec3(-0.520, -0.110, 0.7590),
                vec3(-0.420, -0.190, 0.7640),
                vec3(-0.360, -0.250, 0.7620),
                vec3(-0.300, -0.250, 0.7650),
                vec3(-0.258, -0.222, 0.7720),
            ],
            GREY,
        );
        // Camera: down the mast
        self.cable(
            &p,
            "Camera cable",
            0.0026,
            &[
                vec3(0.0, 0.215, 1.285),
                vec3(0.012, 0.170, 1.286),
                vec3(0.014, 0.0, 1.286),
                vec3(0.014, -0.34, 1.286),
                vec3(0.018, -0.434, 1.270),
                vec3(0.024, -0.432, 1.215),
                vec3(0.027, -0.402, 1.140),
                vec3(0.027, -0.402, 0.900),
                vec3(0.027, -0.402, 0.30),
                vec3(0.030, -0.402, 0.08),
                vec3(0.10, -0.440, 0.010),
                vec3(0.45, -0.70, 0.004),
                vec3(1.10, -1.10, 0.004),
            ],
            PLASTIC,
        );
        for z in [1.10, 0.95, 0.60, 0.40, 0.20] {
            let k = self.mesh("clip", || block(0.012, 0.012, 0.010, 0.001));
            self.put(&p, "Cable clip", k, t(0.026, -0.402, z), PLASTIC);
        }
        // Supply to driver, and brake resistor
        for (k, s) in [RED, PLASTIC].into_iter().enumerate() {
            let d = 0.010 * k as f32;
            self.cable(
                &p,
                "Power wire",
                0.0022,
                &[
                    vec3(0.166, -0.180 + d, 0.776),
                    vec3(0.150, -0.170 + d, 0.782),
                    vec3(0.130, -0.150, 0.772 + 0.4 * d),
                    vec3(-0.100, -0.150, 0.770 + 0.4 * d),
                    vec3(-0.215, -0.146, 0.770 + 0.4 * d),
                    vec3(-0.250, -0.090, 0.790),
                    vec3(-0.272 + 1.6 * d, -0.050, 0.787),
                    vec3(-0.288 + 1.6 * d, -0.062, 0.7735),
                ],
                s,
            );
            self.cable(
                &p,
                "Brake wire",
                0.0018,
                &[
                    vec3(0.018 + 11.6 * d, -0.090, 0.7705),
                    vec3(0.004 + 13.6 * d, -0.100, 0.772),
                    vec3(0.020 + 9.0 * d, -0.140, 0.774),
                    vec3(-0.080, -0.149, 0.778),
                    vec3(-0.180, -0.146, 0.778),
                ],
                WHITE,
            );
        }
        self.cable(
            &p,
            "Mains cable",
            0.0042,
            &[
                vec3(0.166, -0.114, 0.776),
                vec3(0.150, -0.112, 0.790),
                vec3(0.135, -0.190, 0.780),
                vec3(0.140, -0.300, 0.755),
                vec3(0.150, -0.400, 0.640),
                vec3(0.170, -0.430, 0.300),
                vec3(0.220, -0.470, 0.020),
                vec3(0.60, -0.80, 0.0045),
                vec3(1.40, -1.25, 0.0045),
            ],
            PLASTIC,
        );
        self.cable(
            &p,
            "Serial cable",
            0.0020,
            &[
                vec3(-0.336, -0.205, 0.7770),
                vec3(-0.380, -0.215, 0.7800),
                vec3(-0.440, -0.290, 0.7600),
                vec3(-0.460, -0.390, 0.500),
                vec3(-0.470, -0.460, 0.100),
                vec3(-0.60, -0.62, 0.004),
                vec3(-1.20, -1.00, 0.004),
            ],
            PLASTIC,
        );
        self.cable(
            &p,
            "Stop button cable",
            0.0026,
            &[
                vec3(0.640, 0.048, 0.470),
                vec3(0.612, 0.030, 0.430),
                vec3(0.606, -0.030, 0.480),
                vec3(0.606, -0.036, 0.640),
                vec3(0.560, -0.050, 0.740),
                vec3(0.450, -0.100, 0.765),
                vec3(0.300, -0.255, 0.7650),
                vec3(0.060, -0.262, 0.7700),
                vec3(-0.010, -0.250, 0.7950),
                vec3(-0.030, -0.243, 0.7930),
            ],
            YELLOW,
        );
        for s in [-1.0f32, 1.0] {
            self.cable(
                &p,
                "End switch cable",
                0.0014,
                &[
                    vec3(s * 0.530, 0.026, 0.744),
                    vec3(s * 0.520, 0.000, 0.752),
                    vec3(s * 0.480, -0.060, 0.760),
                    vec3(s * 0.300, -0.258, 0.763),
                    vec3(s * 0.05 - 0.06, -0.262, 0.778),
                    vec3(-0.060 + s * 0.012, -0.243, 0.7930),
                ],
                GREY,
            );
        }
        // Chain links
        let link = self.mesh("chain link", || {
            let o: Vec<Vec2> = (0..=8)
                .map(|i| PI * (i as f32 / 8.0 - 0.5))
                .map(|a| vec2(0.0045 + 0.0050 * a.cos(), 0.0050 * a.sin()))
                .chain((0..=8).map(|i| PI * (i as f32 / 8.0 + 0.5)).map(|a| vec2(-0.0045 + 0.0050 * a.cos(), 0.0050 * a.sin())))
                .collect();
            let side = |y: f32| extrude(&o, 0.0016).moved(move |v| vec3(v.x, v.z + y, v.y));
            side(-0.0090)
                .and(side(0.0074))
                .and(block(0.0050, 0.0150, 0.0012, 0.0002).moved(|v| v + vec3(0.0, 0.0, 0.0040)))
                .and(block(0.0050, 0.0150, 0.0012, 0.0002).moved(|v| v - vec3(0.0, 0.0, 0.0040)))
        });
        let pin = self.mesh("chain pin", || rod(0.0016, 0.0190, 0.0003, 14).moved(|v| vec3(v.x, v.z - 0.0095, v.y)));
        for k in 0..LINKS {
            let q = Put { motion: Motion::Chain(k), out: vec3(0.0, -0.02, 0.06), ..p_copy(&p) };
            self.put(&q, "Chain link", link, Mat4::IDENTITY, PLASTIC);
            self.put(&q, "Chain pin", pin, t(0.0072, 0.0, 0.0), GREY);
        }
    }

    fn safety(&mut self) {
        let base = t(0.640, 0.020, 0.500) * to(Vec3::Y);
        let mut p = Put { group: Group::Safety, out: vec3(0.10, 0.14, 0.0), motion: Motion::Fixed, cut: 0, base };
        let case = self.mesh("stop case", || bevelled(&rounded(0.070, 0.070, 0.008), 0.050, 0.003));
        self.put(&p, "Stop button, case", case, Mat4::IDENTITY, YELLOW);
        p.out = vec3(0.10, 0.20, 0.0);
        let ring = self.mesh("stop ring", || pipe(0.012, 0.030, 0.0012, 48));
        self.put(&p, "Stop button, label", ring, t(0.0, 0.0, 0.0500), stuff([0.9, 0.62, 0.03], 0.4, 0.0, 0));
        self.rod(&p, "Stop button, stem", 0.0110, 0.016, vec3(0.0, 0.0, 0.050), Vec3::Z, PLASTIC);
        let head = self.mesh("stop head", || {
            lathe(&[(0.0, 0.0), (0.0190, 0.0), (0.0205, 0.0015), (0.0205, 0.0070), (0.0190, 0.0110), (0.0130, 0.0140), (0.0, 0.0152)], 56, false)
        });
        p.out = vec3(0.10, 0.24, 0.0);
        self.put(&p, "Stop button", head, t(0.0, 0.0, 0.0640), RED);
        for (x, y) in [(-0.028, -0.028), (0.028, -0.028), (-0.028, 0.028), (0.028, 0.028)] {
            self.screw(&p, 0.004, 0.010, vec3(x, y, 0.0490), Vec3::Z);
        }
        for s in [-1.0f32, 1.0] {
            let p = Put { group: Group::Safety, out: vec3(s * 0.05, 0.05, 0.10), motion: Motion::Fixed, cut: 0, base: t(s * 0.532, 0.030, 0.7500) };
            self.boxy(&p, "End switch", [0.0200, 0.0100, 0.0110], Vec3::ZERO, PLASTIC);
            self.boxy(&p, "End switch, lever", [0.0008, 0.0050, 0.0170], vec3(-s * 0.0120, 0.0060, 0.0030), STEEL);
            self.rod(&p, "End switch, roller", 0.0030, 0.0040, vec3(-s * 0.0140, 0.0040, 0.0120), Vec3::Y, WHITE);
            for x in [-0.005, 0.005] {
                self.screw(&p, 0.002, 0.012, vec3(x, 0.0050, 0.0), Vec3::Y);
            }
        }
    }

    pub fn count(&self, g: Option<Group>) -> usize {
        self.parts.iter().filter(|p| g.is_none_or(|g| p.group == g)).count()
    }

    fn place(&self, p: &Part, pose: &Pose) -> Mat4 {
        let out = Mat4::from_translation(p.out * pose.apart);
        let turn = |c: Vec3, a: f32| Mat4::from_translation(c) * Mat4::from_rotation_y(a) * Mat4::from_translation(-c);
        out * match p.motion {
            Motion::Fixed | Motion::Led(_) => p.at,
            Motion::Carriage => t(pose.x, 0.0, 0.0) * p.at,
            Motion::Head => {
                let c = vec3(0.0, 0.100, 0.874);
                let d = pose.ball - (c + vec3(pose.x, 0.0, 0.0));
                let yaw = (-d.x).atan2(d.y.max(0.15)).clamp(-0.9, 0.9);
                let nod = (d.z / d.truncate().length().max(0.25)).atan().clamp(-0.55, 0.3);
                t(pose.x, 0.0, 0.0) * Mat4::from_translation(c) * Mat4::from_rotation_z(yaw) * Mat4::from_rotation_x(nod) * Mat4::from_translation(-c) * p.at
            }
            // The lower side of the belt goes with the carriage, so the wheels turn the other way.
            Motion::Turn(c, k) => turn(c, -pose.belt * k) * p.at,
            Motion::Belt(s) => {
                let (at, a) = on_belt(s - pose.belt);
                Mat4::from_translation(at) * Mat4::from_rotation_y(a) * p.at
            }
            Motion::Chain(k) => {
                let (at, a) = on_chain(k, pose.x + 0.046);
                Mat4::from_translation(at) * Mat4::from_rotation_y(a) * p.at
            }
            Motion::Fan(c) => Mat4::from_translation(c) * Mat4::from_rotation_x(pose.fan) * Mat4::from_translation(-c) * p.at,
        }
    }

    /// All parts at this moment, sorted by shape.
    pub fn pose(&self, pose: &Pose, out: &mut Vec<Vec<Inst>>) {
        out.resize_with(self.meshes.len(), Vec::new);
        out.iter_mut().for_each(Vec::clear);
        for p in &self.parts {
            let m = self.place(p, pose);
            let mut s = p.stuff;
            if let Motion::Led(i) = p.motion {
                let x = (i as f32 + 0.5) / LEDS as f32 * 1.08 - 0.54;
                let on = pose.aim.map_or(0.0, |(at, sigma)| {
                    let w = sigma.max(0.010);
                    (-0.5 * ((x - at) / w).powi(2)).exp() * (0.03 / w).sqrt().min(1.0)
                });
                s = Stuff { color: [0.62, 0.30, 1.0], light: 12.0 * on, rough: 0.4, metal: 0.0, pattern: 0 };
                if on < 0.02 {
                    s.color = [0.55, 0.55, 0.55];
                    s.light = 0.0;
                }
            }
            if pose.only.is_some_and(|g| g != p.group) {
                // Everything else steps back
                let grey = 0.035 + 0.05 * (s.color[0] + s.color[1] + s.color[2]) / 3.0;
                s = Stuff { color: [grey; 3], rough: 0.7, metal: 0.0, pattern: 0, light: 0.0 };
            }
            out[p.mesh].push(inst(m, s.color, s.light, s.rough, s.metal, p.cut, s.pattern));
        }
    }

    /// The part under a ray, by the box around it.
    pub fn pick(&self, pose: &Pose, from: Vec3, dir: Vec3) -> Option<usize> {
        let boxes: Vec<(Vec3, Vec3)> = self
            .meshes
            .iter()
            .map(|m| m.verts.iter().fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(a, b), v| (a.min(Vec3::from_slice(v)), b.max(Vec3::from_slice(v)))))
            .collect();
        let mut best = (f32::MAX, None);
        for (i, p) in self.parts.iter().enumerate() {
            let inv = self.place(p, pose).inverse();
            let (o, d) = (inv.transform_point3(from), inv.transform_vector3(dir));
            let (lo, hi) = boxes[p.mesh];
            let (a, b) = ((lo - 5e-4 - o) / d, (hi + 5e-4 - o) / d);
            let (near, far) = (a.min(b).max_element(), a.max(b).min_element());
            if near > 0.0 && near < far && near < best.0 {
                best = (near, Some(i));
            }
        }
        best.1
    }
}

fn p_copy(p: &Put) -> Put {
    Put { group: p.group, out: p.out, motion: p.motion, cut: p.cut, base: p.base }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_belt_is_a_closed_loop_and_moves_with_the_carriage() {
        let (a, _) = on_belt(0.0);
        let (b, _) = on_belt(LOOP - 1e-5);
        assert!(a.distance(b) < 1e-4);
        // A tooth on the lower side has to move as far as the carriage.
        let s = SPAN + PI * WHEEL_R + 0.5;
        let moved = on_belt(s - 0.1).0.x - on_belt(s).0.x;
        assert!((moved - 0.1).abs() < 1e-5, "{moved}");
    }

    #[test]
    fn the_chain_reaches_the_carriage_everywhere() {
        for x in [-0.33, 0.0, 0.42] {
            let end = on_chain(LINKS - 1, x).0;
            assert!((end.x - x).abs() < LINK, "{end} for {x}");
            for k in 1..LINKS {
                let d = on_chain(k, x).0.distance(on_chain(k - 1, x).0);
                assert!(d < LINK * 1.02 && d > LINK * 0.8, "link {k}: {d}");
            }
        }
    }

    #[test]
    fn there_are_many_parts_and_all_lie_near_the_machine() {
        let m = Machine::new();
        assert!(m.parts.len() > 3000, "{}", m.parts.len());
        for p in &m.parts {
            assert!(p.at.to_cols_array().iter().all(|v| v.is_finite()) && p.mesh < m.meshes.len());
        }
        for (g, name, _) in GROUPS {
            assert!(m.count(Some(g)) > 0, "{name}");
        }
    }
}
