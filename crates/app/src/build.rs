//! Everything that somebody needs who wants to build the machine.

use crate::kit::*;
use eframe::egui::{
    Align2, Color32, CornerRadius, Pos2, Rect, ScrollArea, Sense, Shape, Stroke, StrokeKind, Ui, UiBuilder, epaint::CubicBezierShape, pos2, vec2,
};
use keeperwright_engine::calib::{Fit, MARKS, solve};
use keeperwright_engine::design::Design;
use keeperwright_engine::rng::Rng;
use keeperwright_engine::vision::Camera;
use keeperwright_engine::{GOAL_W, SHOT_Y, V3, len, sub};
use std::path::PathBuf;

const PARTS: &str = include_str!("../../../docs/parts.csv");
const CALIBRATION: &str = include_str!("../../../docs/calibration.md");
const SAFETY: &str = include_str!("../../../docs/safety.md");
const FIRMWARE: &str = include_str!("../../../firmware/src/main.rs");

pub const TABS: [&str; 5] = ["Parts and prices", "Wiring", "Firmware", "Camera calibration", "Safety"];

#[derive(Clone, Debug)]
pub struct Item {
    pub group: String,
    pub name: String,
    pub note: String,
    pub pieces: u32,
    pub euro: f64,
}

/// A line with commas, some of them inside quotes.
fn cells(line: &str) -> Vec<String> {
    let mut out = vec![String::new()];
    let mut quoted = false;
    for c in line.chars() {
        match c {
            '"' => quoted = !quoted,
            ',' if !quoted => out.push(String::new()),
            c => out.last_mut().expect("one is always there").push(c),
        }
    }
    out
}

/// The list for one design: motor, camera and supply are replaced by the chosen ones.
pub fn parts(d: &Design) -> Vec<Item> {
    PARTS
        .lines()
        .skip(1)
        .filter_map(|l| {
            let c = cells(l);
            let mut i = Item {
                group: c.first()?.clone(),
                name: c.get(1)?.clone(),
                note: c.get(2)?.clone(),
                pieces: c.get(3)?.parse().ok()?,
                euro: c.get(4)?.parse().ok()?,
            };
            if i.name.starts_with("Outrunner") {
                (i.name, i.note, i.euro) = (d.motor().name.into(), d.motor().note.into(), d.motor().euro);
            } else if i.name.starts_with("Motor driver") {
                match d.motor {
                    0 => (i.name, i.note, i.euro) = ("Closed-loop stepper driver".into(), "36 V, 2 A".into(), 25.0),
                    1 => (i.name, i.note, i.euro) = ("Closed-loop stepper driver".into(), "48 V, 4 A".into(), 45.0),
                    2 => return None,
                    _ => {}
                }
            } else if i.name.starts_with("Global shutter") {
                (i.name, i.note, i.euro, i.pieces) = (d.camera().name.into(), d.camera().note.into(), d.camera().euro, d.cameras as u32);
            } else if i.name.starts_with("Supply") {
                (i.name, i.euro) = (
                    format!("Supply {:.0} V 350 W", d.volts),
                    [35.0, 45.0, 55.0][if d.volts < 30.0 {
                        0
                    } else if d.volts < 40.0 {
                        1
                    } else {
                        2
                    }],
                );
            } else if i.name.starts_with("Pulley") {
                i.name = format!("Pulley HTD 5M {} teeth", d.teeth);
            } else if i.name.starts_with("Foam plate") {
                i.note = i.note.replace("240", &format!("{:.0}", 1e3 * d.blocker));
            }
            Some(i)
        })
        .collect()
}

pub fn total(p: &[Item]) -> f64 {
    p.iter().map(|i| i.euro * f64::from(i.pieces)).sum()
}

/// The firmware with the numbers of this design. Speed and current stay low for the first start.
pub fn firmware(d: &Design) -> String {
    let p = d.plant();
    let l = d.limits();
    let line = |s: &str| -> String {
        if s.starts_with("const METRES_PER_TURN") {
            format!("const METRES_PER_TURN: f32 = {:.3};", 0.005 * f64::from(d.teeth))
        } else if s.starts_with("const TORQUE_PER_AMP") {
            format!("const TORQUE_PER_AMP: f32 = {:.4};", d.motor().kt)
        } else if s.starts_with("/// Start slowly.") {
            format!("/// Start slowly. The full values are {:.1} m/s, {:.0} m/s² and {:.0} A.", l.speed, l.accel, l.current)
        } else if s.starts_with("const LIMITS") {
            format!("const LIMITS: Limits = Limits {{ travel: {:.3}, speed: 0.5, accel: 5.0, current: {:.1}, follow_error: 0.05 }};", l.travel, 0.2 * l.current)
        } else if s.starts_with("const PLANT") {
            format!("const PLANT: Plant = Plant {{ mass: {:.3}, force_per_amp: {:.3}, friction: {:.1} }};", p.mass, p.force_per_amp, p.friction)
        } else if s.starts_with("const GAINS") {
            format!("const GAINS: Gains = Gains {{ position: {:.1}, speed: {:.1} }};", d.gains[0], d.gains[1])
        } else {
            s.to_owned()
        }
    };
    FIRMWARE.lines().map(line).collect::<Vec<_>>().join("\n") + "\n"
}

pub struct Build {
    pub tab: usize,
    truth: Camera,
    seed: u64,
    clicks: Vec<[f64; 2]>,
    fit: Option<Fit>,
    saved: Option<Result<PathBuf, String>>,
}

impl Build {
    pub fn new() -> Self {
        let mut b =
            Self { tab: 0, truth: Camera { at: [0.0; 3], turn: [[0.0; 3]; 3], f: 1.0, size: [1.0; 2] }, seed: 0, clicks: Vec::new(), fit: None, saved: None };
        b.mount();
        b
    }

    /// A camera that somebody mounted by eye: a few centimetres and degrees off.
    fn mount(&mut self) {
        self.seed += 1;
        let mut r = Rng::new(self.seed);
        let ideal = Camera::mounted(&keeperwright_engine::design::CAMERAS[2], 0, 1);
        let (a, b) = (0.05 * r.normal(), 0.04 * r.normal());
        let t = ideal.turn;
        // Turned a little around the upright axis and tilted
        let spin = |v: V3| [v[0] * a.cos() - v[1] * a.sin(), v[0] * a.sin() + v[1] * a.cos(), v[2]];
        let (d, f) = (t[1], t[2]);
        let down = [0, 1, 2].map(|i| d[i] * b.cos() - f[i] * b.sin());
        let ahead = [0, 1, 2].map(|i| d[i] * b.sin() + f[i] * b.cos());
        let at = [0, 1, 2].map(|i| ideal.at[i] + 0.03 * r.normal());
        self.truth = Camera { at, turn: [spin(t[0]), spin(down), spin(ahead)], f: ideal.f * (1.0 + 0.03 * r.normal()), size: ideal.size };
        self.clicks.clear();
        self.fit = None;
    }

    fn solve(&mut self) {
        let marks: Vec<_> = MARKS.iter().zip(&self.clicks).map(|((_, p), c)| (*p, *c)).collect();
        self.fit = solve(&Camera::mounted(&keeperwright_engine::design::CAMERAS[2], 0, 1), &marks);
    }

    pub fn show(&mut self, ui: &mut Ui, r: Rect, d: &Design) {
        let bar = Rect::from_min_size(r.min, vec2(r.width(), 32.0));
        for (k, name) in TABS.iter().enumerate() {
            let b = Rect::from_min_size(pos2(bar.left() + 166.0 * k as f32, bar.top()), vec2(160.0, 30.0));
            if choice(ui, b, name, self.tab == k, MOTOR, "") {
                self.tab = k;
            }
        }
        let b = Rect::from_min_max(pos2(bar.right() - 210.0, bar.top()), pos2(bar.right(), bar.top() + 30.0));
        if button(ui, b, "Save it all as files", true, "Parts list, firmware with your numbers, calibration and safety notes, in your Documents folder") {
            self.saved = Some(save(d));
        }
        if let Some(s) = &self.saved {
            let (t, c) = match s {
                Ok(p) => (format!("Saved in {}", p.display()), MOVE),
                Err(e) => (format!("Not saved: {e}"), BAD),
            };
            text(ui, pos2(b.left() - 12.0, b.center().y), Align2::RIGHT_CENTER, t, sans(12.5), c);
        }
        let r = Rect::from_min_max(pos2(r.left(), bar.bottom() + 6.0), r.max);
        match self.tab {
            0 => self.list(ui, r, d),
            1 => wiring(ui, panel(ui, r, "Wiring. Thick lines carry the motor power, thin ones signals")),
            2 => code(
                ui,
                panel(ui, r, "Firmware for a Raspberry Pi Pico 2, in Rust, with the numbers of your design. Never tried on a real machine"),
                &firmware(d),
            ),
            3 => self.calibrate(ui, r),
            _ => steps(ui, panel(ui, r, "Read this before you build it"), SAFETY, 17.0),
        }
    }

    fn list(&self, ui: &mut Ui, r: Rect, d: &Design) {
        let all = parts(d);
        let i = panel(ui, r, "Parts for this design. Prices are estimates from memory, not offers: check them before you order");
        let cols = [0.0, 0.10, 0.38, 0.80, 0.90].map(|k| i.left() + k * i.width());
        for (x, s) in cols.iter().zip(["Group", "Part", "What matters", "Pieces", "About €"]) {
            left(ui, *x, i.top() + 8.0, s, 12.5, FAINT);
        }
        let h = ((i.height() - 60.0) / all.len() as f32).clamp(17.0, 27.0);
        let mut last = String::new();
        for (k, p) in all.iter().enumerate() {
            let y = i.top() + 28.0 + h * k as f32;
            if k % 2 == 0 {
                ui.painter().rect_filled(Rect::from_min_size(pos2(i.left() - 4.0, y - 0.5 * h), vec2(i.width() + 8.0, h)), CornerRadius::ZERO, rgb(0x15191b));
            }
            if p.group != last {
                left(ui, cols[0], y, &p.group, 13.0, MOTOR);
                last.clone_from(&p.group);
            }
            left(ui, cols[1], y, &p.name, 13.5, TEXT);
            left(ui, cols[2], y, &p.note, 13.0, DIM);
            number(ui, cols[3] + 36.0, y, p.pieces, 13.0, DIM);
            number(ui, cols[4] + 50.0, y, format!("{:.0}", p.euro * f64::from(p.pieces)), 13.0, TEXT);
        }
        let y = i.top() + 34.0 + h * all.len() as f32;
        ui.painter().hline(i.x_range(), y - 0.4 * h, Stroke::new(1.0, LINE));
        left(ui, cols[1], y + 8.0, "All together, without tools and a PC", 14.0, TEXT);
        number(ui, cols[4] + 50.0, y + 8.0, format!("{:.0}", total(&all)), 16.0, MOVE);
    }

    fn calibrate(&mut self, ui: &mut Ui, r: Rect) {
        let l = Rect::from_min_size(r.min, vec2((0.72 * r.width()).min(1.55 * (r.height() - 70.0)), r.height()));
        let i = panel(ui, l, "Try it: this simulated camera was mounted by eye. Click the marks in the picture");
        let s = self.truth.size;
        let k = (i.width() / s[0] as f32).min((i.height() - 40.0) / s[1] as f32);
        let pic = Rect::from_min_size(i.min, vec2(s[0] as f32, s[1] as f32) * k);
        ui.painter().rect_filled(pic, CornerRadius::ZERO, rgb(0x23282a));
        let p = ui.painter().with_clip_rect(pic);
        let to = |c: &Camera, q: V3| c.project(q).map(|s| pic.min + vec2(s.u as f32, s.v as f32) * k);
        let line = |c: &Camera, a: V3, b: V3, w: f32, col: Color32| {
            let pts: Vec<Pos2> = (0..=16).map(|n| f64::from(n) / 16.0).filter_map(|t| to(c, [0, 1, 2].map(|i| a[i] + (b[i] - a[i]) * t))).collect();
            p.add(Shape::line(pts, Stroke::new(w, col)));
        };
        let t = self.truth;
        let white = rgb(0xc9cecb);
        line(&t, [-0.62, SHOT_Y, 0.0], [0.62, SHOT_Y, 0.0], 3.0, white);
        for x in [-0.72, 0.72] {
            line(&t, [x, 0.15, 0.0], [x, 0.70, 0.0], 2.0, white);
        }
        line(&t, [-0.72, 0.70, 0.0], [0.72, 0.70, 0.0], 2.0, white);
        for (_, m) in &MARKS {
            if m[2] > 0.0 {
                line(&t, [m[0], m[1], 0.0], *m, 2.0, rgb(0x8a6a40));
                if let Some(c) = to(&t, *m) {
                    p.circle_filled(c, (t.project(*m).map_or(4.0, |s| s.r) as f32) * k, BALL);
                }
            } else {
                line(&t, [m[0] - 0.035, m[1], 0.0], [m[0] + 0.035, m[1], 0.0], 2.0, white);
                line(&t, [m[0], m[1] - 0.035, 0.0], [m[0], m[1] + 0.035, 0.0], 2.0, white);
            }
        }
        // With the solution, the computer can draw the pitch over the picture
        if let Some(f) = &self.fit {
            for y in [0.5, 1.0, 1.5, 2.0] {
                line(&f.camera, [-0.5 * GOAL_W, y, 0.0], [0.5 * GOAL_W, y, 0.0], 1.0, MOVE);
            }
            for x in [-0.5, -0.25, 0.0, 0.25, 0.5] {
                line(&f.camera, [x, 0.3, 0.0], [x, 2.0, 0.0], 1.0, MOVE);
            }
        }
        for (n, c) in self.clicks.iter().enumerate() {
            let q = pic.min + vec2(c[0] as f32, c[1] as f32) * k;
            p.circle_stroke(q, 7.0, Stroke::new(1.5, CHIP));
            p.text(q + vec2(10.0, -8.0), Align2::LEFT_CENTER, n + 1, mono(12.0), CHIP);
        }
        let e = ui.interact(pic, ui.scope_id().with("calibration picture"), Sense::click());
        if let Some(q) = e.interact_pointer_pos().filter(|_| e.clicked() && self.clicks.len() < MARKS.len()) {
            self.clicks.push([f64::from((q.x - pic.left()) / k), f64::from((q.y - pic.top()) / k)]);
            if self.clicks.len() == MARKS.len() {
                self.solve();
            }
        }
        let y = pic.bottom() + 10.0;
        let next = MARKS.get(self.clicks.len()).map_or("All eight marks are set.".to_owned(), |m| format!("Mark {}: click the {}", self.clicks.len() + 1, m.0));
        left(ui, i.left(), y + 14.0, next, 15.0, CHIP);
        let b = Rect::from_min_size(pos2(i.right() - 360.0, y), vec2(174.0, 28.0));
        if button(ui, b, "Click them for me", false, "With an error of a third of a pixel, as a careful person") {
            let mut r = Rng::new(self.seed ^ 0xc11c);
            self.clicks = MARKS.iter().filter_map(|(_, m)| t.project(*m)).map(|s| [s.u + 0.33 * r.normal(), s.v + 0.33 * r.normal()]).collect();
            self.solve();
        }
        if button(ui, b.translate(vec2(184.0, 0.0)), "Another camera", false, "") {
            self.mount();
        }

        let c = Rect::from_min_max(pos2(l.right() + 6.0, r.top()), r.max);
        let top = Rect::from_min_size(c.min, vec2(c.width(), 176.0));
        let i = panel(ui, top, "What the program found");
        match &self.fit {
            None => {
                _ = wrapped(
                    ui,
                    i.min,
                    i.width(),
                    "Nothing yet. It needs all eight marks to find where the camera hangs, where it looks and how strong its lens is.",
                    13.5,
                    DIM,
                )
            }
            Some(f) => {
                let good = f.error < 1.0;
                left(ui, i.left(), i.top() + 12.0, format!("{:.2} pixels mean error", f.error), 20.0, if good { MOVE } else { BAD });
                let a = f.camera.at;
                left(
                    ui,
                    i.left(),
                    i.top() + 42.0,
                    format!("Place: {:+.1} cm, {:+.1} cm, height {:.1} cm", 100.0 * a[0], 100.0 * a[1], 100.0 * a[2]),
                    13.5,
                    TEXT,
                );
                left(ui, i.left(), i.top() + 62.0, format!("Off from the true place by {:.1} cm", 100.0 * len(sub(a, t.at))), 13.5, TEXT);
                left(ui, i.left(), i.top() + 82.0, format!("Focal length: {:.1} pixels, true {:.1}", f.camera.f, t.f), 13.5, TEXT);
                wrapped(
                    ui,
                    pos2(i.left(), i.top() + 98.0),
                    i.width(),
                    if good {
                        "The green grid is drawn with this result. It lies on the pitch."
                    } else {
                        "One of the clicks is far off. Take another camera and try again."
                    },
                    13.5,
                    DIM,
                );
            }
        }
        let low = Rect::from_min_max(pos2(c.left(), top.bottom() + 6.0), c.max);
        steps(ui, panel(ui, low, "On the real machine"), CALIBRATION, 13.5);
    }
}

fn save(d: &Design) -> Result<PathBuf, String> {
    let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME")).ok_or("no home folder")?;
    let dir = PathBuf::from(home).join("Documents").join("Keeperwright");
    write(d, &dir).map_err(|e| e.to_string())?;
    Ok(dir)
}

fn write(d: &Design, dir: &std::path::Path) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    let all = parts(d);
    let mut csv = String::from("group,part,what matters,pieces,euro each (estimate)\n");
    for p in &all {
        csv += &format!("{},\"{}\",\"{}\",{},{:.0}\n", p.group, p.name, p.note, p.pieces, p.euro);
    }
    std::fs::write(dir.join("parts.csv"), csv)?;
    std::fs::write(dir.join("firmware-main.rs"), firmware(d))?;
    std::fs::write(dir.join("calibration.txt"), CALIBRATION)?;
    std::fs::write(dir.join("safety.txt"), SAFETY)
}

/// Lines of text, one below the other. What stands before a colon is brighter.
fn steps(ui: &Ui, i: Rect, s: &str, size: f32) {
    let mut y = i.top() + 4.0;
    let w = i.width().min(1150.0);
    for l in s.lines().filter(|l| !l.trim().is_empty()) {
        let (head, rest) = match l.split_once(". ").filter(|(n, _)| n.parse::<u32>().is_ok()) {
            Some((n, r)) => (n, r),
            None => l.split_once(": ").filter(|(h, _)| h.len() < 24).unwrap_or(("", l)),
        };
        let x = if head.is_empty() {
            0.0
        } else if head.len() < 3 {
            24.0
        } else {
            10.0 * size
        };
        if !head.is_empty() {
            text(ui, pos2(i.left(), y), Align2::LEFT_TOP, head, sans(size), MOTOR);
        }
        y += wrapped(ui, pos2(i.left() + x, y), w - x, rest, size, TEXT) + 0.75 * size;
    }
}

fn code(ui: &mut Ui, i: Rect, s: &str) {
    ui.scope_builder(UiBuilder::new().max_rect(i), |ui| {
        ScrollArea::vertical().id_salt("firmware").auto_shrink([false, false]).show(ui, |ui| {
            let n = s.lines().count();
            let (r, _) = ui.allocate_exact_size(vec2(i.width() - 12.0, 16.5 * n as f32), Sense::hover());
            for (k, l) in s.lines().enumerate() {
                let y = r.top() + 16.5 * k as f32 + 8.0;
                if !ui.clip_rect().expand(20.0).contains(pos2(r.left() + 1.0, y)) {
                    continue;
                }
                number(ui, r.left() + 30.0, y, k + 1, 11.5, FAINT);
                let c = if l.trim_start().starts_with("//") {
                    FAINT
                } else if l.starts_with("const") {
                    CHIP
                } else {
                    TEXT
                };
                text(ui, pos2(r.left() + 44.0, y), Align2::LEFT_CENTER, l, mono(12.5), c);
            }
        });
    });
}

fn wiring(ui: &Ui, i: Rect) {
    // Drawn on a sheet of 1000 by 560
    let k = (i.width() / 1000.0).min(i.height() / 560.0);
    let o = pos2(i.center().x - 500.0 * k, i.top() + 0.5 * (i.height() - 560.0 * k));
    let at = |x: f32, y: f32| o + vec2(x, y) * k;
    let p = ui.painter();
    let wire = |a: [f32; 2], b: [f32; 2], c: Color32, w: f32, name: &str, t: f32| {
        let (a, b) = (at(a[0], a[1]), at(b[0], b[1]));
        let d = b - a;
        let side = d.x.abs() > d.y.abs();
        let h = if side { vec2(0.5 * d.x, 0.0) } else { vec2(0.0, 0.5 * d.y) };
        let s = CubicBezierShape::from_points_stroke([a, a + h, b - h, b], false, Color32::TRANSPARENT, Stroke::new(w * k, c));
        let q = s.sample(t);
        p.add(s);
        if !name.is_empty() {
            let g = p.layout_no_wrap(name.to_owned(), sans(12.0 * k.max(0.8)), c);
            let r = Rect::from_center_size(q, g.size() + vec2(8.0, 2.0));
            p.rect_filled(r, CornerRadius::ZERO, PANEL);
            p.galley(r.min + vec2(4.0, 1.0), g, c);
        }
    };
    let (power, signal) = (5.0, 2.0);
    wire([150.0, 90.0], [230.0, 90.0], BAD, power, "", 0.5);
    wire([350.0, 90.0], [430.0, 90.0], BAD, power, "", 0.5);
    wire([570.0, 90.0], [650.0, 90.0], BAD, power, "", 0.5);
    wire([810.0, 70.0], [880.0, 70.0], MOTOR, power, "", 0.5);
    wire([810.0, 90.0], [880.0, 90.0], MOTOR, power, "", 0.5);
    wire([810.0, 110.0], [880.0, 110.0], MOTOR, power, "", 0.5);
    wire([920.0, 135.0], [920.0, 220.0], MOVE, signal, "SPI, place of the rotor", 0.5);
    wire([880.0, 245.0], [790.0, 135.0], MOVE, signal, "", 0.5);
    wire([700.0, 135.0], [640.0, 225.0], GOLD, power, "brake", 0.5);
    wire([500.0, 235.0], [500.0, 135.0], BAD, signal, "first contact: holds the relay", 0.45);
    wire([440.0, 280.0], [330.0, 360.0], CHIP, signal, "second contact, GP10", 0.5);
    // Around the brake resistor
    let path = CubicBezierShape::from_points_stroke(
        [at(330.0, 385.0), at(620.0, 385.0), at(735.0, 370.0), at(735.0, 135.0)],
        false,
        Color32::TRANSPARENT,
        Stroke::new(signal * k, CHIP),
    );
    let q = path.sample(0.42);
    p.add(path);
    let g = p.layout_no_wrap("UART, GP4 and GP5".to_owned(), sans(12.0 * k.max(0.8)), CHIP);
    let r = Rect::from_center_size(q, g.size() + vec2(8.0, 2.0));
    p.rect_filled(r, CornerRadius::ZERO, PANEL);
    p.galley(r.min + vec2(4.0, 1.0), g, CHIP);
    wire([290.0, 135.0], [120.0, 235.0], BAD, signal, "", 0.5);
    wire([120.0, 285.0], [200.0, 360.0], BLUE, signal, "5 V", 0.5);
    wire([120.0, 460.0], [200.0, 400.0], MOVE, signal, "GP11", 0.5);
    wire([265.0, 490.0], [265.0, 425.0], MOVE, signal, "GP12", 0.5);
    wire([330.0, 405.0], [560.0, 430.0], PREDICT, signal, "UART, GP0 and GP1", 0.5);
    wire([690.0, 430.0], [760.0, 430.0], PREDICT, signal, "", 0.5);
    wire([840.0, 400.0], [880.0, 350.0], CAMERA, signal, "", 0.5);
    let put = |x: f32, y: f32, w: f32, h: f32, name: &str, note: &str, c: Color32| {
        let r = Rect::from_min_size(at(x, y), vec2(w, h) * k);
        p.rect_filled(r, CornerRadius::same(3), RAISED);
        p.rect_stroke(r, CornerRadius::same(3), Stroke::new(1.5, c), StrokeKind::Inside);
        p.text(r.center() - vec2(0.0, 8.0 * k), Align2::CENTER_CENTER, name, sans(14.0 * k), TEXT);
        p.text(r.center() + vec2(0.0, 10.0 * k), Align2::CENTER_CENTER, note, sans(11.0 * k), DIM);
    };
    put(20.0, 60.0, 130.0, 62.0, "Supply", "36 V, isolated", BAD);
    put(230.0, 60.0, 120.0, 72.0, "Fuse", "DC, 30 A slow", BAD);
    put(430.0, 55.0, 140.0, 80.0, "Safety relay", "off without the button", BAD);
    put(650.0, 50.0, 160.0, 85.0, "Motor driver", "current control, 40 A", MOTOR);
    put(880.0, 50.0, 110.0, 85.0, "Motor", "three phases", MOTOR);
    put(870.0, 220.0, 120.0, 52.0, "Encoder", "on the shaft", MOVE);
    put(570.0, 225.0, 130.0, 52.0, "Brake resistor", "2 ohm, 50 W", GOLD);
    put(430.0, 235.0, 125.0, 58.0, "Stop button", "two contacts, open", BAD);
    put(50.0, 235.0, 140.0, 50.0, "Converter", "36 V to 5 V", BLUE);
    put(200.0, 345.0, 130.0, 80.0, "Pico 2", "planner, controller", CHIP);
    put(40.0, 460.0, 140.0, 52.0, "End switch left", "opens when hit", MOVE);
    put(200.0, 490.0, 140.0, 52.0, "End switch right", "opens when hit", MOVE);
    put(560.0, 400.0, 130.0, 60.0, "USB to UART", "3.3 V", PREDICT);
    put(760.0, 400.0, 120.0, 62.0, "PC", "sees and predicts", PREDICT);
    put(860.0, 300.0, 120.0, 50.0, "Camera", "USB 3", CAMERA);
    p.text(
        at(400.0, 500.0),
        Align2::LEFT_CENTER,
        "The stop button works in two ways: it opens the relay, which takes the power from the driver,",
        sans(12.5 * k),
        DIM,
    );
    p.text(
        at(400.0, 520.0),
        Align2::LEFT_CENTER,
        "and it tells the chip. The first way needs no software. All grounds meet at the supply.",
        sans(12.5 * k),
        DIM,
    );
}

const GOLD: Color32 = rgb(0xd9a441);
const BLUE: Color32 = rgb(0x5fb4d9);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_list_can_be_read_and_follows_the_design() {
        let d = Design::default();
        let all = parts(&d);
        assert_eq!(all.len(), PARTS.lines().count() - 1, "every line has all its numbers");
        for motor in 0..5 {
            for volts in [24.0, 36.0, 48.0] {
                let d = Design { motor, volts, cameras: 1 + motor % 2, ..d.clone() };
                assert!((total(&parts(&d)) - d.euro()).abs() < 0.01, "{} {}", total(&parts(&d)), d.euro());
            }
        }
        let other = parts(&Design { motor: 2, camera: 3, cameras: 2, ..d });
        assert!(other.iter().any(|p| p.name.contains("servo")) && other.iter().any(|p| p.pieces == 2 && p.name.contains("500 fps")));
    }

    #[test]
    fn the_firmware_gets_the_numbers_of_the_design() {
        let d = Design { teeth: 24, motor: 4, ..Design::default() };
        let f = firmware(&d);
        assert!(f.contains("METRES_PER_TURN: f32 = 0.120;") && f.contains("TORQUE_PER_AMP: f32 = 0.0551;") && f.contains("speed: 0.5,"));
        assert_eq!(f.lines().count(), FIRMWARE.lines().count());
    }

    #[test]
    fn calibration_finds_the_camera() {
        for _ in 0..5 {
            let mut b = Build::new();
            b.mount();
            b.clicks = MARKS.iter().map(|(_, m)| b.truth.project(*m).map(|s| [s.u, s.v]).unwrap()).collect();
            b.solve();
            let f = b.fit.unwrap();
            assert!(f.error < 0.01 && len(sub(f.camera.at, b.truth.at)) < 1e-3, "{f:?}");
        }
    }
}
