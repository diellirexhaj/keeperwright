//! The window: five pages around one machine.

use crate::chart::{Chart, legend};
use crate::gpu::{Eye, Gpu, Register};
use crate::kit::*;
use crate::machine::{GROUPS, Group, Pose};
use crate::play::Take;
use crate::stage::{Show, Stage, v};
use crate::work::{Ask, News, Work};
use eframe::egui::{self, Align2, Color32, CornerRadius, Key, PointerButton, Pos2, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use eframe::glow;
use glam::{Vec3, vec3};
use keeperwright_engine::bench::{BINS, COLS, FAST, ROWS, Report, SLOW, Tally, Trial};
use keeperwright_engine::design::{CAMERAS, Design, MOTORS, SUPPLIES};
use keeperwright_engine::rng::Rng;
use keeperwright_engine::shot::{Kick, Outcome, Rig};
use keeperwright_engine::{GOAL_H, GOAL_W, PLANE_Y, SHOT_Y};
use std::sync::Arc;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page {
    Play,
    Machine,
    Test,
    Design,
    Build,
}

pub const PAGES: [(Page, &str, &str); 5] = [
    (Page::Play, "Play", "Shoot at the robot and see the race in milliseconds"),
    (Page::Machine, "Machine", "Look at every part, cut it open, pull it apart"),
    (Page::Test, "Test & train", "Thousands of shots that the robot has never seen"),
    (Page::Design, "Design", "Another motor, another camera: what does it change?"),
    (Page::Build, "Build", "Parts, wiring, firmware, calibration, safety"),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    Auto,
    Shooter,
    Side,
    Goal,
    Robot,
}

const VIEWS: [(View, &str, &str); 5] = [
    (View::Auto, "Auto", "Behind the ball while you aim, from the side while it flies"),
    (View::Shooter, "Shooter", "From behind the ball"),
    (View::Side, "Side", "Goal, robot and path"),
    (View::Goal, "Net", "From behind the goal"),
    (View::Robot, "Robot", "What the camera on the mast sees"),
];

fn eye(at: [f32; 3], to: [f32; 3], open: f32) -> Eye {
    Eye { at: Vec3::from(at), to: Vec3::from(to), open: open.to_radians() }
}

fn preset(w: View) -> Eye {
    match w {
        View::Shooter => eye([0.10, 3.55, 0.92], [0.0, 0.0, 0.42], 30.0),
        View::Side | View::Auto => eye([-1.42, 2.15, 1.02], [0.02, 0.35, 0.40], 41.0),
        View::Goal => eye([0.62, -1.55, 1.18], [0.0, 0.9, 0.22], 42.0),
        View::Robot => eye([0.0, 0.265, 1.235], [0.0, 0.878, 0.445], 62.0),
    }
}

/// Where to stand to see a group well, while the machine is whole.
fn close_up(g: Option<Group>) -> Eye {
    match g {
        None => eye([-1.75, 2.25, 1.55], [0.0, 0.05, 0.60], 34.0),
        Some(Group::Motor) => eye([-0.36, -0.30, 1.06], [-0.62, 0.005, 0.80], 20.0),
        Some(Group::Belt) => eye([-0.95, 0.62, 1.05], [-0.45, 0.07, 0.79], 26.0),
        Some(Group::Rail) => eye([-0.24, 0.34, 0.92], [0.0, 0.03, 0.70], 22.0),
        Some(Group::Keeper) => eye([-0.62, 1.15, 0.80], [0.0, 0.08, 0.46], 40.0),
        Some(Group::Camera) => eye([0.42, 0.80, 1.42], [0.0, 0.20, 1.26], 26.0),
        Some(Group::Electronics) => eye([-0.30, -0.78, 1.28], [0.0, -0.15, 0.76], 36.0),
        Some(Group::Safety) => eye([1.10, 0.75, 0.80], [0.62, 0.05, 0.62], 34.0),
        Some(Group::Cables) => eye([-0.72, -0.95, 1.22], [-0.05, -0.12, 0.72], 40.0),
        Some(Group::Frame) => eye([1.55, 1.55, 1.25], [0.0, -0.10, 0.50], 42.0),
        Some(Group::Goal) => eye([0.85, -1.35, 0.95], [0.0, 0.0, 0.30], 42.0),
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Phase {
    Aim,
    /// Speed builds up since this many seconds
    Load(f64),
    Fly,
    Rest,
}

pub struct Game {
    phase: Phase,
    pub take: Option<Take>,
    pub t: f64,
    /// How much slower than reality
    pub slow: f64,
    aim: Option<(f64, f64)>,
    from: f64,
    spin: f64,
    seed: u64,
    /// The five shots of a match: true is a goal
    marks: Vec<bool>,
    level: usize,
    pub played: u32,
    /// The finished shot runs again and again until somebody plays
    demo: bool,
    hold: f64,
    /// This shot is in the score already
    counted: bool,
}

const LEVELS: [(&str, &str); 3] = [
    ("School kit", "Webcam and the motor of a 3D printer"),
    ("Standard", "200 pictures a second and a skateboard motor"),
    ("No mercy", "500 pictures a second, two cameras, the large motor"),
];

fn level(i: usize) -> Design {
    let d = Design::default();
    match i {
        0 => Design { motor: 0, camera: 0, ..d },
        1 => d,
        _ => Design { motor: 4, camera: 3, cameras: 2, volts: 48.0, ..d },
    }
}

#[derive(Default)]
pub struct Lab {
    pub report: Option<Report>,
    trials: Vec<Trial>,
    trained: Option<(Box<[Report; 2]>, Design)>,
    range: [f64; 2],
    training: bool,
}

pub struct Plan {
    /// What is being changed, before it goes into the machine
    design: Design,
    report: Option<Report>,
    base: Option<Report>,
    asked: Option<Design>,
    waiting: Option<f64>,
}

pub struct Desk {
    pub gpu: Result<Gpu, String>,
    pub stage: Stage,
    pub page: Page,
    pub rig: Rig,
    pub game: Game,
    lab: Lab,
    plan: Plan,
    pub build: crate::build::Build,
    pub work: Work,
    now: Eye,
    pub view: View,
    /// Turned by hand: around, up, nearer
    hand: [f32; 3],
    pub apart: f64,
    pub cut: f64,
    pub night: f64,
    pub group: Option<Group>,
    only: bool,
    run: bool,
    drive: f32,
    clock: f64,
    dt: f64,
    fan: f32,
    /// For films: no controls, only the picture
    pub bare: bool,
    pub orbit: f32,
    /// Large words for films: a title and a line below
    say: [String; 2],
    free: Option<Eye>,
    fault: Option<String>,
}

impl Desk {
    pub fn new(ctx: &egui::Context, gl: Option<Arc<glow::Context>>) -> Self {
        let stage = Stage::new();
        let gpu = gl.ok_or("there is no OpenGL".to_owned()).and_then(|gl| Gpu::new(gl, &stage.machine.meshes));
        let rig = Rig::new(&Design::default());
        let mut d = Self {
            gpu,
            stage,
            page: Page::Play,
            game: Game {
                phase: Phase::Rest,
                take: None,
                t: 0.0,
                slow: 14.0,
                aim: None,
                from: 0.0,
                spin: 0.0,
                seed: 77,
                marks: Vec::new(),
                level: 1,
                played: 0,
                demo: true,
                hold: 0.0,
                counted: false,
            },
            lab: Lab { range: [SLOW, FAST], ..Lab::default() },
            plan: Plan { design: rig.design.clone(), report: None, base: None, asked: None, waiting: None },
            build: crate::build::Build::new(),
            work: Work::new(ctx),
            rig,
            now: preset(View::Side),
            view: View::Auto,
            hand: [0.0; 3],
            apart: 0.0,
            cut: 0.0,
            night: 0.45,
            group: None,
            only: false,
            run: true,
            drive: 0.0,
            clock: 0.0,
            dt: 0.0,
            fan: 0.0,
            bare: false,
            orbit: 0.0,
            say: Default::default(),
            free: None,
            fault: None,
        };
        // The example that is there from the start: a hard shot that is just saved
        if let Some(k) = Kick::at(0.38, 0.40, 17.0, [0.0, 22.0], [-0.25, SHOT_Y, 0.05], 5) {
            d.game.take = Some(Take::new(&d.rig, k));
            d.game.phase = Phase::Fly;
        }
        d
    }

    pub fn resting(&self) -> bool {
        !self.work.busy() && self.plan.waiting.is_none()
    }

    fn put_in(&mut self, d: &Design) {
        self.rig = Rig::new(d);
        self.plan.design = d.clone();
        self.plan.base = None;
        self.plan.asked = None;
        self.lab.report = None;
        self.lab.trained = None;
        self.lab.trials.clear();
    }

    /// Kicks the ball. The place is where it passes the front of the robot.
    pub fn shoot(&mut self, x: f64, z: f64, speed: f64, spin: f64) {
        self.game.seed += 1;
        let from = [self.game.from, SHOT_Y, 0.05];
        let kick =
            Kick::at(x, z, speed, [0.0, spin], from, self.game.seed).or_else(|| Kick::at(x, z.min(0.30), speed.max(6.0), [0.0, spin], from, self.game.seed));
        let Some(k) = kick else {
            self.fault = Some("The ball cannot get there that slowly. Hold the button longer.".into());
            self.game.phase = Phase::Aim;
            return;
        };
        self.fault = None;
        self.game.take = Some(Take::new(&self.rig, k));
        self.game.t = 0.0;
        self.game.counted = false;
        self.game.phase = Phase::Fly;
        self.stage.net = crate::net::Net::new();
    }

    /// While the ball flies there is no next one, or a save could be skipped.
    fn open(&self) -> bool {
        self.game.demo || self.game.counted || self.game.phase == Phase::Rest
    }

    fn next_ball(&mut self) {
        if !self.open() {
            return;
        }
        let mut r = Rng::new(self.game.seed ^ 0xf007);
        self.game.from = r.range(-0.35, 0.35);
        self.game.phase = Phase::Aim;
        self.game.t = 0.0;
        self.game.demo = false;
        if self.game.marks.len() >= 5 {
            self.game.marks.clear();
        }
    }

    /// Commands, for keys and for scripts.
    pub fn command(&mut self, line: &str) -> Result<(), String> {
        let w: Vec<&str> = line.split_whitespace().collect();
        let n = |i: usize| w.get(i).and_then(|v| v.parse::<f64>().ok()).ok_or(format!("{line}: number {i} is missing"));
        match w.first().copied().unwrap_or_default() {
            "page" => self.page = PAGES.iter().find(|p| p.1.to_lowercase().starts_with(w.get(1).unwrap_or(&""))).ok_or("no such page")?.0,
            "shoot" => {
                self.game.demo = false;
                self.shoot(n(1)?, n(2)?, n(3)?, n(4).unwrap_or(0.0));
            }
            "from" => self.game.from = n(1)?,
            "next" => self.next_ball(),
            "slow" => self.game.slow = n(1)?,
            "time" => {
                self.game.t = n(1)? / 1e3;
                self.game.phase = Phase::Rest;
                self.game.demo = false;
            }
            "fly" => self.game.phase = Phase::Fly,
            "view" => self.view = VIEWS.iter().find(|p| p.1.to_lowercase().starts_with(w.get(1).unwrap_or(&""))).ok_or("no such view")?.0,
            "level" => self.set_level(n(1)? as usize),
            "apart" => self.apart = n(1)?,
            "cut" => self.cut = n(1)?,
            "night" => self.night = n(1)?,
            "turn" => self.hand = [n(1)? as f32, n(2)? as f32, n(3)? as f32],
            "say" => {
                let (a, b) = line[3..].split_once('|').unwrap_or((&line[3..], ""));
                self.say = [a.trim().to_owned(), b.trim().to_owned()];
            }
            // A free camera: place, target, opening. It comes from where it is now.
            "eye" => {
                let v: Vec<f32> = (1..8).map(|i| n(i).map(|v| v as f32)).collect::<Result<_, _>>()?;
                self.free = Some(eye([v[0], v[1], v[2]], [v[3], v[4], v[5]], v[6]));
            }
            "free" => self.free = None,
            "orbit" => self.orbit = n(1)? as f32,
            "bare" => self.bare = n(1)? > 0.5,
            "still" => self.run = false,
            "only" => self.only = n(1)? > 0.5,
            "group" => self.group = GROUPS.iter().find(|g| g.1.to_lowercase().starts_with(w.get(1).unwrap_or(&"none"))).map(|g| g.0),
            "test" => self.work.test(&self.rig.design, n(1).unwrap_or(4000.0) as usize),
            "train" => self.train(n(1)? as usize),
            "motor" => self.change(|d, v| d.motor = v, n(1)? as usize),
            "camera" => self.change(|d, v| d.camera = v, n(1)? as usize),
            "tab" => self.build.tab = n(1)? as usize,
            "snap" => self.now = self.wanted(),
            _ => return Err(format!("unknown command: {line}")),
        }
        Ok(())
    }

    fn change(&mut self, f: impl Fn(&mut Design, usize), v: usize) {
        f(&mut self.plan.design, v);
        self.plan.waiting = Some(0.0);
    }

    fn set_level(&mut self, i: usize) {
        self.game.level = i.min(2);
        self.game.marks.clear();
        let d = level(self.game.level);
        self.put_in(&d);
    }

    fn train(&mut self, rounds: usize) {
        self.lab.trials.clear();
        self.lab.trained = None;
        self.lab.training = true;
        self.work.train(&self.rig.design, rounds);
    }

    /// Time goes on, and answers from the other threads arrive.
    pub fn tick(&mut self, ctx: &egui::Context) {
        let dt = f64::from(ctx.input(|i| i.stable_dt)).min(0.05);
        self.dt = dt;
        self.clock += dt;
        while let Ok(n) = self.work.news.try_recv() {
            match n {
                News::Report(Ask::Test, d, r) if d == self.rig.design => self.lab.report = Some(*r),
                News::Report(Ask::Design, d, r) if d == self.plan.design => self.plan.report = Some(*r),
                News::Report(Ask::Base, d, r) if d == self.rig.design => self.plan.base = Some(*r),
                News::Report(..) => {}
                News::Trial(t) => self.lab.trials.push(*t),
                News::Trained(r, d) => {
                    self.lab.training = false;
                    self.lab.trained = Some((r, d));
                }
            }
        }
        let g = &mut self.game;
        if self.page == Page::Play || self.bare {
            if let (Phase::Fly, Some(take)) = (g.phase, &g.take) {
                // Slow while the ball flies, faster afterwards
                let line = take.record.moments.ball;
                let slow = if g.t < line + 0.02 { g.slow } else { (0.35 * g.slow).max(1.0) };
                let (from, step) = (v(take.ball(g.t)), dt / slow);
                g.t += step;
                self.stage.net.run(step as f32, from, v(take.ball(g.t)), 0.05);
                if g.t >= line && !g.demo && !g.counted {
                    g.counted = true;
                    g.marks.push(take.record.outcome != Outcome::Saved);
                    g.played += 1;
                }
                if g.t >= take.end() {
                    g.t = take.end();
                    g.phase = Phase::Rest;
                    g.hold = 1.4;
                }
            } else if g.phase == Phase::Rest && g.demo {
                g.hold -= dt;
                if g.hold < 0.0 {
                    g.t = 0.0;
                    g.phase = Phase::Fly;
                    self.stage.net = crate::net::Net::new();
                }
            }
            if let Phase::Load(s) = &mut g.phase {
                *s += dt;
            }
        }
        if self.page == Page::Machine && self.run && self.apart < 0.02 {
            self.drive += dt as f32;
        }
        self.fan += dt as f32 * 9.0;
        if let Some(w) = &mut self.plan.waiting {
            *w -= dt;
            if *w <= 0.0 && !self.work.busy() {
                self.plan.waiting = None;
                self.work.compare(&self.plan.design, Ask::Design, 1500);
                self.plan.asked = Some(self.plan.design.clone());
            }
        }
        if self.page == Page::Design && self.plan.waiting.is_none() && self.plan.asked.as_ref() != Some(&self.plan.design) {
            self.plan.waiting = Some(0.12);
        }
        if self.page == Page::Design && self.plan.base.is_none() && !self.work.busy() {
            self.work.compare(&self.rig.design, Ask::Base, 1500);
        }
        if self.page == Page::Test && self.lab.report.is_none() && !self.work.busy() && self.lab.trained.is_none() {
            self.work.test(&self.rig.design, 4000);
        }
        let moving = matches!(self.page, Page::Play | Page::Machine) || self.work.busy() || self.plan.waiting.is_some();
        if moving {
            ctx.request_repaint();
        }
    }

    pub fn show(&mut self, ui: &mut Ui, host: &mut dyn Register) {
        let all = ui.max_rect();
        ui.painter().rect_filled(all, CornerRadius::ZERO, BACK);
        self.keys(ui);
        if self.bare {
            self.picture(ui, all, host);
            self.titles(ui, all);
            return;
        }
        let top = Rect::from_min_size(all.min, vec2(all.width(), 44.0));
        self.header(ui, top);
        let body = Rect::from_min_max(pos2(all.left() + 6.0, top.bottom() + 6.0), all.max - vec2(6.0, 6.0));
        match self.page {
            Page::Play => self.play(ui, body, host),
            Page::Machine => self.machine(ui, body, host),
            Page::Test => self.test(ui, body),
            Page::Design => self.design(ui, body),
            Page::Build => {
                let d = self.rig.design.clone();
                self.build.show(ui, body, &d);
            }
        }
    }

    /// What a film shows on top of the bare picture: words, and the race as one bar.
    fn titles(&self, ui: &Ui, r: Rect) {
        let k = r.width().min(1.35 * r.height()) / 1000.0;
        let x = r.left() + 44.0 * k;
        let at = pos2(x, r.top() + 66.0 * k);
        text(ui, at, Align2::LEFT_CENTER, &self.say[0], sans(40.0 * k), TEXT);
        text(ui, at + vec2(0.0, 42.0 * k), Align2::LEFT_CENTER, &self.say[1], sans(22.0 * k), rgb(0xb9c2c0));
        let Some(t) = self.game.take.as_ref().filter(|_| self.page == Page::Play && !matches!(self.game.phase, Phase::Aim | Phase::Load(_))) else { return };
        let m = t.record.moments;
        let now = self.game.t.min(m.ball);
        let y = r.bottom() - 60.0 * k;
        veil(ui, Rect::from_min_max(pos2(r.left(), r.bottom() - 210.0 * k), r.max));
        let n = text(ui, pos2(x, y - 62.0 * k), Align2::LEFT_CENTER, format!("{:.0}", 1e3 * now), mono(74.0 * k), TEXT);
        text(ui, pos2(n.right() + 12.0 * k, y - 48.0 * k), Align2::LEFT_CENTER, "ms after the kick", sans(22.0 * k), rgb(0xb9c2c0));
        let there = m.there.unwrap_or(m.ball).min(m.ball);
        let rows = [
            ("camera", m.arrived, CAMERA),
            ("prediction", m.sure, PREDICT),
            ("current", m.current.min(there), MOTOR),
            ("belt and blocker", there, MOVE),
            ("spare", m.ball, TEXT),
        ];
        let wide = r.width() - 88.0 * k;
        let line = |t: f64| x + wide * (t / m.ball) as f32;
        let p = ui.painter();
        p.rect_filled(Rect::from_min_max(pos2(x, y), pos2(x + wide, y + 12.0 * k)), CornerRadius::ZERO, fade(BACK, 0.7));
        let mut from = 0.0;
        for (name, to, c) in rows {
            if now > from && to > from {
                p.rect_filled(Rect::from_min_max(pos2(line(from), y), pos2(line(now.min(to)), y + 12.0 * k)), CornerRadius::ZERO, c);
                if line(to) - line(from) > 11.0 * k * name.len() as f32 {
                    text(ui, pos2(line(from), y + 28.0 * k), Align2::LEFT_CENTER, name, sans(18.0 * k), c);
                }
            }
            from = to.max(from);
        }
    }

    fn keys(&mut self, ui: &Ui) {
        if ui.memory(|m| m.focused().is_some()) {
            return;
        }
        for (i, k) in [Key::Num1, Key::Num2, Key::Num3, Key::Num4, Key::Num5].into_iter().enumerate() {
            if ui.input(|s| s.key_pressed(k)) {
                self.page = PAGES[i].0;
            }
        }
        if self.page == Page::Play && ui.input(|s| s.key_pressed(Key::Space)) {
            self.next_ball();
        }
    }

    fn header(&mut self, ui: &Ui, r: Rect) {
        let p = ui.painter();
        p.rect_filled(r, CornerRadius::ZERO, PANEL);
        p.hline(r.x_range(), r.bottom(), Stroke::new(1.0, LINE));
        // A small keeper in a goal
        let g = Rect::from_min_size(pos2(r.left() + 14.0, r.top() + 13.0), vec2(26.0, 17.0));
        p.line_segment([g.left_bottom(), g.left_top()], Stroke::new(2.0, TEXT));
        p.line_segment([g.left_top(), g.right_top()], Stroke::new(2.0, TEXT));
        p.line_segment([g.right_top(), g.right_bottom()], Stroke::new(2.0, TEXT));
        p.rect_filled(Rect::from_min_size(g.min + vec2(14.0, 5.0), vec2(7.0, 12.0)), CornerRadius::same(1), MOTOR);
        text(ui, pos2(r.left() + 50.0, r.center().y), Align2::LEFT_CENTER, "Keeperwright", sans(17.0), TEXT);
        let mut x = r.left() + 184.0;
        for (page, name, tip) in PAGES {
            let w = 26.0 + 7.6 * name.len() as f32;
            let b = Rect::from_min_size(pos2(x, r.top()), vec2(w, r.height()));
            let e = ui.interact(b, ui.scope_id().with(("page", name)), Sense::click());
            let on = self.page == page;
            text(ui, b.center(), Align2::CENTER_CENTER, name, sans(14.5), if on || e.hovered() { TEXT } else { DIM });
            if on {
                ui.painter().hline(b.x_range().shrink(8.0), r.bottom() - 1.5, Stroke::new(3.0, MOTOR));
            }
            let label = name.to_owned();
            e.widget_info(move || egui::WidgetInfo::selected(egui::Role::RadioButton, true, on, label.clone()));
            if e.clicked() {
                self.page = page;
                self.hand = [0.0; 3];
            }
            e.on_hover_text(tip);
            x += w;
        }
        let d = &self.rig.design;
        let s = format!("{}  ·  {}  ·  simulated, nothing is built yet", d.motor().name, d.camera().name);
        text(ui, pos2(r.right() - 14.0, r.center().y), Align2::RIGHT_CENTER, s, sans(12.5), DIM);
    }

    fn wanted(&self) -> Eye {
        let mut e = match self.page {
            _ if self.free.is_some() => self.free.unwrap_or(self.now),
            Page::Machine => {
                let mut e = close_up(self.group);
                if self.apart > 0.02 && self.group.is_none() {
                    let k = self.apart as f32;
                    e.at += (e.at - e.to) * 0.32 * k;
                    e.to += vec3(0.0, 0.12, 0.06) * k;
                } else if self.apart > 0.02 {
                    e.at += (e.at - e.to) * 0.75 * self.apart as f32;
                }
                e
            }
            _ => match (self.view, self.game.phase) {
                (View::Auto, Phase::Aim | Phase::Load(_)) => preset(View::Shooter),
                (View::Auto, _) => {
                    // From the side to which the ball goes, slowly closer
                    let side = self.game.take.as_ref().map_or(1.0, |t| if t.record.x < 0.0 { -1.0 } else { 1.0 });
                    let mut e = preset(View::Side);
                    e.at.x *= side;
                    e.to.x *= side;
                    let k = self.game.take.as_ref().map_or(0.0, |t| (self.game.t / t.end()).clamp(0.0, 1.0)) as f32;
                    e.at = e.at.lerp(vec3(-0.98 * side, 1.62, 0.80), k);
                    e
                }
                (v, _) => preset(v),
            },
        };
        let d = e.at - e.to;
        let (yaw, up) = (d.y.atan2(d.x) + self.hand[0] + self.orbit, (d.z / d.length()).asin());
        let up = (up + self.hand[1]).clamp(0.03, 1.5);
        let far = d.length() * (-self.hand[2]).exp();
        e.at = e.to + vec3(yaw.cos() * up.cos(), yaw.sin() * up.cos(), up.sin()) * far;
        e
    }

    fn pose(&self) -> Pose {
        let mut p = Pose { x: 0.0, belt: 0.0, apart: self.apart as f32, ball: vec3(0.0, 2.0, 0.1), aim: None, fan: self.fan, only: None };
        if self.page == Page::Machine && !self.bare || self.page == Page::Machine {
            if self.group.is_none() || self.group != Some(Group::Rail) {
                p.x = 0.30 * (self.drive * 1.3).sin() * (1.0 - self.apart as f32).max(0.0);
            }
            p.belt = p.x;
            p.ball = vec3(0.45 * (self.drive * 0.7).sin(), 1.4, 0.2);
            if self.only {
                p.only = self.group;
            }
            return p;
        }
        p.apart = 0.0;
        if let Some(t) = self.game.take.as_ref().filter(|_| !matches!(self.game.phase, Phase::Aim | Phase::Load(_))) {
            let s = t.sample(self.game.t);
            (p.x, p.belt) = (s.x as f32, s.x as f32);
            p.ball = v(t.ball(self.game.t));
            if self.game.t < t.record.moments.ball + 0.15 {
                p.aim = t.guess(self.game.t).map(|g| t.record.guesses[g].cast).map(|c| (c.x as f32, c.sigma as f32));
            }
        } else {
            p.ball = vec3(self.game.from as f32, SHOT_Y as f32, 0.05);
        }
        p
    }

    /// The machine in three dimensions. Drag to turn, wheel to come closer.
    fn picture(&mut self, ui: &mut Ui, r: Rect, host: &mut dyn Register) -> Eye {
        let aiming = self.page == Page::Play && matches!(self.game.phase, Phase::Aim | Phase::Load(_));
        let e = ui.interact(r, ui.scope_id().with("picture"), Sense::click_and_drag());
        if e.dragged_by(PointerButton::Secondary) || (e.dragged_by(PointerButton::Primary) && !aiming) {
            let d = e.drag_delta();
            self.hand[0] -= 0.006 * d.x;
            self.hand[1] += 0.006 * d.y;
        }
        if e.hovered() {
            self.hand[2] = (self.hand[2] + 0.0016 * ui.input(|i| i.smooth_scroll_delta().y)).clamp(-0.9, 1.6);
        }
        if e.double_clicked() {
            self.hand = [0.0; 3];
        }
        let want = self.wanted();
        let k = 1.0 - (-5.5 * self.dt as f32).exp();
        self.now = Eye { at: self.now.at.lerp(want.at, k), to: self.now.to.lerp(want.to, k), open: self.now.open + (want.open - self.now.open) * k };
        let aspect = r.width() / r.height();
        let pose = self.pose();
        let mut show = Show { cut: if self.page == Page::Machine { self.cut as f32 } else { 0.0 }, night: self.night as f32, ..Show::default() };
        if self.page != Page::Machine {
            match self.game.phase {
                Phase::Aim | Phase::Load(_) => {
                    show.ball = Some((vec3(self.game.from as f32, SHOT_Y as f32, 0.05), glam::Quat::IDENTITY));
                    if let Some((x, z)) = self.game.aim {
                        show.cross = Some((x as f32, z as f32, if let Phase::Load(s) = self.game.phase { 0.05 * (1.0 - power(s)) as f32 } else { 0.05 }));
                    }
                }
                _ => {
                    if let Some(t) = &self.game.take {
                        t.show(self.game.t, &mut show);
                    }
                }
            }
        }
        let now = self.now;
        self.stage.build(&pose, &show, &now);
        let points = [(r.width() * ui.ctx().pixels_per_point()) as u32, (r.height() * ui.ctx().pixels_per_point()) as u32];
        match self.gpu.as_mut().map_err(|e| e.clone()).and_then(|g| g.draw(&self.stage.scene, &now, points, host)) {
            Ok(id) => {
                // The card counts from the bottom
                ui.painter().image(id, r, Rect::from_min_max(pos2(0.0, 1.0), pos2(1.0, 0.0)), Color32::WHITE);
            }
            Err(e) => {
                _ = wrapped(
                    ui,
                    r.min + vec2(20.0, 20.0),
                    r.width() - 40.0,
                    &format!("The graphics card cannot draw the machine: {e}. Everything else works."),
                    14.0,
                    BAD,
                )
            }
        }
        // Aim and shoot
        if aiming {
            let mouse = ui.input(|i| i.pointer.hover_pos()).filter(|p| r.contains(*p));
            if let Some(p) = mouse {
                let d = now.ray(aspect, [(p.x - r.left()) / r.width(), (p.y - r.top()) / r.height()]);
                let s = (PLANE_Y as f32 - now.at.y) / d.y;
                let q = now.at + d * s;
                let (hx, hz) = (0.5 * GOAL_W - 0.05, GOAL_H - 0.05);
                self.game.aim = (s > 0.0).then(|| (f64::from(q.x).clamp(-hx, hx), f64::from(q.z).clamp(0.06, hz)));
            }
            if e.is_pointer_button_down_on() && ui.input(|i| i.pointer.primary_down()) {
                if self.game.phase == Phase::Aim {
                    self.game.phase = Phase::Load(0.0);
                }
            } else if let (Phase::Load(s), Some((x, z))) = (self.game.phase, self.game.aim) {
                let speed = speed_of(power(s));
                self.shoot(x, z, speed, -self.game.spin);
            }
        }
        now
    }

    fn play(&mut self, ui: &mut Ui, r: Rect, host: &mut dyn Register) {
        let side = 372.0f32.min(0.34 * r.width());
        let low = 190.0f32.min(0.27 * r.height());
        let pic = Rect::from_min_max(r.min, pos2(r.right() - side - 6.0, r.bottom() - low - 6.0));
        self.picture(ui, pic, host);
        self.over(ui, pic);
        let right = Rect::from_min_max(pos2(pic.right() + 6.0, r.top()), pos2(r.right(), pic.bottom()));
        let score = Rect::from_min_size(right.min, vec2(right.width(), 196.0));
        self.score(ui, score);
        self.race(ui, Rect::from_min_max(pos2(right.left(), score.bottom() + 6.0), right.max));
        self.live(ui, Rect::from_min_max(pos2(r.left(), pic.bottom() + 6.0), r.max));
    }

    /// Words and buttons on top of the picture.
    fn over(&mut self, ui: &Ui, r: Rect) {
        let mut x = r.right() - 10.0;
        for (v, name, tip) in VIEWS.into_iter().rev() {
            let b = Rect::from_min_max(pos2(x - 60.0, r.top() + 10.0), pos2(x, r.top() + 34.0));
            if choice(ui, b, name, self.view == v, TEXT, tip) {
                self.view = v;
                self.hand = [0.0; 3];
            }
            x -= 64.0;
        }
        if !matches!(self.game.phase, Phase::Aim | Phase::Load(_)) {
            veil(ui, Rect::from_min_max(pos2(r.left(), r.bottom() - 90.0), r.max));
        }
        let mid = pos2(r.center().x, r.bottom() - 46.0);
        match self.game.phase {
            Phase::Aim => {
                self.hint(ui, mid, "Aim with the mouse. Hold the left button to build up speed, let go to shoot.");
            }
            Phase::Load(s) => {
                let k = power(s);
                let b = Rect::from_center_size(mid, vec2(320.0, 16.0));
                ui.painter().rect_filled(b.expand(3.0), CornerRadius::same(3), fade(BACK, 0.85));
                ui.painter().rect_filled(Rect::from_min_size(b.min, vec2(b.width() * k as f32, b.height())), CornerRadius::same(2), mix(CHIP, BAD, k as f32));
                text(
                    ui,
                    b.center() - vec2(0.0, 26.0),
                    Align2::CENTER_CENTER,
                    format!("{:.0} m/s  =  {:.0} km/h", speed_of(k), 3.6 * speed_of(k)),
                    mono(17.0),
                    TEXT,
                );
            }
            Phase::Fly | Phase::Rest => {
                let b = Rect::from_center_size(mid, vec2(230.0, 46.0));
                let name = if self.game.demo {
                    "Take a shot"
                } else if self.game.marks.len() >= 5 {
                    "New match"
                } else {
                    "Next shot"
                };
                if self.open() && button(ui, b, name, true, "Or press the space bar") {
                    self.next_ball();
                }
                if self.game.demo {
                    self.hint(ui, r.min + vec2(118.0, 24.0), "Example shot, 17 m/s");
                }
            }
        }
        // The moment, large, while the ball flies
        if let (Phase::Fly | Phase::Rest, Some(t)) = (self.game.phase, &self.game.take) {
            let ms = 1e3 * self.game.t.min(t.record.moments.ball);
            let at = pos2(r.left() + 16.0, r.bottom() - 34.0);
            let n = text(ui, at, Align2::LEFT_CENTER, format!("{ms:.0} ms"), mono(34.0), TEXT);
            text(ui, pos2(n.left(), n.top() - 8.0), Align2::LEFT_CENTER, "since the kick", sans(12.5), DIM);
            if self.game.t > t.record.moments.ball {
                let (title, _) = t.story(&self.rig.design);
                let saved = t.record.outcome == Outcome::Saved;
                text(ui, pos2(r.center().x, r.top() + 62.0), Align2::CENTER_CENTER, title, sans(30.0), if saved { MOVE } else { BAD });
            }
        }
        if let Some(f) = &self.fault {
            self.hint(ui, pos2(r.center().x, r.top() + 60.0), f);
        }
    }

    fn hint(&self, ui: &Ui, at: Pos2, s: &str) {
        let g = ui.painter().layout_no_wrap(s.to_owned(), sans(14.0), TEXT);
        let b = Rect::from_center_size(at, g.size() + vec2(24.0, 14.0));
        ui.painter().rect_filled(b, CornerRadius::same(3), fade(BACK, 0.80));
        ui.painter().galley(b.min + vec2(12.0, 7.0), g, TEXT);
    }

    fn score(&mut self, ui: &Ui, r: Rect) {
        let i = panel(ui, r, "Beat the robot: three goals out of five");
        for (k, b) in split::<5>(Rect::from_min_size(i.min, vec2(i.width(), 34.0)), 6.0).into_iter().enumerate() {
            let m = self.game.marks.get(k);
            let (c, s) = match m {
                None => (LINE, ""),
                Some(true) => (MOVE, "Goal"),
                Some(false) => (MOTOR, "Saved"),
            };
            ui.painter().rect_filled(b, CornerRadius::same(2), if m.is_some() { mix(PANEL, c, 0.22) } else { BACK });
            ui.painter().rect_stroke(b, CornerRadius::same(2), Stroke::new(1.0, c), StrokeKind::Inside);
            text(
                ui,
                b.center(),
                Align2::CENTER_CENTER,
                if s.is_empty() { format!("{}", k + 1) } else { s.into() },
                sans(13.0),
                if s.is_empty() { FAINT } else { TEXT },
            );
        }
        let goals = self.game.marks.iter().filter(|m| **m).count();
        let left5 = 5 - self.game.marks.len();
        let line = if goals >= 3 {
            "You beat the robot.".to_owned()
        } else if goals + left5 < 3 {
            "The robot wins this one.".to_owned()
        } else {
            format!("{goals} of 3 goals, {left5} shots left")
        };
        left(ui, i.left(), i.top() + 50.0, line, 13.5, TEXT);
        for (k, b) in split::<3>(Rect::from_min_size(i.min + vec2(0.0, 66.0), vec2(i.width(), 26.0)), 6.0).into_iter().enumerate() {
            if choice(ui, b, LEVELS[k].0, self.game.level == k, MOTOR, LEVELS[k].1) {
                self.set_level(k);
            }
        }
        let [a, b] = split::<2>(Rect::from_min_size(i.min + vec2(0.0, 104.0), vec2(i.width(), 34.0)), 18.0);
        slider(ui, a, "Slow motion", &mut self.game.slow, 1.0, 40.0, |v| format!("{v:.0} x"), "How much slower than reality you see the shot");
        slider(
            ui,
            b,
            "Spin",
            &mut self.game.spin,
            -40.0,
            40.0,
            |v| if v.abs() < 2.0 { "none".into() } else { format!("{} {:.0} rad/s", if v < 0.0 { "left" } else { "right" }, v.abs()) },
            "Bends the path of the ball",
        );
    }

    /// The time budget: who needs how much of the time that the ball gives.
    fn race(&mut self, ui: &Ui, r: Rect) {
        let i = panel(ui, r, "The race, in milliseconds after the kick");
        let Some(t) = &self.game.take else { return };
        let m = t.record.moments;
        let live = if matches!(self.game.phase, Phase::Aim | Phase::Load(_)) { m.ball } else { self.game.t };
        let sure = if m.sure > 0.0 { m.sure } else { m.ball };
        let order = if m.order > 0.0 { m.order } else { sure };
        let there = m.there.unwrap_or(m.ball);
        let current = if m.current > 0.0 { m.current } else { order }.min(there);
        let stay = m.there.is_some_and(|t| t < order);
        let rows: [(&str, f64, f64, Color32, &str); 6] = [
            ("Camera takes a picture", 0.0, m.picture, CAMERA, "The kick can happen right after a picture, so the first one is a little late"),
            ("Picture reaches the PC", m.picture, m.arrived, CAMERA, "Exposure, reading out and the USB cable"),
            ("Prediction gets sure", m.arrived, sure, PREDICT, "More pictures make it better. It starts to move when it is sure enough"),
            ("Order to the chip", sure, order, CHIP, "Twelve bytes over the serial cable"),
            ("Current in the motor", order, current, MOTOR, "The coils resist a quick change"),
            ("Belt pulls the blocker", current, there, MOVE, "Speeding up and braking"),
        ];
        let end = m.ball.max(0.01) * 1.04;
        let low = 112.0;
        // The numbers stand to the right of the bars
        let wide = i.width() - 46.0;
        let h = ((i.height() - low) / 6.0).clamp(24.0, 44.0);
        let bar = |a: f64, b: f64, y: f32| {
            let x = |t: f64| i.left() + wide * (t / end) as f32;
            Rect::from_min_max(pos2(x(a), y), pos2(x(b).max(x(a) + 1.5), y + (h - 19.0).clamp(6.0, 14.0)))
        };
        for (k, (name, a, b, c, tip)) in rows.into_iter().enumerate() {
            let y = i.top() + h * k as f32;
            let on = live >= a;
            left(ui, i.left(), y + 7.0, name, 12.5, if on { TEXT } else { FAINT });
            let gone = b.min(live);
            let shown = if stay && k > 2 {
                "0".into()
            } else if on {
                format!("{:.1}", 1e3 * (gone - a).max(0.0))
            } else {
                "–".into()
            };
            number(ui, i.right(), y + 21.0, shown, 12.5, if on { c } else { FAINT });
            ui.painter().rect_filled(bar(0.0, end, y + 15.0), CornerRadius::ZERO, BACK);
            if on && !(stay && k > 2) {
                ui.painter().rect_filled(bar(a, gone.max(a), y + 15.0), CornerRadius::ZERO, c);
            }
            let e = ui.interact(Rect::from_min_size(pos2(i.left(), y), vec2(i.width(), h)), ui.scope_id().with(("race", k)), Sense::hover());
            e.on_hover_text(tip);
        }
        let x = i.left() + wide * (m.ball / end) as f32;
        let bottom = i.top() + 6.0 * h;
        ui.painter().vline(x, egui::Rangef::new(i.top() + 14.0, bottom), Stroke::new(1.5, BALL));
        ui.painter().vline(i.left() + wide * (live.min(end) / end) as f32, egui::Rangef::new(i.top() + 14.0, bottom), Stroke::new(1.0, fade(BALL, 0.35)));
        let y = bottom + 10.0;
        let done = live >= m.ball;
        if done {
            let (_, story) = t.story(&self.rig.design);
            let (big, c) = match t.spare() {
                Some(s) => (format!("{:.0} ms to spare", 1e3 * s), MOVE),
                None => ("not in time".into(), BAD),
            };
            left(ui, i.left(), y + 8.0, big, 21.0, c);
            number(ui, i.right(), y + 8.0, format!("ball {:.0} ms", 1e3 * m.ball), 12.5, BALL);
            wrapped(ui, pos2(i.left(), y + 26.0), i.width(), &story, 13.0, DIM);
        } else {
            left(ui, i.left(), y + 8.0, format!("{:.0} ms left", 1e3 * (m.ball - live).max(0.0)), 21.0, BALL);
            wrapped(
                ui,
                pos2(i.left(), y + 26.0),
                i.width(),
                "The white line is the moment at which the ball crosses. Everything has to be done before.",
                13.0,
                DIM,
            );
        }
    }

    fn live(&mut self, ui: &Ui, r: Rect) {
        let Some(t) = &self.game.take else { return };
        let end = 1e3 * (t.record.moments.ball + 0.06);
        let now = if matches!(self.game.phase, Phase::Aim | Phase::Load(_)) { f64::MAX } else { self.game.t };
        let samples: Vec<_> = t.record.samples.iter().filter(|s| s.t <= now && 1e3 * s.t <= end).step_by(2).copied().collect();
        let guesses: Vec<_> = t.record.guesses.iter().filter(|g| g.ready <= now).collect();
        let [a, b, c, d] = split::<4>(r, 6.0);
        let cm = 100.0;
        let ball = 1e3 * t.record.moments.ball;

        let i = panel(ui, a, "Place in cm");
        legend(ui, a, &[("guess", PREDICT), ("plan", CHIP), ("blocker", MOVE), ("ball", BALL)]);
        let q = Chart::new(ui, i, [0.0, end], [-52.0, 52.0]);
        q.band(
            &guesses.iter().map(|g| (1e3 * g.ready, cm * (g.cast.x - 2.0 * g.cast.sigma), cm * (g.cast.x + 2.0 * g.cast.sigma))).collect::<Vec<_>>(),
            fade(PREDICT, 0.25),
        );
        q.line(guesses.iter().map(|g| (1e3 * g.ready, cm * g.cast.x)), PREDICT, 1.5);
        q.line(samples.iter().map(|s| (1e3 * s.t, cm * s.plan)), CHIP, 1.5);
        q.line(samples.iter().map(|s| (1e3 * s.t, cm * s.x)), MOVE, 2.0);
        if now >= t.record.moments.ball {
            q.dot(ball, cm * t.record.x, BALL);
        }
        q.moment(ball, fade(BALL, 0.5));

        let i = panel(ui, b, "How unsure the guess is, ± cm");
        let q = Chart::new(ui, i, [0.0, end], [0.0, 25.0]);
        q.line([(0.0, cm * self.rig.design.sure), (end, cm * self.rig.design.sure)], fade(CHIP, 0.7), 1.0);
        q.line(guesses.iter().map(|g| (1e3 * g.ready, cm * g.cast.sigma)), PREDICT, 2.0);
        q.moment(ball, fade(BALL, 0.5));

        let i = panel(ui, c, "Motor current in A");
        let most = self.rig.design.amps();
        let q = Chart::new(ui, i, [0.0, end], [-1.15 * most, 1.15 * most]);
        for s in [-1.0, 1.0] {
            q.line([(0.0, s * most), (end, s * most)], fade(BAD, 0.6), 1.0);
        }
        q.line(samples.iter().map(|s| (1e3 * s.t, s.amps)), MOTOR, 2.0);
        q.moment(ball, fade(BALL, 0.5));

        let i = panel(ui, d, "Speed of the blocker in m/s");
        let q = Chart::new(ui, i, [0.0, end], [-5.2, 5.2]);
        q.line(samples.iter().map(|s| (1e3 * s.t, s.v)), MOVE, 2.0);
        q.moment(ball, fade(BALL, 0.5));
    }

    fn machine(&mut self, ui: &mut Ui, r: Rect, host: &mut dyn Register) {
        let side = 330.0f32.min(0.33 * r.width());
        let pic = Rect::from_min_max(r.min, pos2(r.right() - side - 6.0, r.bottom()));
        let eye = self.picture(ui, pic, host);
        // What is under the mouse?
        if let Some(p) = ui.input(|i| i.pointer.hover_pos()).filter(|p| pic.contains(*p) && !ui.input(|i| i.pointer.any_down())) {
            let d = eye.ray(pic.width() / pic.height(), [(p.x - pic.left()) / pic.width(), (p.y - pic.top()) / pic.height()]);
            if let Some(k) = self.stage.machine.pick(&self.pose(), eye.at, d) {
                let part = &self.stage.machine.parts[k];
                let g = GROUPS.iter().find(|g| g.0 == part.group).map_or("", |g| g.1);
                self.hint(ui, p + vec2(0.0, -28.0), &format!("{}  ·  {g}", part.name));
            }
        }
        self.hint(ui, pos2(pic.left() + 190.0, pic.bottom() - 24.0), "Drag to turn, wheel to come closer, point at a part");
        let i = panel(ui, Rect::from_min_max(pos2(pic.right() + 6.0, r.top()), r.max), &format!("{} modelled parts", self.stage.machine.count(None)));
        let line = |k: f32| Rect::from_min_size(pos2(i.left(), i.top() + 40.0 * k), vec2(i.width(), 34.0));
        slider(ui, line(0.0), "Pull apart", &mut self.apart, 0.0, 1.0, |v| format!("{:.0} %", 100.0 * v), "Every part moves away from its place");
        slider(ui, line(1.0), "Cut open", &mut self.cut, 0.0, 1.0, |v| format!("{:.0} %", 100.0 * v), "Opens motor, camera, rail block and power supply");
        slider(ui, line(2.0), "Darkness", &mut self.night, 0.0, 1.0, |v| format!("{:.0} %", 100.0 * v), "");
        let y = i.top() + 124.0;
        let [a, b] = split::<2>(Rect::from_min_size(pos2(i.left(), y), vec2(i.width(), 26.0)), 6.0);
        if choice(ui, a, if self.run { "Running" } else { "Standing still" }, self.run, MOVE, "Lets the carriage drive") {
            self.run = !self.run;
        }
        if choice(ui, b, "Only this group", self.only, MOTOR, "Everything else turns grey") {
            self.only = !self.only;
        }
        let mut y = y + 38.0;
        let h = ((i.bottom() - y - 86.0) / 11.0).clamp(22.0, 34.0);
        let entries = std::iter::once((None, "Whole machine")).chain(GROUPS.iter().map(|g| (Some(g.0), g.1)));
        for (g, name) in entries {
            let b = Rect::from_min_size(pos2(i.left(), y), vec2(i.width(), h - 2.0));
            let e = ui.interact(b, ui.scope_id().with(("group", name)), Sense::click());
            let on = self.group == g;
            if on || e.hovered() {
                ui.painter().rect_filled(b, CornerRadius::same(2), if on { mix(PANEL, MOTOR, 0.22) } else { RAISED });
            }
            left(ui, b.left() + 8.0, b.center().y, name, 13.5, if on { TEXT } else { DIM });
            number(ui, b.right() - 8.0, b.center().y, self.stage.machine.count(g), 12.5, FAINT);
            let label = name.to_owned();
            e.widget_info(move || egui::WidgetInfo::selected(egui::Role::RadioButton, true, on, label.clone()));
            if e.clicked() {
                self.group = g;
                self.hand = [0.0; 3];
            }
            y += h;
        }
        let s = self.group.and_then(|g| GROUPS.iter().find(|x| x.0 == g)).map_or("Choose a group to go there. Cut open shows what is inside.", |g| g.2);
        wrapped(ui, pos2(i.left(), y + 10.0), i.width(), s, 13.5, DIM);
    }

    fn test(&mut self, ui: &mut Ui, r: Rect) {
        let up = 0.60 * r.height();
        let a = Rect::from_min_size(r.min, vec2(0.52 * r.width(), up));
        let b = Rect::from_min_max(pos2(a.right() + 6.0, r.top()), pos2(r.right(), a.bottom()));
        let c = Rect::from_min_max(pos2(r.left(), a.bottom() + 6.0), r.max);
        self.goal_map(ui, a);
        self.by_speed(ui, b);
        self.training(ui, c);
    }

    fn goal_map(&mut self, ui: &Ui, r: Rect) {
        let i = panel(ui, r, "Where is it hard? Share of saved shots, as the shooter sees the goal");
        let Some(rep) = &self.lab.report else {
            left(ui, i.left(), i.top() + 20.0, "4 000 shots are being played …", 15.0, DIM);
            return;
        };
        let map = rep.by_place(self.lab.range[0], self.lab.range[1]);
        let w = i.width().min((i.height() - 62.0) * (GOAL_W / GOAL_H) as f32);
        let g = Rect::from_min_size(pos2(i.center().x - 0.5 * w, i.top() + 8.0), vec2(w, w * (GOAL_H / GOAL_W) as f32));
        let (cw, ch) = (g.width() / COLS as f32, g.height() / ROWS as f32);
        for (row, line) in map.iter().enumerate() {
            for (col, t) in line.iter().enumerate() {
                // x grows to the robot's right, which is the shooter's left
                let b = Rect::from_min_size(pos2(g.right() - cw * (col + 1) as f32, g.bottom() - ch * (row + 1) as f32), vec2(cw, ch)).shrink(1.0);
                let k = t.rate() as f32;
                let c = if t.n == 0 {
                    BACK
                } else if k > 0.5 {
                    mix(rgb(0x4a4a30), rgb(0x1f8a57), (k - 0.5) * 2.0)
                } else {
                    mix(rgb(0xb0352f), rgb(0x4a4a30), k * 2.0)
                };
                ui.painter().rect_filled(b, CornerRadius::ZERO, c);
                if t.n > 0 {
                    text(ui, b.center(), Align2::CENTER_CENTER, format!("{:.0}", 100.0 * t.rate()), mono(14.0), TEXT);
                }
                let e = ui.interact(b, ui.scope_id().with(("cell", row, col)), Sense::hover());
                e.on_hover_text(format!(
                    "{} shots here: {} saved, {} impossible, {} known too late, {} wrong place",
                    t.n, t.saved, t.impossible, t.late, t.wrong
                ));
            }
        }
        let p = ui.painter();
        let s = Stroke::new(5.0, BALL);
        p.line_segment([g.left_bottom(), g.left_top() - vec2(0.0, 2.0)], s);
        p.line_segment([g.right_bottom(), g.right_top() - vec2(0.0, 2.0)], s);
        p.line_segment([g.left_top() - vec2(2.5, 2.0), g.right_top() + vec2(2.5, -2.0)], s);
        let y = i.bottom() - 34.0;
        let [a, b] = split::<2>(Rect::from_min_size(pos2(i.left(), y), vec2(i.width(), 34.0)), 24.0);
        let ms = |v: f64| format!("{v:.0} m/s");
        let mut q = self.lab.range;
        slider(ui, a, "Shots from", &mut q[0], SLOW, FAST - 2.0, ms, "Only shots that start faster than this");
        slider(ui, b, "up to", &mut q[1], SLOW + 2.0, FAST, ms, "Only shots that start slower than this");
        q[1] = q[1].max(q[0] + 2.0);
        self.lab.range = q;
    }

    fn by_speed(&mut self, ui: &Ui, r: Rect) {
        let i = panel(ui, r, "What happens to shots of every speed, in %");
        let Some(rep) = &self.lab.report else { return };
        let t = rep.total();
        let big = text(ui, pos2(i.left(), i.top() + 22.0), Align2::LEFT_CENTER, format!("{:.1} %", 100.0 * t.rate()), mono(34.0), MOVE);
        left(ui, big.right() + 14.0, i.top() + 12.0, format!("saved, ± {:.1}, of {} new shots", 100.0 * t.margin(), t.n), 13.5, TEXT);
        left(ui, big.right() + 14.0, i.top() + 31.0, format!("{:.1} % of the shots that this machine could reach at all", 100.0 * t.of_possible()), 13.5, DIM);
        let c = Rect::from_min_max(pos2(i.left(), i.top() + 74.0), i.max);
        let q = Chart::new(ui, c, [SLOW, FAST], [0.0, 100.0]);
        stack(&q, &rep.by_speed());
        let at = Rect::from_min_size(pos2(r.left(), i.top() + 44.0), vec2(r.width(), 28.0));
        legend(ui, at, &[("saved", MOVE), ("known too late", PREDICT), ("wrong place", BAD), ("impossible for this motor", NEVER)]);
    }

    fn training(&mut self, ui: &Ui, r: Rect) {
        let i = panel(ui, r, "Training: change five settings a little, keep what saves more");
        let w = 330.0f32.min(0.3 * i.width());
        let l = Rect::from_min_size(i.min, vec2(w, i.height()));
        let busy = self.work.busy();
        let b = Rect::from_min_size(l.min + vec2(0.0, 4.0), vec2(w, 38.0));
        if self.lab.training {
            if button(ui, b, "Stop and check", true, "Then both settings play the same 4 000 new shots") {
                self.work.stop();
            }
        } else if button(ui, b, "Let it train", true, "Every try plays 900 training shots. The test afterwards uses other ones") && !busy {
            self.train(60);
        }
        let b = Rect::from_min_size(l.min + vec2(0.0, 48.0), vec2(w, 28.0));
        if button(
            ui,
            b,
            if busy && !self.lab.training { "Shots are being played …" } else { "Test with 4 000 new shots" },
            false,
            "New shots every time, none of them was used for training",
        ) && !busy
        {
            self.work.test(&self.rig.design, 4000);
        }
        let y = l.top() + 88.0;
        if let Some((rep, best)) = &self.lab.trained {
            let [a, b] = [rep[0].total(), rep[1].total()];
            left(ui, l.left(), y + 6.0, "On 4 000 shots that the training never saw:", 13.0, DIM);
            left(ui, l.left(), y + 30.0, format!("{:.1} %  before", 100.0 * a.rate()), 15.0, TEXT);
            left(ui, l.left(), y + 52.0, format!("{:.1} %  after, ± {:.1}", 100.0 * b.rate(), 100.0 * b.margin()), 15.0, MOVE);
            let best = best.clone();
            if l.bottom() > y + 96.0 && button(ui, Rect::from_min_size(pos2(l.left(), y + 68.0), vec2(w, 28.0)), "Use the trained settings", false, "") {
                let after = rep[1].clone();
                self.put_in(&best);
                self.lab.report = Some(after);
                return;
            }
        } else {
            wrapped(
                ui,
                pos2(l.left(), y),
                w,
                "The settings are: how hard the controller reacts to place and to speed, how much of the motor it uses, how sure it wants to be before it moves, and how much it trusts its own physics.",
                13.0,
                DIM,
            );
        }
        let c = Rect::from_min_max(pos2(l.right() + 18.0, i.top()), i.max);
        let t = &self.lab.trials;
        if t.is_empty() {
            wrapped(
                ui,
                pos2(c.left() + 40.0, c.center().y - 10.0),
                c.width() - 60.0,
                if self.lab.training { "The first tries are running …" } else { "Every try will appear here as a point, the best so far as a line." },
                14.0,
                FAINT,
            );
            return;
        }
        let lo = t.iter().map(|t| t.rate).fold(1.0, f64::min) * 100.0;
        let hi = t.iter().map(|t| t.best).fold(0.0, f64::max) * 100.0;
        let q = Chart::new(ui, c, [0.0, 60.0f64.max(t.len() as f64)], [(lo - 1.0).max(0.0), (hi + 1.0).min(100.0)]);
        q.line(t.iter().enumerate().map(|(i, t)| (i as f64 + 1.0, 100.0 * t.best)), MOVE, 2.0);
        for (k, t) in t.iter().enumerate() {
            q.dot(k as f64 + 1.0, 100.0 * t.rate, if t.kept { CHIP } else { FAINT });
        }
        legend(ui, r, &[("a try", FAINT), ("kept", CHIP), ("best so far, on training shots", MOVE)]);
    }

    fn design(&mut self, ui: &mut Ui, r: Rect) {
        let l = Rect::from_min_size(r.min, vec2(0.40 * r.width(), r.height()));
        let right = Rect::from_min_max(pos2(l.right() + 6.0, r.top()), r.max);
        let i = panel(ui, l, "Choose the parts");
        let d = &mut self.plan.design;
        let mut y = i.top();
        let h = ((i.height() - 215.0) / 9.0).clamp(26.0, 62.0);
        let mut pick = |ui: &Ui, name: &str, note: &str, euro: f64, on: bool, c: Color32| {
            let b = Rect::from_min_size(pos2(i.left(), y), vec2(i.width(), h - 3.0));
            let e = ui.interact(b, ui.scope_id().with(("part", name)), Sense::click());
            ui.painter().rect_filled(
                b,
                CornerRadius::same(2),
                if on {
                    mix(PANEL, c, 0.20)
                } else if e.hovered() {
                    RAISED
                } else {
                    BACK
                },
            );
            ui.painter().rect_stroke(b, CornerRadius::same(2), Stroke::new(1.0, if on { c } else { LINE }), StrokeKind::Inside);
            let two = h > 38.0;
            left(ui, b.left() + 10.0, b.center().y - if two { 8.0 } else { 0.0 }, name, 14.0, if on { TEXT } else { DIM });
            if two {
                left(ui, b.left() + 10.0, b.center().y + 9.0, note, 12.0, FAINT);
            }
            number(ui, b.right() - 10.0, b.center().y, format!("{euro:.0} €"), 13.0, DIM);
            let label = name.to_owned();
            e.widget_info(move || egui::WidgetInfo::selected(egui::Role::RadioButton, true, on, label.clone()));
            y += h;
            let hit = e.clicked();
            e.on_hover_text(note);
            hit
        };
        for (k, m) in MOTORS.iter().enumerate() {
            if pick(ui, m.name, m.note, m.euro, d.motor == k, MOTOR) {
                d.motor = k;
            }
        }
        for (k, m) in CAMERAS.iter().enumerate() {
            if pick(ui, m.name, m.note, m.euro, d.camera == k, CAMERA) {
                d.camera = k;
            }
        }
        y += 6.0;
        let [a, b] = split::<2>(Rect::from_min_size(pos2(i.left(), y), vec2(i.width(), 26.0)), 14.0);
        for (k, b) in split::<2>(a, 4.0).into_iter().enumerate() {
            if choice(ui, b, ["One camera", "Two cameras"][k], d.cameras == k + 1, CAMERA, "Two see the distance better") {
                d.cameras = k + 1;
            }
        }
        for (k, b) in split::<3>(b, 4.0).into_iter().enumerate() {
            if choice(ui, b, &format!("{:.0} V", SUPPLIES[k]), d.volts == SUPPLIES[k], MOTOR, "Voltage of the supply") {
                d.volts = SUPPLIES[k];
            }
        }
        y += 38.0;
        let mut teeth = f64::from(d.teeth);
        let line = |k: usize| split::<2>(Rect::from_min_size(pos2(i.left(), y + 42.0 * (k / 2) as f32), vec2(i.width(), 34.0)), 24.0)[k % 2];
        slider(ui, line(0), "Teeth of the pulley", &mut teeth, 12.0, 40.0, |v| format!("{v:.0}"), "Small: more force. Large: more speed");
        d.teeth = teeth.round() as u32;
        slider(ui, line(1), "Width of the blocker", &mut d.blocker, 0.12, 0.36, |v| format!("{:.0} cm", 100.0 * v), "Wider covers more, but is heavier");
        slider(ui, line(2), "Speed limit", &mut d.speed, 1.0, 8.0, |v| format!("{v:.1} m/s"), "Every bit more is more energy that has to be stopped");
        slider(
            ui,
            line(3),
            "Used share of the motor force",
            &mut d.push,
            0.3,
            0.9,
            |v| format!("{:.0} %", 100.0 * v),
            "The rest is for the controller, to correct errors",
        );
        slider(ui, line(4), "Moves when sure within", &mut d.sure, 0.02, 0.5, |v| format!("± {:.0} cm", 100.0 * v), "Early and unsure, or late and right?");
        let b = line(5);
        let same = self.plan.design == self.rig.design;
        if button(
            ui,
            Rect::from_min_size(b.min, vec2(b.width(), 32.0)),
            if same { "This is the machine" } else { "Put it into the machine" },
            !same,
            "Then you can play against it",
        ) && !same
        {
            let d = self.plan.design.clone();
            self.put_in(&d);
            self.game.level = 9;
            self.game.marks.clear();
        }

        // What it means
        let top = Rect::from_min_size(right.min, vec2(right.width(), 176.0));
        let i = panel(ui, top, "What this machine can do. Same 1 500 shots for both, prices are estimates");
        let (d, old) = (&self.plan.design, &self.rig.design);
        let lat = |d: &Design| 1e3 * (d.camera().exposure * 0.5 + d.camera().transfer + keeperwright_engine::shot::THINK + keeperwright_engine::shot::CABLE);
        let facts: [(&str, f64, f64, &str, usize, bool); 6] = [
            ("Acceleration", f64::from(d.limits().accel), f64::from(old.limits().accel), "m/s²", 0, true),
            ("Top speed", f64::from(d.limits().speed), f64::from(old.limits().speed), "m/s", 1, true),
            ("Picture to order", lat(d), lat(old), "ms", 1, false),
            ("Moving mass", d.carriage() + d.turning(), old.carriage() + old.turning(), "kg", 2, false),
            ("Energy at top speed", d.energy(), old.energy(), "J", 1, false),
            ("Parts, about", d.euro(), old.euro(), "€", 0, false),
        ];
        for (k, b) in split::<3>(Rect::from_min_size(i.min, vec2(i.width() * 0.60, 0.0)), 10.0)
            .into_iter()
            .chain(split::<3>(Rect::from_min_size(i.min + vec2(0.0, 68.0), vec2(i.width() * 0.60, 0.0)), 10.0))
            .enumerate()
        {
            let (name, v, o, unit, digits, more) = facts[k];
            left(ui, b.left(), b.top() + 8.0, name, 12.5, DIM);
            let t = text(ui, pos2(b.left(), b.top() + 30.0), Align2::LEFT_CENTER, format!("{v:.digits$}"), mono(21.0), TEXT);
            left(ui, t.right() + 5.0, b.top() + 33.0, unit, 12.5, DIM);
            if (v - o).abs() > 0.004 * o.abs() {
                left(ui, b.left(), b.top() + 50.0, format!("{:+.digits$}", v - o).replace('-', "−"), 12.5, if (v > o) == more { MOVE } else { MOTOR });
            }
        }
        let x = i.left() + 0.64 * i.width();
        if let Some(rep) = &self.plan.report {
            let t = rep.total();
            left(ui, x, i.top() + 8.0, "Saved shots, 4 to 30 m/s", 12.5, DIM);
            let stale = self.plan.asked.as_ref() != Some(d) || self.work.busy();
            text(ui, pos2(x, i.top() + 46.0), Align2::LEFT_CENTER, format!("{:.1} %", 100.0 * t.rate()), mono(42.0), if stale { DIM } else { MOVE });
            if let Some(b) = &self.plan.base {
                let k = 100.0 * (t.rate() - b.total().rate());
                left(ui, x, i.top() + 88.0, format!("{k:+.1} against the machine in use").replace('-', "−"), 13.0, if k < -0.05 { MOTOR } else { DIM });
            }
            left(ui, x, i.top() + 108.0, format!("± {:.1}", 100.0 * t.margin()), 12.5, FAINT);
        }
        let rest = Rect::from_min_max(pos2(right.left(), top.bottom() + 6.0), right.max);
        let half = 0.5 * (rest.height() - 6.0);
        let c = Rect::from_min_size(rest.min, vec2(rest.width(), half));
        let i = panel(ui, c, "What happens to shots of every speed, in %");
        legend(ui, c, &[("saved", MOVE), ("too late", PREDICT), ("wrong place", BAD), ("impossible", NEVER), ("machine in use", BALL)]);
        let q = Chart::new(ui, i, [SLOW, FAST], [0.0, 100.0]);
        if let Some(rep) = &self.plan.report {
            stack(&q, &rep.by_speed());
        }
        if let Some(b) = &self.plan.base {
            q.line(b.by_speed().iter().enumerate().map(|(k, t)| (SLOW + 2.0 * k as f64 + 1.0, 100.0 * t.rate())), BALL, 1.5);
        }
        let c = Rect::from_min_max(pos2(rest.left(), c.bottom() + 6.0), rest.max);
        let i = panel(ui, c, "How far from the middle can it stop a ball, in cm, if it knows the place from the first picture?");
        let q = Chart::new(ui, i, [SLOW, FAST], [0.0, 60.0]);
        let reach = |d: &Design| (0..=52).map(|k| SLOW + 0.5 * f64::from(k)).map(|v| (v, 100.0 * far(d, v))).collect::<Vec<_>>();
        q.band(&reach(d).iter().map(|(v, y)| (*v, 0.0, *y)).collect::<Vec<_>>(), fade(MOVE, 0.30));
        q.line(reach(d), MOVE, 2.0);
        q.line(reach(old), BALL, 1.5);
        q.line([(SLOW, 45.0), (FAST, 45.0)], CHIP, 1.0);
        text(ui, q.at(FAST, 45.0) + vec2(-6.0, -9.0), Align2::RIGHT_CENTER, "ball right beside the post", sans(12.0), CHIP);
        text(ui, q.at(17.0, 0.0) + vec2(0.0, 0.0) - vec2(0.0, 12.0), Align2::CENTER_CENTER, "speed of the shot in m/s", sans(12.0), DIM);
        if let Some((v, _)) = q.mouse() {
            q.moment(v, DIM);
            self.hint(ui, q.at(v, 54.0), &format!("{v:.0} m/s: {:.0} cm", 100.0 * far(d, v)));
        }
    }
}

/// Farthest place from the middle, for a straight shot of this speed, with perfect knowledge after the first picture.
fn far(d: &Design, speed: f64) -> f64 {
    let flat = |v: f64| {
        // Drag only: x = ln(1 + k v t) / k
        let k = 0.5 * 1.2 * std::f64::consts::PI * 0.0025 * 0.47 / 0.03;
        (((SHOT_Y - PLANE_Y) * k).exp() - 1.0) / (k * v)
    };
    let c = d.camera();
    let t = flat(speed) - 0.5 / c.fps - c.exposure - c.transfer - keeperwright_engine::shot::THINK - keeperwright_engine::shot::CABLE - 2e-3;
    let l = d.limits();
    let (a, v) = (f64::from(l.accel), f64::from(l.speed));
    // Where the planner is after this time on its way to a place at which it stops
    let at = |goal: f64| {
        let top = v.min((a * goal).sqrt());
        let (up, all) = (top / a, goal / top + top / a);
        if t <= 0.0 {
            0.0
        } else if t < up {
            0.5 * a * t * t
        } else if t < all - up {
            0.5 * top * up + top * (t - up)
        } else {
            goal - 0.5 * a * (all - t).max(0.0).powi(2)
        }
    };
    (1..=120).map(|k| 0.005 * f64::from(k)).take_while(|ball| *ball <= d.reach() || at(ball.min(d.travel())) + d.reach() >= *ball).last().unwrap_or(0.0)
}

fn stack(q: &Chart, by: &[Tally; BINS]) {
    for (k, t) in by.iter().enumerate() {
        let (a, b) = (SLOW + 2.0 * k as f64, SLOW + 2.0 * k as f64 + 2.0);
        let mut y = 0.0;
        for (n, c) in [(t.saved, MOVE), (t.late, PREDICT), (t.wrong, BAD), (t.impossible, NEVER)] {
            let h = 100.0 * n as f64 / t.n.max(1) as f64;
            if h > 0.0 {
                q.bar(a, b, y, y + h, c);
            }
            y += h;
        }
        // 95 % range of the share of saved shots
        let (m, e, x) = (100.0 * t.rate(), 100.0 * t.margin(), a + 1.0);
        q.line([(x, m - e), (x, (m + e).min(100.0))], BACK, 1.5);
    }
}

/// Darkens the picture towards the bottom, so that words can be read.
fn veil(ui: &Ui, r: Rect) {
    let mut m = egui::Mesh::default();
    for (p, a) in [(r.left_top(), 0.0), (r.right_top(), 0.0), (r.right_bottom(), 0.85), (r.left_bottom(), 0.85)] {
        m.colored_vertex(p, fade(BACK, a));
    }
    m.add_triangle(0, 1, 2);
    m.add_triangle(0, 2, 3);
    ui.painter().add(m);
}

/// Goes up and down again, so waiting too long costs speed.
fn power(s: f64) -> f64 {
    let k = (s / 1.3).rem_euclid(2.0);
    if k > 1.0 { 2.0 - k } else { k }
}

fn speed_of(k: f64) -> f64 {
    6.0 + 24.0 * k
}
