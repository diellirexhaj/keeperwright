//! Draws the window into picture files, without a person in front of it. For checks, pictures and films.

#![allow(unsafe_code)]

use crate::desk::Desk;
use crate::gpu::{Eye, Gpu, Register};
use crate::kit;
use crate::machine::Pose;
use crate::stage::{Show, Stage};
use eframe::egui::{self, Context, Event, Key, Modifiers, PointerButton, Pos2, RawInput, Rect, TextureId, pos2, vec2};
use eframe::egui_glow::Painter;
use eframe::glow::{self, HasContext};
use glam::{Quat, vec3};
use glutin::config::ConfigTemplateBuilder;
use glutin::context::{ContextApi, ContextAttributesBuilder, NotCurrentGlContext, PossiblyCurrentContext};
use glutin::display::{GetGlDisplay, GlDisplay};
use glutin::surface::{Surface, WindowSurface};
use glutin_winit::{DisplayBuilder, GlWindow};
use std::io::Write as _;
use std::sync::Arc;
use std::time::{Duration, Instant};
use winit::raw_window_handle::HasWindowHandle as _;

type Try<T> = Result<T, String>;

fn told(e: impl std::fmt::Display) -> String {
    e.to_string()
}

/// A graphics card without anything on the screen. The hidden window has to stay for it.
struct Card {
    gl: Arc<glow::Context>,
    _context: PossiblyCurrentContext,
    _surface: Surface<WindowSurface>,
    _window: winit::window::Window,
    _events: winit::event_loop::EventLoop<()>,
}

impl Card {
    fn new() -> Try<Self> {
        let events = winit::event_loop::EventLoop::new().map_err(told)?;
        let look =
            winit::window::Window::default_attributes().with_visible(false).with_title("Keeperwright").with_inner_size(winit::dpi::PhysicalSize::new(64, 64));
        let (window, config) = DisplayBuilder::new()
            .with_window_attributes(Some(look))
            .build(&events, ConfigTemplateBuilder::new(), |mut all| all.next().expect("a way to draw"))
            .map_err(told)?;
        let window = window.ok_or("no window")?;
        let handle = window.window_handle().map_err(told)?.as_raw();
        let display = config.display();
        let surface = window.build_surface_attributes(Default::default()).map_err(told)?;
        // SAFETY: the window lives as long as the context and the surface, see the fields.
        unsafe {
            let ways = [None, Some(ContextApi::Gles(None))].map(|api| {
                let b = ContextAttributesBuilder::new();
                api.map_or(b.clone(), |a| b.with_context_api(a)).build(Some(handle))
            });
            let context = ways.iter().find_map(|w| display.create_context(&config, w).ok()).ok_or("the graphics card gives no context")?;
            let surface = display.create_window_surface(&config, &surface).map_err(told)?;
            let context = context.make_current(&surface).map_err(told)?;
            let gl = glow::Context::from_loader_function_cstr(|name| display.get_proc_address(name));
            Ok(Self { gl: Arc::new(gl), _context: context, _surface: surface, _window: window, _events: events })
        }
    }
}

/// A picture on the card that takes the place of the window.
struct Canvas {
    buffer: glow::Framebuffer,
    texture: glow::Texture,
    size: [u32; 2],
}

impl Canvas {
    fn new(gl: &glow::Context, size: [u32; 2]) -> Try<Self> {
        // SAFETY: the context is current as long as the program runs.
        unsafe {
            let texture = gl.create_texture()?;
            gl.bind_texture(glow::TEXTURE_2D, Some(texture));
            gl.tex_image_2d(
                glow::TEXTURE_2D,
                0,
                glow::RGBA8 as i32,
                size[0] as i32,
                size[1] as i32,
                0,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelUnpackData::Slice(None),
            );
            for k in [glow::TEXTURE_MIN_FILTER, glow::TEXTURE_MAG_FILTER] {
                gl.tex_parameter_i32(glow::TEXTURE_2D, k, glow::NEAREST as i32);
            }
            let buffer = gl.create_framebuffer()?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(buffer));
            gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::COLOR_ATTACHMENT0, glow::TEXTURE_2D, Some(texture), 0);
            Ok(Self { buffer, texture, size })
        }
    }

    fn clear(&self, gl: &glow::Context) {
        // SAFETY: as above.
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.buffer));
            gl.disable(glow::SCISSOR_TEST);
            gl.viewport(0, 0, self.size[0] as i32, self.size[1] as i32);
            gl.clear_color(0.0, 0.0, 0.0, 1.0);
            gl.clear(glow::COLOR_BUFFER_BIT);
        }
    }

    fn drop(self, gl: &glow::Context) {
        // SAFETY: both were made in `new`.
        unsafe {
            gl.delete_framebuffer(self.buffer);
            gl.delete_texture(self.texture);
        }
    }

    /// Red, green and blue, from the top.
    fn read(&self, gl: &glow::Context) -> Vec<u8> {
        let (w, h) = (self.size[0] as usize, self.size[1] as usize);
        let mut data = vec![0; 4 * w * h];
        // SAFETY: the vector has room for all points.
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.buffer));
            gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
            gl.read_pixels(0, 0, w as i32, h as i32, glow::RGBA, glow::UNSIGNED_BYTE, glow::PixelPackData::Slice(Some(&mut data)));
        }
        data.chunks_exact(4 * w).rev().flat_map(|row| row.as_chunks::<4>().0.iter().flat_map(|p| [p[0], p[1], p[2]])).collect()
    }
}

fn store(path: &str, size: [u32; 2], rgb: &[u8]) -> Try<()> {
    let file = std::fs::File::create(path).map_err(|e| format!("{path}: {e}"))?;
    let mut e = png::Encoder::new(std::io::BufWriter::new(file), size[0], size[1]);
    e.set_color(png::ColorType::Rgb);
    e.set_depth(png::BitDepth::Eight);
    e.set_compression(png::Compression::Fast);
    e.write_header().and_then(|mut w| w.write_image_data(rgb)).map_err(told)
}

struct Host<'a>(&'a mut Painter);

impl Register for Host<'_> {
    fn register(&mut self, t: glow::Texture) -> TextureId {
        self.0.register_native_texture(t)
    }
}

/// `--still out.png 1600x1000 "ex ey ez tx ty tz opening" apart cut night x`
pub fn still(args: &[String]) -> Try<()> {
    let n = |i: usize, d: f32| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(d);
    let size: Vec<u32> = args[1].split('x').filter_map(|v| v.parse().ok()).collect();
    let e: Vec<f32> = args[2].split_whitespace().filter_map(|v| v.parse().ok()).collect();
    let card = Card::new()?;
    let mut painter = Painter::new(card.gl.clone(), "", None, true).map_err(told)?;
    let mut stage = Stage::new();
    let mut gpu = Gpu::new(card.gl.clone(), &stage.machine.meshes)?;
    gpu.finer = 2.0;
    let eye = Eye { at: vec3(e[0], e[1], e[2]), to: vec3(e[3], e[4], e[5]), open: e[6].to_radians() };
    let x = n(6, 0.0);
    let ball = vec3(0.32, 1.1, 0.34);
    let pose = Pose { x, belt: x, apart: n(3, 0.0), ball, aim: Some((0.30, 0.03)), fan: 0.3, only: None };
    let mut show = Show { ball: Some((ball, Quat::from_rotation_x(0.6))), cut: n(4, 0.0), night: n(5, 0.0), ..Show::default() };
    let kick = keeperwright_engine::shot::Kick::at(0.33, 0.33, 14.0, [0.0, 25.0], [-0.2, 2.0, 0.1], 4).ok_or("no kick")?;
    let rig = keeperwright_engine::shot::Rig::new(&keeperwright_engine::design::Design::default());
    let r = rig.play(&kick, true);
    if n(3, 0.0) == 0.0 {
        let g: Vec<_> = r.guesses.iter().filter(|g| g.taken < 0.075).collect();
        let last = g.len();
        for (i, g) in g.iter().enumerate().skip(2) {
            show.rays.push(crate::stage::Ray::new(&g.flight, g.cast.sigma, if i + 1 == last { 1.0 } else { 0.16 }));
        }
        let at = g.last().map(|g| crate::stage::v(g.flight.p)).unwrap_or(ball);
        show.ball = Some((at, Quat::from_rotation_x(0.6)));
        show.trail = g.iter().map(|g| crate::stage::v(g.flight.p)).collect();
    }
    stage.build(&pose, &show, &eye);
    println!("{} parts, {} glow corners, {} net threads, {}", stage.machine.parts.len(), stage.scene.glow.len(), stage.net.threads(), gpu.card);
    let id = gpu.draw(&stage.scene, &eye, [size[0], size[1]], &mut Host(&mut painter))?;
    let tex = painter.texture(id).ok_or("no picture")?;
    let full = [size[0] * 2, size[1] * 2];
    // SAFETY: only reads a picture that was just drawn.
    let rgb = unsafe {
        let buffer = card.gl.create_framebuffer()?;
        card.gl.bind_framebuffer(glow::FRAMEBUFFER, Some(buffer));
        card.gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::COLOR_ATTACHMENT0, glow::TEXTURE_2D, Some(tex), 0);
        Canvas { buffer, texture: tex, size: full }.read(&card.gl)
    };
    store(&args[0], size_of(&size), &halve(&rgb, full))
}

fn size_of(s: &[u32]) -> [u32; 2] {
    [s[0], s[1]]
}

/// Four points become one.
fn halve(rgb: &[u8], size: [u32; 2]) -> Vec<u8> {
    let (w, h) = (size[0] as usize, size[1] as usize);
    let mut out = Vec::with_capacity(w * h * 3 / 4);
    for y in 0..h / 2 {
        for x in 0..w / 2 {
            for c in 0..3 {
                let at = |i: usize, j: usize| u32::from(rgb[3 * ((2 * y + j) * w + 2 * x + i) + c]);
                out.push(((at(0, 0) + at(1, 0) + at(0, 1) + at(1, 1) + 2) / 4) as u8);
            }
        }
    }
    out
}
/// Something on the screen with a name.
struct Named {
    name: String,
    rect: Rect,
    acts: bool,
}

struct Play {
    ctx: Context,
    desk: Desk,
    painter: Painter,
    canvas: Canvas,
    card: Card,
    events: Vec<Event>,
    time: f64,
    held: Modifiers,
    names: Vec<Named>,
    /// Everything that is written on the screen now.
    words: Vec<String>,
    slowest: f64,
    /// Seconds between two pictures
    step: f64,
    /// Points for one unit, for films in high resolution
    zoom: f32,
    film: Option<std::process::Child>,
    mouse: Pos2,
    /// Draws the mouse, for films
    pointer: bool,
}

/// Collects the texts of a drawing that lie within the part that is shown.
fn words_of(shape: &egui::Shape, clip: Rect, out: &mut Vec<String>) {
    match shape {
        egui::Shape::Vec(all) => all.iter().for_each(|s| words_of(s, clip, out)),
        egui::Shape::Text(t) if clip.intersects(t.visual_bounding_rect()) => out.push(t.galley.text().to_string()),
        _ => {}
    }
}

impl Play {
    fn new(size: [u32; 2]) -> Try<Self> {
        let card = Card::new()?;
        let painter = Painter::new(card.gl.clone(), "", None, true).map_err(told)?;
        let ctx = Context::default();
        ctx.enable_accesskit();
        kit::install(&ctx);
        let desk = Desk::new(&ctx, Some(card.gl.clone()));
        if let Err(e) = &desk.gpu {
            return Err(e.clone());
        }
        let canvas = Canvas::new(&card.gl, size)?;
        Ok(Self {
            ctx,
            desk,
            painter,
            canvas,
            card,
            events: Vec::new(),
            time: 0.0,
            held: Modifiers::NONE,
            names: Vec::new(),
            words: Vec::new(),
            slowest: 0.0,
            step: 1.0 / 60.0,
            zoom: 1.0,
            film: None,
            mouse: pos2(700.0, 500.0),
            pointer: false,
        })
    }

    fn frame(&mut self) {
        self.time += self.step;
        let size = vec2(self.canvas.size[0] as f32, self.canvas.size[1] as f32) / self.zoom;
        self.ctx.set_pixels_per_point(self.zoom);
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)),
            time: Some(self.time),
            predicted_dt: self.step as f32,
            focused: true,
            max_texture_side: Some(self.painter.max_texture_side()),
            events: std::mem::take(&mut self.events),
            ..RawInput::default()
        };
        self.canvas.clear(&self.card.gl);
        let begun = Instant::now();
        let (desk, painter, pointer) = (&mut self.desk, &mut self.painter, self.pointer.then_some(self.mouse));
        let mut out = self.ctx.run_ui(input, |ui| {
            desk.tick(ui.ctx());
            desk.show(ui, &mut Host(painter));
            if let Some(m) = pointer {
                let at = |x: f32, y: f32| m + 1.35 * vec2(x, y);
                let line = egui::Stroke::new(1.5, egui::Color32::BLACK);
                let p = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Debug, egui::Id::unique("pointer")));
                for part in [
                    vec![at(0.0, 0.0), at(0.0, 16.0), at(3.7, 12.6)],
                    vec![at(0.0, 0.0), at(3.7, 12.6), at(11.3, 11.3)],
                    vec![at(3.0, 11.0), at(6.5, 19.0), at(9.2, 17.9), at(6.0, 10.2)],
                ] {
                    p.add(egui::Shape::convex_polygon(part, egui::Color32::WHITE, egui::Stroke::NONE));
                }
                p.add(egui::Shape::closed_line(
                    vec![at(0.0, 0.0), at(0.0, 16.0), at(3.7, 12.6), at(6.5, 19.0), at(9.2, 17.9), at(6.4, 11.7), at(11.3, 11.3)],
                    line,
                ));
            }
        });
        self.slowest = self.slowest.max(begun.elapsed().as_secs_f64());
        if let Some(u) = out.platform_output.accesskit_update {
            self.names = u
                .nodes
                .iter()
                .filter_map(|(_, n)| {
                    let b = n.bounds()?;
                    let name = n.label().or(n.value())?.to_string();
                    let rect = Rect::from_min_max(pos2(b.x0 as f32, b.y0 as f32), pos2(b.x1 as f32, b.y1 as f32));
                    Some(Named { name, rect, acts: n.supports_action(egui::accesskit::Action::Click) })
                })
                .collect();
        }
        self.words.clear();
        out.shapes.iter().for_each(|s| words_of(&s.shape, s.clip_rect, &mut self.words));
        let shapes = self.ctx.tessellate(out.shapes, out.pixels_per_point);
        self.canvas.clear(&self.card.gl);
        self.painter.paint_and_update_textures(self.canvas.size, out.pixels_per_point, &shapes, &mut out.textures_delta);
        if let Some(pipe) = self.film.as_mut().and_then(|f| f.stdin.as_mut()) {
            // A broken pipe shows up at the end, when ffmpeg reports
            let _ = pipe.write_all(&self.canvas.read(&self.card.gl));
        }
    }

    fn event(&mut self, e: Event) {
        if let Event::PointerMoved(p) = e {
            self.mouse = p;
        }
        self.events.push(e);
        self.frame();
    }

    fn button(&mut self, pos: Pos2, button: PointerButton, pressed: bool) {
        self.event(Event::PointerButton { pos, button, pressed, modifiers: self.held });
    }

    fn click(&mut self, p: Pos2, b: PointerButton) {
        self.event(Event::PointerMoved(p));
        self.button(p, b, true);
        self.button(p, b, false);
        self.frame();
    }

    fn drag(&mut self, a: Pos2, b: Pos2, button: PointerButton) {
        self.event(Event::PointerMoved(a));
        self.button(a, button, true);
        for i in 1..=12 {
            self.event(Event::PointerMoved(a + (b - a) * (i as f32 / 12.0)));
        }
        self.button(b, button, false);
        self.frame();
    }

    fn wait(&mut self) -> Try<()> {
        let begun = Instant::now();
        loop {
            self.frame();
            if self.desk.resting() {
                break;
            }
            if begun.elapsed() > Duration::from_secs(300) {
                return Err("it did not get ready in five minutes".into());
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        self.frame();
        self.frame();
        Ok(())
    }

    /// From now on every frame goes into ffmpeg, whose path is in KEEPERWRIGHT_FFMPEG.
    fn record(&mut self, out: &str) -> Try<()> {
        let program = std::env::var("KEEPERWRIGHT_FFMPEG").map_err(|_| "KEEPERWRIGHT_FFMPEG is not set")?;
        let size = format!("{}x{}", self.canvas.size[0], self.canvas.size[1]);
        let fps = format!("{:.0}", 1.0 / self.step);
        let child = std::process::Command::new(program)
            .args(["-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", &size, "-r", &fps, "-i", "-"])
            .args(["-c:v", "libx264", "-preset", "veryfast", "-crf", "12", "-pix_fmt", "yuv420p", out])
            .stdin(std::process::Stdio::piped())
            .spawn()
            .map_err(told)?;
        self.film = Some(child);
        Ok(())
    }

    fn cut(&mut self) -> Try<()> {
        let mut child = self.film.take().ok_or("nothing is being recorded")?;
        drop(child.stdin.take());
        if child.wait().map_err(told)?.success() { Ok(()) } else { Err("ffmpeg failed".into()) }
    }

    /// Frames in which commands go softly from one number to another: orbit 0 1.2, apart 0 1
    fn run(&mut self, frames: usize, moves: &str) -> Try<()> {
        let moves: Vec<(String, f64, f64)> = moves
            .split(',')
            .filter(|m| !m.trim().is_empty())
            .map(|m| {
                let v: Vec<&str> = m.split_whitespace().collect();
                let f = |i: usize| v.get(i).and_then(|x| x.parse::<f64>().ok()).ok_or(format!("{m}: a move is a name and two numbers"));
                Ok((v[0].to_owned(), f(1)?, f(2)?))
            })
            .collect::<Try<_>>()?;
        for i in 0..frames {
            let begun = Instant::now();
            let k = i as f64 / frames.max(2) as f64;
            let s = k * k * (3.0 - 2.0 * k);
            for (name, a, b) in &moves {
                self.desk.command(&format!("{name} {}", a + (b - a) * s))?;
            }
            self.frame();
            // What is computed in the background takes as long in the film as in reality.
            if !self.desk.resting() {
                std::thread::sleep(Duration::from_secs_f64(self.step).saturating_sub(begun.elapsed()));
            }
        }
        Ok(())
    }

    fn command(&mut self, line: &str) -> Try<()> {
        let (name, rest) = line.split_once(char::is_whitespace).unwrap_or((line, ""));
        let rest = rest.trim();
        let n: Vec<f32> = rest.split_whitespace().map_while(|w| w.parse().ok()).collect();
        let at = |i: usize| match n.get(2 * i..2 * i + 2) {
            Some(p) => Ok(pos2(p[0], p[1])),
            None => Err(format!("{name} needs a place: {name} 700 300")),
        };
        match name {
            "size" => {
                let s: Vec<u32> = rest.split(['x', ' ']).filter_map(|w| w.parse().ok()).collect();
                let [w, h] = s[..] else { return Err("a size looks like 1440x810".into()) };
                std::mem::replace(&mut self.canvas, Canvas::new(&self.card.gl, [w, h])?).drop(&self.card.gl);
                self.frame();
            }
            "zoom" => self.zoom = n.first().copied().unwrap_or(1.0),
            "fps" => self.step = 1.0 / f64::from(*n.first().ok_or("how many?")?),
            "finer" => {
                if let Ok(g) = &mut self.desk.gpu {
                    g.finer = *n.first().ok_or("how much?")?;
                }
            }
            "do" => {
                self.desk.command(rest)?;
                self.frame();
            }
            // Waiting is not part of a film
            "wait" => {
                let film = self.film.take();
                let done = self.wait();
                self.film = film;
                done?;
            }
            "frames" => (0..n.first().map_or(1, |n| *n as usize)).for_each(|_| self.frame()),
            "rec" => self.record(rest)?,
            "cut" => self.cut()?,
            // run 120 orbit 0 1.2, apart 0 1
            "run" => {
                let (count, moves) = rest.split_once(' ').unwrap_or((rest, ""));
                self.run(count.parse().map_err(|_| "how many frames?")?, moves)?;
            }
            // Moves the mouse there in so many frames: glide 700 300 20
            "glide" => {
                let (from, to) = (self.mouse, at(0)?);
                let count = n.get(2).map_or(20, |n| *n as usize).max(1);
                for i in 1..=count {
                    let k = i as f32 / count as f32;
                    self.event(Event::PointerMoved(from + (to - from) * (k * k * (3.0 - 2.0 * k))));
                }
            }
            "pointer" => self.pointer = n.first().is_some_and(|n| *n > 0.5),
            "press" => {
                let r = self
                    .names
                    .iter()
                    .filter(|x| x.acts)
                    .find(|x| x.name == rest)
                    .or(self.names.iter().filter(|x| x.acts).find(|x| x.name.starts_with(rest)))
                    .map(|x| x.rect)
                    .ok_or_else(|| {
                        let all: Vec<&str> = self.names.iter().filter(|n| n.acts).map(|n| n.name.as_str()).collect();
                        format!("nothing to press is called {rest:?}. There are: {}", all.join(" | "))
                    })?;
                if self.pointer {
                    let from = self.mouse;
                    for i in 1..=18 {
                        let k = i as f32 / 18.0;
                        self.event(Event::PointerMoved(from + (r.center() - from) * (k * k * (3.0 - 2.0 * k))));
                    }
                }
                self.click(r.center(), PointerButton::Primary);
            }
            "click" => self.click(at(0)?, PointerButton::Primary),
            "move" => {
                self.event(Event::PointerMoved(at(0)?));
                self.frame();
            }
            "down" => {
                self.event(Event::PointerMoved(at(0)?));
                self.button(at(0)?, PointerButton::Primary, true);
            }
            "up" => self.button(at(0)?, PointerButton::Primary, false),
            "drag" => self.drag(at(0)?, at(1)?, PointerButton::Primary),
            "key" => {
                let key = Key::from_name(rest).ok_or_else(|| format!("there is no key {rest:?}"))?;
                for pressed in [true, false] {
                    self.event(Event::Key { key, physical_key: None, pressed, repeat: false, modifiers: Modifiers::NONE });
                }
            }
            "expect" => {
                self.frame();
                if !self.words.iter().any(|w| w.contains(rest)) {
                    return Err(format!("nothing on the screen says {rest:?}. It says: {}", self.words.join(" | ")));
                }
            }
            "names" => self.names.iter().for_each(|n| println!("{:?} {} {}", n.rect, if n.acts { "*" } else { " " }, n.name)),
            "speed" => {
                let begun = Instant::now();
                (0..120).for_each(|_| self.frame());
                // SAFETY: waits for the card, as the screen would.
                unsafe { self.card.gl.finish() };
                println!("{:.1} ms for a frame of {:?}", begun.elapsed().as_secs_f64() * 1e3 / 120.0, self.canvas.size);
            }
            "shot" => store(rest, self.canvas.size, &self.canvas.read(&self.card.gl))?,
            _ => return Err(format!("a script cannot {name:?}")),
        }
        Ok(())
    }
}

pub fn script(file: &str) -> Try<()> {
    let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
    let mut p = Play::new([1440, 860])?;
    let begun = Instant::now();
    for (i, line) in text.lines().enumerate() {
        let line = line.trim();
        if !line.is_empty() && !line.starts_with('#') {
            p.command(line).map_err(|e| format!("line {}, {line}: {e}", i + 1))?;
        }
    }
    println!("{file}: {:.1} s, slowest frame {:.0} ms", begun.elapsed().as_secs_f64(), 1e3 * p.slowest);
    Ok(())
}
