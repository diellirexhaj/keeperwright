//! Colours, type and the few controls of the window. One colour for each station of the race, everywhere the same.

use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, Response, Role, Sense, Stroke, StrokeKind, Ui, WidgetInfo, pos2, vec2};

pub const fn rgb(h: u32) -> Color32 {
    Color32::from_rgb((h >> 16) as u8, (h >> 8) as u8, h as u8)
}

pub const BACK: Color32 = rgb(0x0a0c0d);
pub const PANEL: Color32 = rgb(0x111517);
pub const RAISED: Color32 = rgb(0x1a2023);
pub const LINE: Color32 = rgb(0x283034);
pub const GRID: Color32 = rgb(0x1b2124);
pub const TEXT: Color32 = rgb(0xdfe4e2);
pub const DIM: Color32 = rgb(0x96a19e);
pub const FAINT: Color32 = rgb(0x66716f);

pub const CAMERA: Color32 = rgb(0x4fa8ff);
pub const PREDICT: Color32 = rgb(0xa983ff);
pub const CHIP: Color32 = rgb(0xffd23f);
pub const MOTOR: Color32 = rgb(0xff7a33);
pub const MOVE: Color32 = rgb(0x45d68a);
pub const BALL: Color32 = rgb(0xf4f4ee);
pub const BAD: Color32 = rgb(0xff5a52);
/// Shots that no controller could have saved
pub const NEVER: Color32 = rgb(0x4b5558);

pub fn mono(s: f32) -> FontId {
    FontId::monospace(s)
}
pub fn sans(s: f32) -> FontId {
    FontId::proportional(s)
}

pub fn install(ctx: &egui::Context) {
    ctx.set_theme(egui::Theme::Dark);
    ctx.all_styles_mut(|s| {
        s.visuals.panel_fill = BACK;
        s.visuals.window_fill = PANEL;
        s.visuals.override_text_color = Some(TEXT);
        s.visuals.extreme_bg_color = PANEL;
        s.interaction.selectable_labels = false;
    });
}

pub fn fade(c: Color32, k: f32) -> Color32 {
    Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), (255.0 * k.clamp(0.0, 1.0)) as u8)
}

pub fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let f = |a: u8, b: u8| (f32::from(a) + (f32::from(b) - f32::from(a)) * t.clamp(0.0, 1.0)).round() as u8;
    Color32::from_rgb(f(a.r(), b.r()), f(a.g(), b.g()), f(a.b(), b.b()))
}

pub fn text(ui: &Ui, at: Pos2, align: Align2, s: impl ToString, font: FontId, c: Color32) -> Rect {
    ui.painter().text(at, align, s, font, c)
}

pub fn left(ui: &Ui, x: f32, y: f32, s: impl ToString, size: f32, c: Color32) -> Rect {
    text(ui, pos2(x, y), Align2::LEFT_CENTER, s, sans(size), c)
}

pub fn number(ui: &Ui, x: f32, y: f32, s: impl ToString, size: f32, c: Color32) -> Rect {
    text(ui, pos2(x, y), Align2::RIGHT_CENTER, s, mono(size), c)
}

/// Text over several lines. Gives the height.
pub fn wrapped(ui: &Ui, at: Pos2, width: f32, s: &str, size: f32, c: Color32) -> f32 {
    let g = ui.painter().layout(s.to_owned(), sans(size), c, width);
    let h = g.size().y;
    ui.painter().galley(at, g, c);
    h
}

/// A docked panel with a title. Gives the space inside.
pub fn panel(ui: &Ui, r: Rect, title: &str) -> Rect {
    let p = ui.painter();
    p.rect_filled(r, CornerRadius::ZERO, PANEL);
    p.rect_stroke(r, CornerRadius::ZERO, Stroke::new(1.0, LINE), StrokeKind::Inside);
    if title.is_empty() {
        return r.shrink(10.0);
    }
    left(ui, r.left() + 10.0, r.top() + 14.0, title, 12.5, DIM);
    Rect::from_min_max(pos2(r.left() + 10.0, r.top() + 28.0), r.max - vec2(10.0, 8.0))
}

fn named(r: &Response, kind: Role, name: &str) {
    let name = name.to_owned();
    r.widget_info(move || WidgetInfo::labeled(kind, true, name.clone()));
}

fn focus(ui: &Ui, r: &Response) {
    if r.has_focus() {
        ui.painter().rect_stroke(r.rect.expand(2.0), CornerRadius::same(4), Stroke::new(1.5, CAMERA), StrokeKind::Outside);
    }
}

pub fn button(ui: &Ui, r: Rect, name: &str, main: bool, tip: &str) -> bool {
    let e = ui.interact(r, ui.scope_id().with(("button", name)), Sense::click());
    let (fill, ink) = if main {
        (mix(MOTOR, Color32::WHITE, if e.hovered() { 0.18 } else { 0.0 }), rgb(0x1a0b02))
    } else {
        (if e.hovered() { rgb(0x2a3337) } else { RAISED }, TEXT)
    };
    let p = ui.painter();
    p.rect_filled(r, CornerRadius::same(3), fill);
    if !main {
        p.rect_stroke(r, CornerRadius::same(3), Stroke::new(1.0, LINE), StrokeKind::Inside);
    }
    let size = if r.height() > 36.0 { 17.0 } else { 13.5 };
    text(ui, r.center(), Align2::CENTER_CENTER, name, sans(size), ink);
    named(&e, Role::Button, name);
    focus(ui, &e);
    let hit = e.clicked();
    if !tip.is_empty() {
        e.on_hover_text(tip);
    }
    hit
}

/// One of several choices.
pub fn choice(ui: &Ui, r: Rect, name: &str, on: bool, c: Color32, tip: &str) -> bool {
    let e = ui.interact(r, ui.scope_id().with(("choice", name, r.min.x as i32, r.min.y as i32)), Sense::click());
    let p = ui.painter();
    p.rect_filled(
        r,
        CornerRadius::same(2),
        if on {
            mix(PANEL, c, 0.24)
        } else if e.hovered() {
            RAISED
        } else {
            PANEL
        },
    );
    p.rect_stroke(r, CornerRadius::same(2), Stroke::new(1.0, if on { c } else { LINE }), StrokeKind::Inside);
    text(ui, r.center(), Align2::CENTER_CENTER, name, sans(12.5), if on { TEXT } else { DIM });
    let label = name.to_owned();
    e.widget_info(move || WidgetInfo::selected(Role::RadioButton, true, on, label.clone()));
    focus(ui, &e);
    let hit = e.clicked();
    if !tip.is_empty() {
        e.on_hover_text(tip);
    }
    hit
}

/// Label on the left, value on the right, bar below. Gives true when it was moved.
pub fn slider(ui: &Ui, r: Rect, name: &str, v: &mut f64, lo: f64, hi: f64, show: impl Fn(f64) -> String, tip: &str) -> bool {
    let e = ui.interact(r, ui.scope_id().with(("slider", name)), Sense::click_and_drag());
    let before = *v;
    let (a, b) = (r.left(), r.right());
    if let Some(p) = e.interact_pointer_pos().filter(|_| e.dragged() || e.clicked()) {
        *v = lo + (hi - lo) * f64::from(((p.x - a) / (b - a)).clamp(0.0, 1.0));
    }
    if e.has_focus() {
        let step = (hi - lo) / 50.0;
        ui.input(|i| {
            if i.key_pressed(egui::Key::ArrowRight) {
                *v = (*v + step).min(hi);
            }
            if i.key_pressed(egui::Key::ArrowLeft) {
                *v = (*v - step).max(lo);
            }
        });
    }
    let y = r.bottom() - 7.0;
    let x = a + (b - a) * ((*v - lo) / (hi - lo)) as f32;
    let p = ui.painter();
    left(ui, a, r.top() + 8.0, name, 12.5, if e.hovered() { TEXT } else { DIM });
    number(ui, b, r.top() + 8.0, show(*v), 12.5, TEXT);
    p.rect_filled(Rect::from_min_max(pos2(a, y - 1.5), pos2(b, y + 1.5)), CornerRadius::same(1), LINE);
    p.rect_filled(Rect::from_min_max(pos2(a, y - 1.5), pos2(x, y + 1.5)), CornerRadius::same(1), DIM);
    p.rect_filled(Rect::from_center_size(pos2(x, y), vec2(6.0, 12.0)), CornerRadius::same(1), TEXT);
    let (label, value) = (name.to_owned(), *v);
    e.widget_info(move || WidgetInfo::slider(true, value, label.clone()));
    focus(ui, &e);
    if !tip.is_empty() {
        e.on_hover_text(tip);
    }
    (*v - before).abs() > 1e-12
}

/// Parts of a width next to each other, with a gap.
pub fn split<const N: usize>(r: Rect, gap: f32) -> [Rect; N] {
    let w = (r.width() - gap * (N as f32 - 1.0)) / N as f32;
    std::array::from_fn(|i| Rect::from_min_size(pos2(r.left() + (w + gap) * i as f32, r.top()), vec2(w, r.height())))
}
