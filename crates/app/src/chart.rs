//! Charts for the panels: axes with round numbers, lines, bands and a moment in time.

use crate::kit::*;
use eframe::egui::{Align2, Color32, CornerRadius, Mesh, Pos2, Rect, Shape, Stroke, Ui, pos2, vec2};

pub struct Chart<'a> {
    ui: &'a Ui,
    pub area: Rect,
    x: [f64; 2],
    y: [f64; 2],
}

fn ticks(a: f64, b: f64, n: usize) -> Vec<f64> {
    let s = (b - a) / n.max(1) as f64;
    if !(s.is_finite() && s > 0.0) {
        return vec![];
    }
    let p = 10f64.powf(s.log10().floor());
    let m = [1.0, 2.0, 5.0, 10.0].into_iter().find(|k| k * p >= s * 0.999_999).unwrap_or(10.0) * p;
    ((a / m - 1e-9).ceil() as i64..).map(|i| i as f64 * m).take_while(|v| *v <= b + 1e-9 * m).collect()
}

fn short(v: f64) -> String {
    let s = if v == 0.0 || v.abs() >= 10.0 {
        format!("{v:.0}")
    } else if v.abs() >= 1.0 {
        format!("{v:.1}")
    } else {
        format!("{v:.2}")
    };
    let s = if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_owned() } else { s };
    s.replace('-', "−")
}

impl<'a> Chart<'a> {
    pub fn new(ui: &'a Ui, r: Rect, x: [f64; 2], y: [f64; 2]) -> Self {
        let area = Rect::from_min_max(r.min + vec2(36.0, 4.0), r.max - vec2(4.0, 18.0));
        let c = Self { ui, area, x, y };
        let p = ui.painter();
        for t in ticks(y[0], y[1], (area.height() / 28.0) as usize) {
            let q = c.at(x[0], t).y;
            p.hline(area.x_range(), q, Stroke::new(1.0, if t == 0.0 { LINE } else { GRID }));
            text(ui, pos2(area.left() - 5.0, q), Align2::RIGHT_CENTER, short(t), mono(10.5), FAINT);
        }
        for t in ticks(x[0], x[1], (area.width() / 70.0) as usize) {
            let q = c.at(t, y[0]).x;
            p.vline(q, area.y_range(), Stroke::new(1.0, GRID));
            text(ui, pos2(q, area.bottom() + 9.0), Align2::CENTER_CENTER, short(t), mono(10.5), FAINT);
        }
        c
    }

    pub fn at(&self, x: f64, y: f64) -> Pos2 {
        let k = |v: f64, r: [f64; 2]| ((v - r[0]) / (r[1] - r[0])).clamp(-0.02, 1.02) as f32;
        pos2(self.area.left() + self.area.width() * k(x, self.x), self.area.bottom() - self.area.height() * k(y, self.y))
    }

    pub fn line(&self, p: impl IntoIterator<Item = (f64, f64)>, c: Color32, w: f32) {
        let p: Vec<Pos2> = p.into_iter().map(|(x, y)| self.at(x, y)).collect();
        if p.len() > 1 {
            self.ui.painter().with_clip_rect(self.area.expand(1.0)).add(Shape::line(p, Stroke::new(w, c)));
        }
    }

    /// The area between two lines: x, low, high.
    pub fn band(&self, p: &[(f64, f64, f64)], c: Color32) {
        let mut m = Mesh::default();
        for (x, a, b) in p {
            m.colored_vertex(self.at(*x, *a), c);
            m.colored_vertex(self.at(*x, *b), c);
        }
        for i in 0..p.len().saturating_sub(1) as u32 {
            m.add_triangle(2 * i, 2 * i + 1, 2 * i + 2);
            m.add_triangle(2 * i + 1, 2 * i + 2, 2 * i + 3);
        }
        self.ui.painter().with_clip_rect(self.area).add(Shape::mesh(m));
    }

    pub fn bar(&self, x0: f64, x1: f64, y0: f64, y1: f64, c: Color32) {
        self.ui.painter().rect_filled(Rect::from_two_pos(self.at(x0, y0), self.at(x1, y1)).shrink2(vec2(0.75, 0.0)), CornerRadius::ZERO, c);
    }

    pub fn moment(&self, x: f64, c: Color32) {
        self.ui.painter().vline(self.at(x, self.y[0]).x, self.area.y_range(), Stroke::new(1.0, c));
    }

    pub fn dot(&self, x: f64, y: f64, c: Color32) {
        self.ui.painter().circle_filled(self.at(x, y), 3.0, c);
    }

    /// Place of the mouse in the numbers of the chart.
    pub fn mouse(&self) -> Option<(f64, f64)> {
        let p = self.ui.input(|i| i.pointer.hover_pos()).filter(|p| self.area.contains(*p))?;
        let k = |v: f32, r: [f64; 2]| r[0] + (r[1] - r[0]) * f64::from(v);
        Some((k((p.x - self.area.left()) / self.area.width(), self.x), k((self.area.bottom() - p.y) / self.area.height(), self.y)))
    }
}

/// Names of the lines, from the right end to the left.
pub fn legend(ui: &Ui, r: Rect, items: &[(&str, Color32)]) {
    let mut x = r.right() - 10.0;
    for (name, c) in items.iter().rev() {
        let t = text(ui, pos2(x, r.top() + 14.0), Align2::RIGHT_CENTER, name, sans(11.5), DIM);
        ui.painter().rect_filled(Rect::from_center_size(pos2(t.left() - 9.0, r.top() + 14.0), vec2(10.0, 3.0)), CornerRadius::ZERO, *c);
        x = t.left() - 26.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_are_round_and_short() {
        assert_eq!(ticks(0.0, 10.0, 4), [0.0, 5.0, 10.0]);
        assert_eq!([0.0, 20.0, 0.5, -0.05, 1.5, 100.0].map(short), ["0", "20", "0.5", "−0.05", "1.5", "100"]);
    }
}
