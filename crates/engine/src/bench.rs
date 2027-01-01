//! Save rates over many shots, and tuning that never sees the shots of the test.

use crate::design::Design;
use crate::rng::Rng;
use crate::shot::{Kick, Outcome, Rig};
use rayon::prelude::*;

pub const SLOW: f64 = 4.0;
pub const FAST: f64 = 30.0;
/// Speed classes of 2 m/s.
pub const BINS: usize = 13;
/// Places: columns and rows of the goal.
pub const COLS: usize = 9;
pub const ROWS: usize = 5;

/// Shots for tuning and shots for the test never overlap.
pub const TUNING: u64 = 1_000_000;
pub const TEST: u64 = 900_000_000;

#[derive(Clone, Copy, Debug)]
pub struct Line {
    pub speed: f64,
    pub x: f64,
    pub z: f64,
    pub outcome: Outcome,
    /// Seconds between being there and the ball.
    pub spare: Option<f64>,
}

#[derive(Clone, Debug, Default)]
pub struct Report {
    pub lines: Vec<Line>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Tally {
    pub n: usize,
    pub saved: usize,
    pub impossible: usize,
    pub late: usize,
    pub wrong: usize,
}

impl Tally {
    fn count(&mut self, o: Outcome) {
        self.n += 1;
        *match o {
            Outcome::Saved => &mut self.saved,
            Outcome::Impossible => &mut self.impossible,
            Outcome::Late => &mut self.late,
            Outcome::Wrong => &mut self.wrong,
        } += 1;
    }

    pub fn rate(&self) -> f64 {
        self.saved as f64 / self.n.max(1) as f64
    }

    /// Share of the shots that this machine could have reached at all.
    pub fn of_possible(&self) -> f64 {
        self.saved as f64 / (self.n - self.impossible).max(1) as f64
    }

    /// Half of the 95 % range of the rate (Wilson).
    pub fn margin(&self) -> f64 {
        let (n, p, z) = (self.n.max(1) as f64, self.rate(), 1.96);
        z / (1.0 + z * z / n) * (p * (1.0 - p) / n + z * z / (4.0 * n * n)).sqrt()
    }
}

impl Report {
    pub fn run(design: &Design, first: u64, n: usize) -> Self {
        let rig = Rig::new(design);
        let lines = (0..n as u64)
            .into_par_iter()
            .map(|i| {
                let kick = Kick::random(first + i, SLOW, FAST);
                let r = rig.play(&kick, false);
                Line { speed: kick.speed(), x: r.x, z: r.z, outcome: r.outcome, spare: r.moments.there.map(|t| r.moments.ball - t) }
            })
            .collect();
        Self { lines }
    }

    pub fn tally(&self, keep: impl Fn(&Line) -> bool) -> Tally {
        let mut t = Tally::default();
        self.lines.iter().filter(|l| keep(l)).for_each(|l| t.count(l.outcome));
        t
    }

    pub fn total(&self) -> Tally {
        self.tally(|_| true)
    }

    pub fn by_speed(&self) -> [Tally; BINS] {
        let mut all = [Tally::default(); BINS];
        for l in &self.lines {
            all[(((l.speed - SLOW) / (FAST - SLOW) * BINS as f64) as usize).min(BINS - 1)].count(l.outcome);
        }
        all
    }

    pub fn by_place(&self, slow: f64, fast: f64) -> [[Tally; COLS]; ROWS] {
        let mut all = [[Tally::default(); COLS]; ROWS];
        for l in self.lines.iter().filter(|l| (slow..fast).contains(&l.speed)) {
            let c = ((l.x + 0.45) / 0.9 * COLS as f64).clamp(0.0, COLS as f64 - 1.0) as usize;
            let r = ((l.z - 0.05) / 0.5 * ROWS as f64).clamp(0.0, ROWS as f64 - 1.0) as usize;
            all[r][c].count(l.outcome);
        }
        all
    }
}

/// One try of the tuning.
#[derive(Clone, Debug)]
pub struct Trial {
    pub design: Design,
    pub rate: f64,
    pub best: f64,
    pub kept: bool,
}

/// Changes the settings a little, keeps what saves more of the same tuning shots.
pub struct Tuner {
    pub best: Design,
    pub rate: f64,
    pub shots: usize,
    rng: Rng,
    step: f64,
}

impl Tuner {
    pub fn new(start: &Design, shots: usize, seed: u64) -> Self {
        Self { best: start.clone(), rate: Report::run(start, TUNING, shots).total().rate(), shots, rng: Rng::new(seed), step: 0.35 }
    }

    pub fn turn(&mut self) -> Trial {
        let mut d = self.best.clone();
        let mut nudge = |v: &mut f64, lo: f64, hi: f64| *v = (*v * (self.step * self.rng.normal()).exp()).clamp(lo, hi);
        nudge(&mut d.gains[0], 10.0, 120.0);
        nudge(&mut d.gains[1], 20.0, 260.0);
        nudge(&mut d.push, 0.3, 0.9);
        nudge(&mut d.sure, 0.02, 0.5);
        nudge(&mut d.drift, 0.05, 2.0);
        let rate = Report::run(&d, TUNING, self.shots).total().rate();
        let kept = rate > self.rate;
        if kept {
            (self.best, self.rate) = (d.clone(), rate);
        }
        self.step = (self.step * if kept { 1.05 } else { 0.97 }).clamp(0.06, 0.4);
        Trial { design: d, rate, best: self.rate, kept }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_add_up_and_slow_shots_are_easier() {
        let r = Report::run(&Design::default(), 5000, 600);
        let t = r.total();
        assert_eq!(t.n, 600);
        assert_eq!(t.saved + t.impossible + t.late + t.wrong, 600);
        let b = r.by_speed();
        assert_eq!(b.iter().map(|t| t.n).sum::<usize>(), 600);
        assert!(b[0].rate() > 0.9 && b[0].rate() > b[BINS - 1].rate() + 0.2, "{b:?}");
        assert_eq!(r.by_place(0.0, 99.0).iter().flatten().map(|t| t.n).sum::<usize>(), 600);
    }

    #[test]
    fn a_better_camera_and_a_better_motor_help() {
        let rate = |motor, camera| Report::run(&Design { motor, camera, ..Design::default() }, 7000, 500).total().rate();
        let base = rate(3, 2);
        assert!(rate(3, 0) < base - 0.1, "webcam");
        assert!(rate(0, 2) < base - 0.1, "printer motor");
    }
}
