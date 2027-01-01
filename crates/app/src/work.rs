//! Long calculations beside the window.

use keeperwright_engine::bench::{Report, TEST, Trial, Tuner};
use keeperwright_engine::design::Design;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};

pub enum News {
    /// Which question, for which machine, and the answer
    Report(Ask, Design, Box<Report>),
    Trial(Box<Trial>),
    /// Before and after, both on the same new shots
    Trained(Box<[Report; 2]>, Design),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ask {
    Test,
    Design,
    Base,
}

pub struct Work {
    to: Sender<News>,
    pub news: Receiver<News>,
    ctx: eframe::egui::Context,
    stop: Arc<AtomicBool>,
    busy: Arc<AtomicU64>,
    /// Shots that were used up. Every test gets new ones.
    used: u64,
}

impl Work {
    pub fn new(ctx: &eframe::egui::Context) -> Self {
        let (to, news) = channel();
        Self { to, news, ctx: ctx.clone(), stop: Arc::default(), busy: Arc::default(), used: 0 }
    }

    pub fn busy(&self) -> bool {
        self.busy.load(Ordering::Acquire) > 0
    }

    fn start(&self, job: impl FnOnce(&dyn Fn(News)) + Send + 'static) {
        let (to, ctx, busy) = (self.to.clone(), self.ctx.clone(), self.busy.clone());
        busy.fetch_add(1, Ordering::AcqRel);
        std::thread::spawn(move || {
            job(&|n| {
                // The window may be closed already
                let _ = to.send(n);
                ctx.request_repaint();
            });
            busy.fetch_sub(1, Ordering::AcqRel);
            ctx.request_repaint();
        });
    }

    fn fresh(&mut self, n: usize) -> u64 {
        self.used += n as u64;
        TEST + self.used - n as u64
    }

    pub fn test(&mut self, d: &Design, n: usize) {
        let (d, first) = (d.clone(), self.fresh(n));
        self.start(move |say| {
            let r = Report::run(&d, first, n);
            say(News::Report(Ask::Test, d, Box::new(r)));
        });
    }

    /// The same shots for every design, so that a difference comes from the design.
    pub fn compare(&self, d: &Design, ask: Ask, n: usize) {
        let d = d.clone();
        self.start(move |say| {
            let r = Report::run(&d, 700_000_000, n);
            say(News::Report(ask, d, Box::new(r)));
        });
    }

    pub fn train(&mut self, d: &Design, rounds: usize) {
        self.stop = Arc::default();
        let (d, stop, first) = (d.clone(), self.stop.clone(), self.fresh(4000));
        self.start(move |say| {
            let mut t = Tuner::new(&d, 900, first);
            for _ in 0..rounds {
                if stop.load(Ordering::Relaxed) {
                    break;
                }
                say(News::Trial(Box::new(t.turn())));
            }
            let both = [&d, &t.best].map(|d| Report::run(d, first, 4000));
            say(News::Trained(Box::new(both), t.best));
        });
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}
