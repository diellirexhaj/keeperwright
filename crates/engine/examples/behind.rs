//! What it costs to hang the camera above the goal instead of in front of it: the rail hides the ball.
use keeperwright_engine::bench::{FAST, SLOW, TEST};
use keeperwright_engine::design::Design;
use keeperwright_engine::shot::{Kick, Outcome, Rig};
use keeperwright_engine::vision::Camera;
use rayon::prelude::*;

fn main() {
    let n = 6000u64;
    let front = Rig::new(&Design::default());
    let mut behind = Rig::new(&Design::default());
    let (s, c) = 0.70f64.sin_cos();
    for cam in &mut behind.cams {
        *cam = Camera { at: [0.0, -0.35, 1.25], turn: [[1.0, 0.0, 0.0], [0.0, -s, -c], [0.0, c, -s]], ..*cam };
    }
    for (name, rig) in [("in front of the rail", &front), ("behind the rail", &behind)] {
        let saved = (0..n).into_par_iter().filter(|i| rig.play(&Kick::random(TEST + i, SLOW, FAST), false).outcome == Outcome::Saved).count();
        println!("{name:<22}{:.1} % of {n} saved", 100.0 * saved as f64 / n as f64);
    }
}
