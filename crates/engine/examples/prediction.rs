//! How wrong is the guess, sideways and in height, and does the prediction know it?
use keeperwright_engine::PLANE_Y;
use keeperwright_engine::bench::{FAST, SLOW, TEST};
use keeperwright_engine::design::Design;
use keeperwright_engine::shot::{Kick, Rig};
use rayon::prelude::*;

fn main() {
    // One thread, camera pictures drawn included: more work than the real computer has per picture.
    let rig = Rig::new(&Design::default());
    let clock = std::time::Instant::now();
    let pictures: usize = (0..300).map(|i| rig.play(&Kick::random(TEST + i, SLOW, FAST), false).guesses.len()).sum();
    println!("{:.2} ms per picture on one core, drawing it and moving the motor included", 1e3 * clock.elapsed().as_secs_f64() / pictures as f64);
    for cameras in [1, 2] {
        let rig = Rig::new(&Design { cameras, ..Design::default() });
        println!("{cameras} camera(s), noise {:?}", rig.noise);
        for left in [0.10, 0.06, 0.03] {
            for bounced in [false, true] {
                let mut e: Vec<[f64; 3]> = (0..4000u64)
                    .into_par_iter()
                    .filter_map(|i| {
                        let k = Kick::random(TEST + i, SLOW, FAST);
                        if (k.ball.until(k.start, PLANE_Y, 1e-3)?.2 > 0) != bounced {
                            return None;
                        }
                        let r = rig.play(&k, false);
                        let g = r.guesses.iter().rev().find(|g| r.moments.ball - g.taken >= left)?;
                        Some([100.0 * (g.cast.x - r.x), 100.0 * (g.cast.z - r.z), (g.cast.x - r.x) / g.cast.sigma])
                    })
                    .collect();
                let n = e.len();
                let rms = |k: usize| (e.iter().map(|v| v[k] * v[k]).sum::<f64>() / n as f64).sqrt();
                let (x, z, q) = (rms(0), rms(1), rms(2));
                let inside = |s: f64| 100.0 * e.iter().filter(|v| v[2].abs() < s).count() as f64 / n as f64;
                let (one, two) = (inside(1.0), inside(2.0));
                e.sort_by(|a, b| a[0].abs().total_cmp(&b[0].abs()));
                println!(
                    "  {:>3.0} ms before, {:<10} sideways {x:>5.1} rms {:>5.1} median {:>5.1} at 95 %, height {z:>5.1} rms, error / sigma {q:.2}, within 1 sigma {one:.0} %, within 2 {two:.0} %, {n} shots",
                    1e3 * left,
                    if bounced { "bounced" } else { "direct" },
                    e[n / 2][0].abs(),
                    e[n * 95 / 100][0].abs()
                );
            }
        }
    }
}
