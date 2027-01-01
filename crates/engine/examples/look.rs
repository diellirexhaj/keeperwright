//! Prints single shots, to check them by hand.
use keeperwright_engine::design::*;
use keeperwright_engine::shot::*;

fn main() {
    let camera = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(2);
    let rig = Rig::new(&Design { camera, ..Design::default() });
    println!("{:?}\nnoise {:?}, delay {:.1} ms, reach {:.3}", rig.design.limits(), rig.noise, 1e3 * rig.delay(), rig.design.reach());
    for v in [8.0, 14.0, 20.0] {
        let k = Kick::at(0.42, 0.3, v, [0.0, 10.0], [-0.3, 3.0, 0.1], 5).unwrap();
        let r = rig.play(&k, true);
        println!("\n{v} m/s: {:?}, ball at {:.3} after {:.1} ms, keeper {:.3}, {:?}", r.outcome, r.x, 1e3 * r.moments.ball, r.keeper, r.moments);
        for g in r.guesses.iter().step_by((r.guesses.len() / 8).max(1)) {
            println!("  picture {:>5.1} ms: x {:>6.3} ± {:.3}, left {:.1} ms", 1e3 * g.taken, g.cast.x, g.cast.sigma, 1e3 * g.cast.left);
        }
        for s in r.samples.iter().step_by(12) {
            println!(
                "  {:>5.1} ms ball y {:.2}  target {:>6.3} plan {:>6.3} x {:>6.3} v {:>5.2} {:>6.1} A {:>6.1} V {:>6.1} N",
                1e3 * s.t,
                s.ball[1],
                s.target,
                s.plan,
                s.x,
                s.v,
                s.amps,
                s.volts,
                s.belt
            );
        }
    }
}
