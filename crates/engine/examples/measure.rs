//! Save rates on shots that no tuning has seen: cargo run --release -p keeperwright-engine --example measure [shots]
use keeperwright_engine::bench::*;
use keeperwright_engine::design::*;
use std::time::Instant;

fn main() {
    let n = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(6000);
    let d = Design::default();
    let l = d.limits();
    println!(
        "carriage {:.2} kg, turning {:.2} kg, {:.1} m/s, {:.0} m/s², {:.0} A, travel {:.3} m, {:.1} J, {:.0} euro",
        d.carriage(),
        d.turning(),
        l.speed,
        l.accel,
        l.current,
        l.travel,
        d.energy(),
        d.euro()
    );
    let t = Instant::now();
    let r = Report::run(&d, TEST, n);
    let all = r.total();
    println!(
        "{n} unseen shots in {:.1} s: {:.1} % ± {:.1} saved, {:.1} % of the possible ones. {all:?}",
        t.elapsed().as_secs_f64(),
        100.0 * all.rate(),
        100.0 * all.margin(),
        100.0 * all.of_possible()
    );
    for (i, t) in r.by_speed().iter().enumerate() {
        let v = SLOW + (FAST - SLOW) / BINS as f64 * i as f64;
        println!(
            "{v:>4.0}-{:<3.0} m/s  n {:>4}  saved {:>5.1} % ± {:.1}  impossible {:>5.1}  late {:>4.1}  wrong {:>4.1}",
            v + 2.0,
            t.n,
            100.0 * t.rate(),
            100.0 * t.margin(),
            100.0 * t.impossible as f64 / t.n as f64,
            100.0 * t.late as f64 / t.n as f64,
            100.0 * t.wrong as f64 / t.n as f64
        );
    }
    println!("place, 10 to 14 m/s, top row first");
    for row in r.by_place(10.0, 14.0).iter().rev() {
        println!("  {}", row.iter().map(|t| format!("{:>4.0}", 100.0 * t.rate())).collect::<String>());
    }
    println!("\nsave rate in %, motor by camera, {} shots each", n / 3);
    for (m, motor) in MOTORS.iter().enumerate() {
        let row: String = (0..CAMERAS.len())
            .map(|camera| format!("{:>7.1}", 100.0 * Report::run(&Design { motor: m, camera, ..d.clone() }, TEST, n / 3).total().rate()))
            .collect();
        println!("{:<22}{row}", motor.name);
    }
}
