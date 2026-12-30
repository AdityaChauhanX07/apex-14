//! Loads everything and times one call of each simulator.
use sims::*;
use std::time::Instant;

fn time(what: &str, m: &dyn Model, s: &Settings) {
    let (mut out, mut room) = (vec![], vec![]);
    let x = s.untuned.map(V::splat);
    let x: [V; K] = std::array::from_fn(|i| x[i] * V::from([1.0, 0.9, 1.1, 0.8, 1.2, 0.95, 1.05, 1.0]));
    let t = Instant::now();
    let mut sum = 0.0;
    for _ in 0..200 {
        m.run(&x, &mut out, &mut room);
        sum += out[7].to_array()[1];
    }
    println!("{what:20} {:5} points, {:.1} microseconds for 8 runs   ({sum:.3})", m.len(), t.elapsed().as_secs_f64() * 1e6 / 200.0);
}

fn main() {
    let t = Instant::now();
    let laps = data::laps(2024);
    println!("{} laps in {:.1} s", laps.len(), t.elapsed().as_secs_f64());
    for (_, _, l) in laps.iter().step_by(150) {
        time(&l.name, &racing::Racing::new(l, Bugs::default()), &racing::SETTINGS);
    }
    let t = Instant::now();
    let r = data::rivers("trial");
    println!("{} rivers in {:.1} s", r.len(), t.elapsed().as_secs_f64());
    for (r, y) in r.iter().step_by(8) {
        time(&r.name, &rivers::Rivers::new(r, y[3], 4, Bugs::default()), &rivers::SETTINGS);
    }
    let systems = data::solar_systems();
    for s in data::solar_list().iter().filter(|s| s.group.starts_with("trial")).step_by(8) {
        let t = Instant::now();
        let y = data::solar(&systems, &s.system, s.used[0]);
        let a = t.elapsed();
        let m = solar::Solar::new(&y, Bugs::default());
        println!("read {:.1} ms, prepare {:.1} ms", a.as_secs_f64() * 1e3, (t.elapsed() - a).as_secs_f64() * 1e3);
        time(&y.name, &m, &solar::SETTINGS);
    }
}
