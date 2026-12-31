//! The simulated series behind an example in the figures: trace trial|main <simulator> <set> one|varied <v:w> ...
//!
//! v:w is version w at the settings tuned for version v. Bit i of a version stands for bug i of the set.
//! Prints one line per unit and pair with the error, and one for each unit with the measured series.
use sims::{cases::*, changes::*, lines::*, *};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (run, sim, set, kind) = (&a[1], &a[2], &a[3], &a[4]);
    let units = Units::load(sim, run == "trial", false);
    let (index, k) = (units.index(sim), units.settings().names.len());
    let dir = data::research().join("data/runs");
    let line = |name: String| {
        let text = std::fs::read_to_string(dir.join(&name)).expect(&name);
        text.lines().find(|l| l.starts_with(&format!("{{\"set\":{set},\"kind\":\"{kind}\""))).expect("no such set").to_string()
    };
    let (table, settings) = (line(format!("{run}_{sim}.jsonl")), line(format!("{run}_{sim}_settings.jsonl")));
    let (bugs, names, x) = (word(&table, "bugs"), word(&table, "units"), list(&settings, "real"));
    let bugs: Vec<&str> = bugs.split(' ').collect();
    let show = |v: &[f64]| v.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(",");
    let nv = x.len() / 8 / k;
    for (u, name) in names.split(' ').enumerate() {
        println!("{{\"unit\":\"{name}\",\"pair\":\"measured\",\"series\":[{}]}}", show(&units.unit(index[name], Bugs::default()).1));
        for pair in &a[5..] {
            let (v, w) = pair.split_once(':').unwrap();
            let (v, w): (usize, usize) = (v.parse().unwrap(), w.parse().unwrap());
            let in_it: Vec<&str> = (0..5).filter(|i| w >> i & 1 == 1).map(|i| bugs[i]).collect();
            let (_, y, m) = units.unit(index[name], Bugs::new(units.table(), &in_it));
            let at: X = std::array::from_fn(|i| if i < k { x[(u * nv + v) * k + i].unwrap() } else { 0.0 });
            let out = once(&*m, &at).expect("the run failed");
            println!("{{\"unit\":\"{name}\",\"pair\":\"{pair}\",\"error\":{:.6},\"series\":[{}]}}", error(&*m, &y, &at), show(&out));
        }
    }
}
