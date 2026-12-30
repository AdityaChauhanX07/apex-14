//! Do the stored settings give the stored errors back? check_settings <tables.jsonl> <settings.jsonl> <simulator> trial|main
//! Prints only how many differ, never an error itself.
use rayon::prelude::*;
use sims::{cases::*, *};
use std::collections::HashMap;

/// the numbers of `"name":[...]` in a line, with nothing for a failed run
fn list(line: &str, name: &str) -> Vec<Option<f64>> {
    let start = line.find(&format!("\"{name}\":[")).unwrap() + name.len() + 3;
    let mut depth = 0;
    let end = line[start..].find(|c| {
        depth += (c == '[') as i32 - (c == ']') as i32;
        depth == 0
    });
    let inside = line[start..start + end.unwrap()].replace(['[', ']'], "");
    inside.split(',').map(|x| x.parse().ok()).collect()
}
fn word(line: &str, name: &str) -> String {
    let start = line.find(&format!("\"{name}\":\"")).unwrap() + name.len() + 4;
    line[start..start + line[start..].find('"').unwrap()].to_string()
}
fn head(line: &str) -> String {
    line.split(',').take(2).collect()
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let read = |p: &str| -> HashMap<String, String> {
        std::fs::read_to_string(p).unwrap().lines().filter(|l| l.contains("\"kind\"")).map(|l| (head(l), l.to_string())).collect()
    };
    let (tables, settings, sim) = (read(&a[1]), read(&a[2]), &a[3]);
    let units = Units::load(sim, a[4] == "trial", true);
    let k = units.settings().names.len();
    let index: HashMap<String, usize> = (0..units.len())
        .map(|i| (if sim == "racing" { format!("{}_{i}", units.name(i).split('_').next().unwrap()) } else { units.name(i).replace(' ', "_") }, i))
        .collect();
    let all: Vec<f64> = tables
        .par_iter()
        .flat_map_iter(|(key, line)| {
            let (bugs, outside) = (word(line, "bugs"), word(line, "outside"));
            let (bugs, outside): (Vec<&str>, Vec<&str>) = (bugs.split(' ').collect(), outside.split(' ').collect());
            let (tuned, x) = (list(line, "tuned"), list(&settings[key], "real"));
            let nv = tuned.len() / 8;
            let mut gaps = vec![];
            for (u, name) in word(line, "units").split(' ').enumerate() {
                for v in 0..nv {
                    let mut b: Vec<&str> = (0..5).filter(|i| v % 32 >> i & 1 == 1).map(|i| bugs[i]).collect();
                    if v >= 32 {
                        b.push(outside[v / 32 - 1]);
                    }
                    let (_, y, m) = units.unit(index[name], Bugs::new(units.table(), &b));
                    let at: X = std::array::from_fn(|i| if i < k { x[(u * nv + v) * k + i].unwrap() } else { 0.0 });
                    let now = once(&*m, &at).map(|o| (o.iter().zip(&y).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / y.len() as f64).sqrt());
                    gaps.push(match (now, tuned[u * nv + v]) {
                        (Some(a), Some(b)) => (a / b - 1.0).abs(),
                        (None, None) => 0.0,
                        _ => f64::INFINITY,
                    });
                }
            }
            gaps
        })
        .collect();
    let over = |g: f64| all.iter().filter(|x| **x > g).count();
    println!("{sim}: {} versions, stored settings miss the stored error by over 0.1% in {}, by over 0.001% in {}", all.len(), over(1e-3), over(1e-5));
}
