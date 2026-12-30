//! Does rounding decide the result? Each bug alone, at typical settings that change by parts in 1e10. The error of a unit
//! must not jump then. In racing also without the tie rule of racing.rs.
use rayon::prelude::*;
use sims::{cases::*, *};

fn main() {
    for sim in ["racing", "rivers", "solar"] {
        let units = Units::trial(sim);
        let base: X = match sim {
            "racing" => [2.4, 1.2, 10000.0, 20000.0, 2.0],
            "rivers" => [300.0, -0.5, 60.0, 1.6, 0.0],
            _ => [0.8, -0.004, 50.0, 0.8, 0.0],
        };
        let bugs: Vec<&str> = units.table().iter().flat_map(|p| p.1.iter().copied()).collect();
        let some: Vec<usize> = (0..units.len()).step_by(units.len() / 12).collect();
        for ties in if sim == "racing" { vec![false, true] } else { vec![true] } {
            let jumps: Vec<(f64, f64, &str)> = bugs
                .par_iter()
                .map(|bug| {
                    let set = Bugs::new(units.table(), &[bug]);
                    let mut jumps: Vec<f64> = some
                        .iter()
                        .map(|&u| {
                            let (_, y, mut m) = units.unit(u, set);
                            if let Units::Racing(l) = &units {
                                m = Box::new(racing::Racing { ties, ..racing::Racing::new(&l[u], set) });
                            }
                            let e: Vec<f64> = (0..100)
                                .filter_map(|t| once(&*m, &base.map(|x| x * (1.0 + t as f64 * 1e-10))))
                                .map(|o| (o.iter().zip(&y).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / y.len() as f64).sqrt())
                                .collect();
                            let (a, b) = e.iter().fold((f64::INFINITY, 0.0f64), |m, v| (m.0.min(*v), m.1.max(*v)));
                            if e.is_empty() { 0.0 } else { b / a - 1.0 }
                        })
                        .collect();
                    jumps.sort_by(f64::total_cmp);
                    (jumps[jumps.len() / 2], jumps[jumps.len() - 1], *bug)
                })
                .collect();
            let bad: Vec<String> = jumps.iter().filter(|j| j.1 > 1e-4).map(|j| format!("{} ({:.1}% typical, {:.1}% worst)", j.2, j.0 * 100.0, j.1 * 100.0)).collect();
            println!("{sim}{}: error jumps by more than 0.01% with {} of {} bugs {}", if ties { "" } else { " without the tie rule" }, bad.len(), bugs.len(), bad.join(", "));
        }
    }
}
