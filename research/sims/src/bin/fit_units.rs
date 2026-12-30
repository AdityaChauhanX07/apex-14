//! Tunes the bug-free simulator on every unit of the study: fit_units <simulator>
//!
//! Writes data/fits/<simulator>.csv (group, unit, share of the variance explained, settings, tuned settings) and prints
//! how many units fall under the rule "explains less than half of the variance".
use rayon::prelude::*;
use sims::{cases::*, search::*, *};
use std::collections::BTreeMap;

fn main() {
    let sim = std::env::args().nth(1).unwrap();
    let mut file = String::from("group,unit,explained,error");
    let mut head = false;
    for (group, trial) in [("trial", true), ("main", false)] {
        let units = Units::load(&sim, trial, true);
        let s = units.settings();
        if !head {
            s.names.iter().for_each(|n| file += &format!(",{n}"));
            file += "\n";
            head = true;
        }
        let fits: Vec<(String, f64, Fit)> = (0..units.len())
            .into_par_iter()
            .map(|i| {
                let (name, y, m) = units.unit(i, Bugs::default());
                let a = tune(&*m, s, &y, &[], &ALONE, i as u64);
                let b = tune(&*m, s, &y, &[a.x], &AGAIN, i as u64);
                (name, 1.0 - b.error.powi(2) / variance(&y), b)
            })
            .collect();
        let mut share: Vec<f64> = fits.iter().map(|f| f.1).collect();
        share.sort_by(f64::total_cmp);
        let q = |p: f64| share[(p * (share.len() - 1) as f64) as usize] * 100.0;
        println!("{sim} {group}: {} units, explained variance: median {:.1}%, 5 to 95%: {:.1} to {:.1}%, under half {}", share.len(), q(0.5), q(0.05), q(0.95), share.iter().filter(|v| **v < 0.5).count());
        let mut places: BTreeMap<String, (usize, usize)> = BTreeMap::new();
        for (name, e, _) in &fits {
            let p = places.entry(name.split(['_', ' ']).next().unwrap().to_string()).or_default();
            p.0 += 1;
            p.1 += (*e < 0.5) as usize;
        }
        for (p, (n, bad)) in places.iter().filter(|p| p.1 .1 > 0) {
            println!("    {p}: {bad} of {n}");
        }
        for (k, name) in s.names.iter().enumerate() {
            let at = |x: f64| fits.iter().filter(|f| (f.2.x[k] / x - 1.0).abs() < 1e-6 || (x == 0.0 && f.2.x[k].abs() < 1e-9)).count();
            let mut v: Vec<f64> = fits.iter().map(|f| f.2.x[k]).collect();
            v.sort_by(f64::total_cmp);
            println!("    {name}: median {:.4}, 5 to 95%: {:.4} to {:.4}, at the lower limit {}, at the upper {}", v[v.len() / 2], v[v.len() / 20], v[v.len() * 19 / 20], at(s.low[k]), at(s.high[k]));
        }
        for (name, e, f) in &fits {
            file += &format!("{group},{name},{e:.6},{:.8}", f.error);
            f.x[..s.names.len()].iter().for_each(|x| file += &format!(",{x:.8}"));
            file += "\n";
        }
    }
    let dir = data::research().join("data/fits");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join(format!("{sim}.csv")), file).unwrap();
}
