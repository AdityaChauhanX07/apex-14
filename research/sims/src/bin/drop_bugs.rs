//! The two rules for dropping a bug (design, section 2), one bug at a time on every trial unit:
//! drop_bugs > ../bugs/drop_test.csv
//!
//!   moves   largest RMS change of the output over all units at the untuned and the bug-free tuned settings, as a share of
//!           the average value. Under 0.1% the bug does nothing
//!   units   how many units were tried
//!   dead    in how many no settings give a finite result. More than one in twenty and the bug cannot run
use rayon::prelude::*;
use sims::{cases::*, search::*, *};

fn main() {
    println!("simulator,bug,moves,units,dead");
    for sim in ["racing", "rivers", "solar"] {
        let units = Units::load(sim, true, true);
        let s = units.settings();
        let all: Vec<(Vec<f64>, Vec<X>, Vec<Vec<f64>>, f64)> = (0..units.len())
            .into_par_iter()
            .filter_map(|u| {
                let (_, y, m) = units.unit(u, Bugs::default());
                let a = tune(&*m, s, &y, &[], &ALONE, u as u64);
                let b = tune(&*m, s, &y, &[a.x], &AGAIN, u as u64);
                let at = vec![s.untuned, b.x];
                let right: Vec<Vec<f64>> = at.iter().map(|x| once(&*m, x).unwrap()).collect();
                let mean = right[1].iter().sum::<f64>() / y.len() as f64;
                Some((y, at, right, mean))
            })
            .collect();
        for name in units.table().iter().flat_map(|p| p.1.iter()) {
            let bug = Bugs::new(units.table(), &[name]);
            let tried: Vec<(f64, bool)> = all
                .par_iter()
                .enumerate()
                .map(|(u, (y, at, right, mean))| {
                    let m = units.unit(u, bug).2;
                    let (mut moves, mut runs) = (0.0f64, false);
                    for (x, r) in at.iter().zip(right) {
                        match once(&*m, x) {
                            Some(o) => {
                                moves = moves.max((o.iter().zip(r).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / y.len() as f64).sqrt() / mean);
                                runs = true;
                            }
                            None => moves = f64::INFINITY,
                        }
                    }
                    // if neither works, the search gets a try, and so do 10 000 random groups of settings
                    let wide = Effort { random: 1250, ..ALONE };
                    (moves, !runs && !tune(&*m, s, y, &[], &wide, u as u64).error.is_finite())
                })
                .collect();
            println!("{sim},{name},{:.1e},{},{}", tried.iter().map(|t| t.0).fold(0.0, f64::max), tried.len(), tried.iter().filter(|t| t.1).count());
        }
    }
}
