//! What can tuning do about each bug by itself? Writes bugs/one_bug.csv: one_bug > ../bugs/one_bug.csv
//!
//! On 8 trial units from 8 places, "left" being an RMS difference as a share of the average value of the series:
//!   moves      how far the bug moves the output, largest over the units at the untuned and the bug-free tuned settings
//!   cancels    the bug-free tuned output is the data and the simulator with the bug is tuned to it: in how many of the 8
//!              units is no more than 0.1% left?
//!   copied     the output with the bug is the data, at its own tuned settings and at random ones, and the right simulator
//!              is tuned to it: in how many of the up to 16 cases that run (copied_of) is no more than 0.1% left?
//! cancelled and never_worse: yes if that holds in more than half of the cases, at least 9 of them for never_worse.
//! left_cancels and left_copied are the medians of what is left. A test ends early once over half of the cases have failed.
use rand::{rngs::StdRng, SeedableRng};
use rayon::prelude::*;
use sims::{cases::*, search::*, *};

const LEFT: f64 = 0.001;

fn rms(a: &[f64], b: &[f64]) -> f64 {
    (a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / a.len() as f64).sqrt()
}
fn mean(y: &[f64]) -> f64 {
    y.iter().sum::<f64>() / y.len() as f64
}
/// what is left after tuning m to y, with a second, longer try if it is close
fn left(m: &dyn Model, s: &Settings, y: &[f64], start: &X, seed: u64) -> f64 {
    let a = tune(m, s, y, &[*start], &ALONE, seed);
    let mut b = tune(m, s, y, &[a.x, *start], &AGAIN, seed);
    if b.error / mean(y) > LEFT && b.error / mean(y) < 5.0 * LEFT {
        b = tune(m, s, y, &[b.x, *start], &LONG, seed);
    }
    b.error / mean(y)
}

fn main() {
    println!("simulator,bug,moves,cancels,left_cancels,copied,copied_of,left_copied,cancelled,never_worse");
    ["racing", "rivers", "solar"].iter().for_each(|sim| simulator(sim));
}

fn simulator(sim: &str) {
    let units = Units::trial(sim);
    let s = units.settings();
    let eight = units.eight(false, &mut StdRng::seed_from_u64(1412));
    let real: Vec<Vec<f64>> = eight.iter().map(|&u| units.unit(u, Bugs::default()).1).collect();
    let run = |u: usize, bugs: Bugs, x: &X| once(&*units.unit(eight[u], bugs).2, x);
    // tuned to the measured series, without bugs
    let free: Vec<X> = (0..8)
        .into_par_iter()
        .map(|u| {
            let m = units.unit(eight[u], Bugs::default()).2;
            let a = tune(&*m, s, &real[u], &[], &ALONE, 1);
            tune(&*m, s, &real[u], &[a.x], &AGAIN, 1).x
        })
        .collect();
    let right: Vec<Vec<f64>> = (0..8).map(|u| run(u, Bugs::default(), &free[u]).unwrap()).collect();
    let bugs: Vec<&str> = units.table().iter().flat_map(|p| p.1.iter().copied()).collect();
    let lines: Vec<String> = bugs
        .par_iter()
        .map(|name| {
            let bug = Bugs::new(units.table(), &[name]);
            let mut moves = 0.0f64;
            for u in 0..8 {
                for x in [&s.untuned, &free[u]] {
                    let base = run(u, Bugs::default(), x).unwrap();
                    moves = moves.max(run(u, bug, x).map_or(f64::INFINITY, |o| rms(&o, &base) / mean(&base)));
                }
            }
            let mut cancels = vec![];
            for u in 0..8 {
                cancels.push(left(&*units.unit(eight[u], bug).2, s, &right[u], &free[u], u as u64));
                if cancels.iter().filter(|c| **c > LEFT).count() > 4 {
                    break;
                }
            }
            let mut copied = vec![];
            let mut rng = StdRng::seed_from_u64(1413);
            for u in 0..8 {
                let m = units.unit(eight[u], bug).2;
                let tuned = tune(&*m, s, &real[u], &[free[u]], &ALONE, u as u64);
                let other = random_near(s, 0.5, &mut rng);
                for x in [tuned.x, other] {
                    if let Some(y) = once(&*m, &x).filter(|y| mean(y) > 0.0) {
                        copied.push(left(&*units.unit(eight[u], Bugs::default()).2, s, &y, &x, u as u64));
                    }
                }
                if copied.iter().filter(|c| **c > LEFT).count() > 8 {
                    break;
                }
            }
            let good = |v: &Vec<f64>| v.iter().filter(|c| **c <= LEFT).count();
            let middle = |v: &Vec<f64>| {
                if v.is_empty() {
                    return f64::INFINITY;
                }
                let mut v = v.clone();
                v.sort_by(f64::total_cmp);
                v[v.len() / 2]
            };
            let (a, b, n) = (good(&cancels), good(&copied), copied.len());
            let mark = |yes: bool| if yes { "yes" } else { "" };
            format!("{sim},{name},{moves:.1e},{a},{:.1e},{b},{n},{:.1e},{},{}", middle(&cancels), middle(&copied), mark(a > 4), mark(n > 8 && 2 * b > n))
        })
        .collect();
    println!("{}", lines.join("\n"));
}
