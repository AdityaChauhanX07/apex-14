//! What can tuning do about each bug by itself? one_bug <simulator> writes one line for each bug, for one_bug.py
//!
//! On 8 trial units from 8 places, all as shares of the average value of the series:
//!   moves      how far the bug moves the output at the untuned and at the bug-free tuned settings (largest RMS)
//!   cancelled  the bug-free tuned output is the data and the simulator with the bug is tuned to it: what is left (largest RMS)
//!   copied     the output with the bug is the data, once at its own tuned settings and once at random ones, and the right
//!              simulator is tuned to it: what is left (largest RMS)
//! The last two stop at the first unit where more than 0.1% is left.
use rand::{rngs::StdRng, Rng, SeedableRng};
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
    if b.error / mean(y) > LEFT && b.error / mean(y) < 30.0 * LEFT {
        b = tune(m, s, y, &[b.x, *start], &LONG, seed);
    }
    b.error / mean(y)
}

fn main() {
    let sim = std::env::args().nth(1).unwrap();
    let units = Units::trial(&sim);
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
            let mut cancelled = 0.0f64;
            for u in 0..8 {
                cancelled = cancelled.max(left(&*units.unit(eight[u], bug).2, s, &right[u], &free[u], u as u64));
                if cancelled > LEFT {
                    break;
                }
            }
            let mut copied = 0.0f64;
            let mut rng = StdRng::seed_from_u64(1413);
            'units: for u in 0..8 {
                let m = units.unit(eight[u], bug).2;
                let tuned = tune(&*m, s, &real[u], &[free[u]], &ALONE, u as u64);
                let other = from_scale(s, &std::array::from_fn(|i| if i < s.names.len() { rng.gen_range(-0.5..0.5) } else { 0.0 }));
                for x in [tuned.x, other] {
                    if let Some(y) = once(&*m, &x).filter(|y| mean(y) > 0.0) {
                        copied = copied.max(left(&*units.unit(eight[u], Bugs::default()).2, s, &y, &x, u as u64));
                    }
                    if copied > LEFT {
                        break 'units;
                    }
                }
            }
            format!("{name},{moves:.2e},{cancelled:.2e},{copied:.2e}")
        })
        .collect();
    println!("{}", lines.join("\n"));
}
