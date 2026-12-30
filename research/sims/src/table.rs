//! Tunes every version of a bug set on every unit of a data set.
//!
//! Round 1 tunes each one alone. In the later rounds each starts again from the settings of its neighbours: the versions
//! with one bug more or less on the same unit, and the same version on the other units. The best result counts.
use crate::{cases::*, search::*, Bugs, X};
use rayon::prelude::*;

/// all mixes of the bugs, version v holds bug i if bit i of v is set
pub fn mixes(n: usize) -> Vec<Vec<usize>> {
    (0..1usize << n).map(|v| (0..n).filter(|i| v >> i & 1 == 1).collect()).collect()
}

/// Does the simulator with these bugs, once tuned, still explain half of the variance in the typical unit?
pub fn counts(units: &Units, which: &[usize], bugs: &[&str], alone: &Effort, seed: u64) -> bool {
    let mut left: Vec<f64> = which
        .par_iter()
        .map(|&u| {
            let (_, y, m) = units.unit(u, Bugs::new(units.table(), bugs));
            tune(&*m, units.settings(), &y, &[], alone, seed + u as u64).error.powi(2) / variance(&y)
        })
        .collect();
    left.sort_by(f64::total_cmp);
    let n = left.len();
    0.5 * (left[(n - 1) / 2] + left[n / 2]) <= 0.5
}

/// fits[unit][version] for all mixes of `bugs`. `series` holds what each unit is tuned to
pub fn tune_all(units: &Units, which: &[usize], series: &[Vec<f64>], bugs: &[&str], alone: &Effort, again: &Effort, rounds: usize, seed: u64) -> Vec<Vec<Fit>> {
    let versions: Vec<Bugs> = mixes(bugs.len()).iter().map(|m| Bugs::new(units.table(), &m.iter().map(|&i| bugs[i]).collect::<Vec<_>>())).collect();
    let (nu, nv) = (which.len(), versions.len());
    let s = units.settings();
    let mut fits: Vec<Fit> = vec![];
    for round in 0..rounds {
        let old = &fits;
        fits = (0..nu * nv)
            .into_par_iter()
            .map(|c| {
                let (u, v) = (c / nv, c % nv);
                let ((_, _, m), y) = (units.unit(which[u], versions[v]), &series[u]);
                let seed = seed.wrapping_mul(1_000_003).wrapping_add((round * nu * nv + c) as u64);
                if round == 0 {
                    return tune(&*m, s, y, &[], alone, seed);
                }
                let mut starts: Vec<X> = vec![];
                let mut add = |f: &Fit| if f.error.is_finite() { starts.push(f.x) };
                add(&old[c]);
                (0..bugs.len()).for_each(|i| add(&old[u * nv + (v ^ 1 << i)]));
                (0..nu).filter(|o| *o != u).for_each(|o| add(&old[o * nv + v]));
                let new = tune(&*m, s, y, &starts, again, seed);
                let calls = old[c].calls + new.calls;
                Fit { calls, ..if new.error < old[c].error { new } else { old[c] } }
            })
            .collect();
    }
    fits.chunks(nv).map(|c| c.to_vec()).collect()
}
