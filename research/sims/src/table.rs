//! Tunes every version of a bug set on every unit of a data set.
//!
//! Round 1 tunes each one alone. In the later rounds each starts again from the settings of its neighbours: the versions
//! with one bug more or less on the same unit, and the same version on the other units. The best result counts.
use crate::{cases::*, search::*, Bugs, Model, Settings, X};
use rayon::prelude::*;

/// all mixes of the bugs, version v holds bug i if bit i of v is set
pub fn mixes(n: usize) -> Vec<Vec<usize>> {
    (0..1usize << n).map(|v| (0..n).filter(|i| v >> i & 1 == 1).collect()).collect()
}

/// The share of the variance that the simulator with these bugs leaves unexplained once tuned, in the typical unit.
pub fn left_over(units: &Units, which: &[usize], bugs: &[&str], alone: &Effort, seed: u64) -> f64 {
    let mut left: Vec<f64> = which
        .par_iter()
        .map(|&u| {
            let (_, y, m) = units.unit(u, Bugs::new(units.table(), bugs));
            tune(&*m, units.settings(), &y, &[], alone, seed + u as u64).error.powi(2) / variance(&y)
        })
        .collect();
    left.sort_by(f64::total_cmp);
    let n = left.len();
    0.5 * (left[(n - 1) / 2] + left[n / 2])
}

/// Does a bug set count (design, section 2)?
pub fn counts(units: &Units, which: &[usize], bugs: &[&str], alone: &Effort, seed: u64) -> bool {
    left_over(units, which, bugs, alone, seed) <= 0.5
}

/// Tunes versions 0..nv of a simulator on units 0..nu. The answer is fits[unit][version].
///   model   the simulator for a unit and a version
///   series  what each unit is tuned to
///   near    for each version the versions with one bug more or less
///   extra   more settings to start from in the later rounds
pub fn tune_versions<'a>(
    nv: usize,
    s: &Settings,
    model: impl Fn(usize, usize) -> Box<dyn Model + 'a> + Sync,
    series: &[Vec<f64>],
    near: &[Vec<usize>],
    extra: impl Fn(usize, usize) -> Vec<X> + Sync,
    (alone, again, rounds): (&Effort, &Effort, usize),
    seed: u64,
) -> Vec<Vec<Fit>> {
    let nu = series.len();
    let mut fits: Vec<Fit> = vec![];
    for round in 0..rounds {
        let old = &fits;
        fits = (0..nu * nv)
            .into_par_iter()
            .map(|c| {
                let (u, v) = (c / nv, c % nv);
                let (m, y) = (model(u, v), &series[u]);
                let seed = seed.wrapping_mul(1_000_003).wrapping_add((round * nu * nv + c) as u64);
                if round == 0 {
                    return tune(&*m, s, y, &[], alone, seed);
                }
                let mut starts: Vec<X> = vec![];
                let mut add = |f: &Fit| if f.error.is_finite() { starts.push(f.x) };
                add(&old[c]);
                near[v].iter().for_each(|w| add(&old[u * nv + w]));
                (0..nu).filter(|o| *o != u).for_each(|o| add(&old[o * nv + v]));
                starts.extend(extra(u, v));
                let new = tune(&*m, s, y, &starts, again, seed);
                let calls = old[c].calls + new.calls;
                Fit { calls, ..if new.error < old[c].error { new } else { old[c] } }
            })
            .collect();
    }

    // A last look: settings that any other version of the same unit ended with may fit better still. Tune again from the
    // best of them until nothing changes, so that a version never does worse with its own settings than with borrowed ones.
    for pass in 0..5 {
        let old = &fits;
        let found: Vec<Option<Fit>> = (0..nu * nv)
            .into_par_iter()
            .map(|c| {
                let (u, v) = (c / nv, c % nv);
                let others: Vec<X> = old[u * nv..(u + 1) * nv].iter().filter(|f| f.error.is_finite()).map(|f| f.x).collect();
                let m = model(u, v);
                let (i, error, calls) = best_of(&*m, &series[u], &others)?;
                if error >= old[c].error * (1.0 - 1e-7) {
                    return None;
                }
                let new = tune(&*m, s, &series[u], &[others[i]], again, seed.wrapping_mul(999_983).wrapping_add((pass * nu * nv + c) as u64));
                Some(Fit { calls: old[c].calls + calls + new.calls, ..new })
            })
            .collect();
        if found.iter().all(|f| f.is_none()) {
            break;
        }
        fits = found.into_iter().zip(fits).map(|(new, old)| new.unwrap_or(old)).collect();
    }
    fits.chunks(nv).map(|c| c.to_vec()).collect()
}

/// versions with one bug more or less among all mixes of n bugs
pub fn flips(n: usize) -> Vec<Vec<usize>> {
    (0..1usize << n).map(|v| (0..n).map(|i| v ^ 1 << i).collect()).collect()
}

/// fits[unit][version] for all mixes of `bugs`. `series` holds what each unit is tuned to
pub fn tune_all(units: &Units, which: &[usize], series: &[Vec<f64>], bugs: &[&str], alone: &Effort, again: &Effort, rounds: usize, seed: u64) -> Vec<Vec<Fit>> {
    let versions: Vec<Bugs> = mixes(bugs.len()).iter().map(|m| Bugs::new(units.table(), &m.iter().map(|&i| bugs[i]).collect::<Vec<_>>())).collect();
    tune_versions(versions.len(), units.settings(), |u, v| units.unit(which[u], versions[v]).2, series, &flips(bugs.len()), |_, _| vec![], (alone, again, rounds), seed)
}
