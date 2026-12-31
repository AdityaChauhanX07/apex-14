//! Is the tuning good enough? check_search <simulator> known|long [drawn] [absolute|flow|three] [more] [sets]
//!
//! known: a version with 0 to 5 bugs makes up the data at random settings. Does tuning that version find them again?
//! long:  whole bug sets are tuned on real trial data the way the study does it, then random versions with 0 to 5 bugs
//!        among them get a search about ten times as long. How often does it find something better?
//! Only bug sets that count in the study are used (design, section 2), or with "drawn" all sets as they are drawn. With the
//! name of a rerun of section 9 the long test is done on that rerun, on 100 cases, or with "more" on 300 other ones.
use rand::{rngs::StdRng, Rng, SeedableRng};
use rayon::prelude::*;
use sims::{cases::*, changes::*, search::*, table::*, *};
use std::time::Instant;

struct Set {
    eight: Vec<usize>,
    bugs: Vec<&'static str>,
    series: Vec<Vec<f64>>,
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let units = Units::trial(&a[1]);
    let change = a.iter().map(|x| Change::named(x)).find(|c| *c != Change::Nothing).unwrap_or(Change::Nothing);
    let s = &change.settings(&units);
    let k = s.names.len();
    let known = a[2] == "known";
    let all = a.iter().any(|x| x == "drawn");
    let sets: usize = a.last().unwrap().parse().unwrap_or(25);
    let more = a.iter().any(|x| x == "more");
    let mut rng = StdRng::seed_from_u64(if known { 1510 } else { 1511 } + if all { 10 } else { 0 } + if more { 100 } else { 0 });
    let (mut chosen, mut drawn) = (vec![], 0);
    while chosen.len() < sets {
        let (eight, bugs) = (units.eight(chosen.len() % 2 == 0, &mut rng), units.draw(5, &mut rng));
        drawn += 1;
        if all || counts(&units, &eight, &bugs, &ALONE, drawn as u64) {
            let series = eight.iter().map(|&u| change.unit(&units, u, Bugs::default()).0).collect();
            chosen.push(Set { eight, bugs, series });
        }
    }
    println!("{}: {} sets from {drawn} draws{}", a[1], sets, if all { ", as drawn" } else { ", only sets that count" });

    // the version each unit is tested with. Its number of bugs is 0 to 5 with equal chances
    let mixes = mixes(5);
    let version = |rng: &mut StdRng| {
        let n = rng.gen_range(0..6);
        let of: Vec<usize> = (0..32).filter(|&v| mixes[v].len() == n).collect();
        of[rng.gen_range(0..of.len())]
    };
    // laps are shown by circuit only, the rest of the name is a car number
    let shown = |u: usize| units.name(u).split('_').take(if a[1] == "racing" { 1 } else { 9 }).collect::<Vec<_>>().join("_");
    let names = |set: &Set, v: usize| -> Vec<&'static str> { mixes[v].iter().map(|&i| set.bugs[i]).collect() };
    let mut cases: Vec<(usize, usize, usize, X)> = vec![];
    for i in 0..if known { 200 } else if more || change == Change::Nothing { 300 } else { 100 } {
        let (set, u) = (i % sets, if known { i / sets } else { rng.gen_range(0..8) });
        let mut v = version(&mut rng);
        let mut x = [0.0; K];
        if known {
            // the made-up data: random settings that give a finite series that varies at least a third as much as the real one
            let mut tries = 0;
            loop {
                tries += 1;
                if tries % 200 == 0 {
                    v = version(&mut rng); // this one cannot run
                }
                let m = units.unit(chosen[set].eight[u], Bugs::new(units.table(), &names(&chosen[set], v))).2;
                x = random_near(s, 0.7, &mut rng);
                if let Some(y) = once(&*m, &x) {
                    if variance(&y) > variance(&chosen[set].series[u]) / 9.0 {
                        chosen[set].series[u] = y;
                        break;
                    }
                }
            }
        }
        cases.push((set, u, v, x));
    }

    let t = Instant::now();
    let fits: Vec<Vec<Vec<Fit>>> = chosen.iter().enumerate().map(|(i, c)| {
        let versions: Vec<Bugs> = (0..32).map(|v| Bugs::new(units.table(), &names(c, v))).collect();
        tune_versions(32, s, |u, v| change.unit(&units, c.eight[u], versions[v]).1, &c.series, &flips(5), |_, _| vec![], (&ALONE, &AGAIN, ROUNDS), 5000 + i as u64)
    }).collect();
    let n = (sets * 256) as f64;
    println!("  one fit takes {:.0} ms on one core and {:.0} calls", t.elapsed().as_secs_f64() * 1000.0 * rayon::current_num_threads() as f64 / n, fits.iter().flatten().flatten().map(|f| f.calls as f64).sum::<f64>() / n);

    let mut bad = vec![];
    if known {
        for (set, u, v, x) in &cases {
            let (f, y) = (&fits[*set][*u][*v], &chosen[*set].series[*u]);
            let miss = f.error / (y.iter().sum::<f64>() / y.len() as f64);
            if miss > 0.001 {
                bad.push((miss, format!("{} {:?} true {:.3?} found {:.3?}", shown(chosen[*set].eight[*u]), names(&chosen[*set], *v), &x[..k], &f.x[..k])));
            }
        }
        println!("  known answer found to within 0.1% of the average value: {} of {}", cases.len() - bad.len(), cases.len());
    } else {
        let better: Vec<(f64, bool, usize, String, bool)> = cases
            .par_iter()
            .enumerate()
            .map(|(i, &(set, u, v, _))| {
                let (c, f) = (&chosen[set], &fits[set][u][v]);
                let (y, m) = change.unit(&units, c.eight[u], Bugs::new(units.table(), &names(c, v)));
                let l = tune(&*m, s, &y, &[f.x], &LONG, 9000 + i as u64);
                let gain = if f.error.is_finite() { 1.0 - l.error / f.error } else if l.error.is_finite() { 1.0 } else { 0.0 };
                (gain, change != Change::Absolute && l.error.powi(2) < 0.5 * variance(&y), l.calls, format!("{} {:?} {:.4} at {:.3?}, long search {:.4} at {:.3?}", shown(c.eight[u]), names(c, v), f.error, &f.x[..k], l.error, &l.x[..k]), l.error.is_finite())
            })
            .collect();
        let tried = better.len();
        let better: Vec<_> = better.into_iter().filter(|b| b.4).collect();
        println!("  {} of {tried} versions cannot run with any settings and are left out", tried - better.len());
        println!("  the long search takes {} calls", better.iter().map(|b| b.2).sum::<usize>() / better.len());
        let over = |far: f64| better.iter().filter(|b| b.0 > far).count();
        println!("  it lowers the error by more than 0.5% in {} of {}, by more than 0.1% in {}, by more than 1% in {}", over(0.005), better.len(), over(0.001), over(0.01));
        println!("  among the {} versions that explain half of the variance: by more than 0.5% in {}", better.iter().filter(|b| b.1).count(), better.iter().filter(|b| b.1 && b.0 > 0.005).count());
        bad = better.into_iter().filter(|b| b.0 > 0.005).map(|b| (b.0, b.3)).collect();
    }
    bad.sort_by(|a, b| b.0.total_cmp(&a.0));
    bad.iter().take(10).for_each(|b| println!("    {:.2}% {}", b.0 * 100.0, b.1));
}
