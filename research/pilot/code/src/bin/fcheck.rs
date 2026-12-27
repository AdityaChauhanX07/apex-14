//! fcheck TRACKS LAPDIR: is the fast simulator the same as apex-14's own lap simulator, and the same as the slow copy for every bug?
use faultlab::{common::*, fast::*, *};
use std::time::Instant;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let laps = load_all(&a[1], &a[2], "");
    let bs = base();
    let mut v = vec![];
    let mut worst = 0.0f64;
    let mut wt = 0.0f64;
    let mut nchk = 0;
    let nom: P6 = [5.683, 1.332, 1.018, 1.55, 798.0, 1.0];
    let alt: P6 = [3.9, 0.9, 0.7, 1.8, 760.0, 1.2];
    for l in laps.iter().step_by(4) {
        let t = FT::new(l);
        for p in [nom, alt] {
            for &f in ALL {
                let nm = format!("{f:?}");
                let b = match f {
                    Fault::None => REPO,
                    Fault::PowerLimit => 1 << 33,
                    Fault::PowerLimitRwd => 0,
                    _ => REPO | bit(&nm),
                };
                let (s, tt) = trace(l, &p, f.into());
                let t2 = fsim(&t, &p, b, &bs, &mut v);
                let d = (0..s.len())
                    .map(|i| (model(&t, &v, i) - s[i]).abs())
                    .fold(0.0, f64::max);
                if d > 1e-6 {
                    println!("DIFF {} {nm} {d:.3e}", l.name);
                }
                worst = worst.max(d);
                wt = wt.max((tt - t2).abs());
                nchk += 1;
            }
        }
    }
    println!("checked {nchk} lap x bug x setting combinations: max speed diff {worst:.2e} m/s, max lap time diff {wt:.2e} s; segments per lap {}", laps[0].track.segments.len());
    // the version without bugs against the original code, no copy in between
    let (mut dv, mut dt) = (0.0f64, 0.0f64);
    for l in &laps {
        for p in [nom, alt] {
            let r = apex_physics::qss_lap_sim(&l.track, &car(&p));
            let t = fsim(&FT::new(l), &p, REPO, &bs, &mut v);
            dv = v.iter().zip(&r.speeds).map(|(a, b)| (a - b).abs()).fold(dv, f64::max);
            dt = dt.max((t - r.lap_time).abs());
        }
    }
    println!("against apex_physics::qss_lap_sim, {} laps x 2 settings: max speed diff {dv:.2e} m/s, max lap time diff {dt:.2e} s", laps.len());
    let t = FT::new(&laps[0]);
    let z = Instant::now();
    for _ in 0..2000 {
        fsim(&t, &nom, REPO, &bs, &mut v);
    }
    println!("one simulation {:.1} us", z.elapsed().as_secs_f64() * 1e6 / 2000.0);
    // is the quick fit good enough? compare with a much heavier search on random bug sets
    use rand::{rngs::StdRng, Rng, SeedableRng};
    use rayon::prelude::*;
    let ts: Vec<FT> = laps.iter().map(FT::new).collect();
    let mut rng = StdRng::seed_from_u64(5);
    let jobs: Vec<(usize, u64)> = (0..240)
        .map(|_| {
            let mut b = REPO;
            let mut used = vec![];
            for _ in 0..rng.gen_range(0..4) {
                let i = rng.gen_range(0..32usize);
                if !used.contains(&BUGS[i].1) {
                    used.push(BUGS[i].1);
                    b |= 1 << i;
                }
            }
            (rng.gen_range(0..ts.len()), b)
        })
        .collect();
    for free in [vec![0usize, 1, 2], vec![0, 1, 2, 3, 5]] {
        let z = Instant::now();
        let q: Vec<(f64, usize)> = jobs
            .par_iter()
            .map(|&(i, b)| {
                let mut w = Work::new();
                let r = ffit(&ts[i], &nom, &free, b, &bs, &mut w, 4, 1).1;
                (r, w.evals)
            })
            .collect();
        let tq = z.elapsed().as_secs_f64();
        let h: Vec<f64> = jobs
            .par_iter()
            .map(|&(i, b)| ffit(&ts[i], &nom, &free, b, &bs, &mut Work::new(), 12, 99).1)
            .collect();
        let mut g: Vec<f64> = q.iter().zip(&h).map(|(a, b)| a.0 / b - 1.0).collect();
        g.sort_by(|a, b| b.partial_cmp(a).unwrap());
        println!("tuned {}: quick fit {:.1} ms, {:.0} sims; quick worse than heavy search by >0.5% in {}/240, >2% in {}, worst {:.1}%", free.len(), tq * 4000.0 / 240.0, q.iter().map(|x| x.1 as f64).sum::<f64>() / 240.0, g.iter().filter(|x| **x > 0.005).count(), g.iter().filter(|x| **x > 0.02).count(), 100.0 * g[0]);
    }
}
