//! For random sets of planted bugs, fit every subset (= every state on the way to a clean simulator) to each unit of data.
//! lattice real|truth LAPDIR|TRACKDIR OUT nsets m k0|k3|k5 basemask seed laps_per_circuit [file with a shorter bug list]
//! env: NS = search starts, LIMIT = stop after this many seconds (off by default)
use faultlab::{common::*, fast::*};
use rand::{rngs::StdRng, seq::SliceRandom, SeedableRng};
use rayon::prelude::*;
use std::{io::Write, sync::Mutex, time::Instant};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let real = a[1] == "real";
    let nsets: usize = a[4].parse().unwrap();
    let m: usize = a[5].parse().unwrap();
    let free: Vec<usize> = if a[6] == "k5" {
        vec![0, 1, 2, 3, 5]
    } else if a[6] == "k0" {
        vec![]
    } else {
        vec![0, 1, 2]
    };
    let bmask: u64 = a[7].parse().unwrap();
    let seed: u64 = a[8].parse().unwrap();
    let upp: usize = a[9].parse().unwrap();
    let ns: usize = std::env::var("NS").ok().and_then(|s| s.parse().ok()).unwrap_or(3);
    let bs = base();
    let nom: P6 = [5.683, 1.332, 1.018, 1.55, 798.0, 1.0];
    let truth: P6 = [5.0, 0.95, 0.80, 1.70, 798.0, 1.1];
    let limit = std::env::var("LIMIT")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(f64::INFINITY);
    let mut us: Vec<FT> = vec![];
    if real {
        let laps = load_all("tracks", &a[2], "");
        let mut seen = std::collections::HashMap::new();
        for l in &laps {
            let c = l.name.split('_').next().unwrap().to_string();
            let n = seen.entry(c).or_insert(0);
            if *n < upp {
                *n += 1;
                us.push(FT::new(l));
            }
        }
    } else {
        let mut fs: Vec<_> = std::fs::read_dir(&a[2])
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.extension().map(|x| x == "json").unwrap_or(false))
            .collect();
        fs.sort();
        for p in fs {
            let t = apex_track::load_track_json(&p).unwrap();
            let n = t.segments.len();
            let ds = (0..n)
                .map(|i| {
                    if i + 1 < n {
                        t.segments[i + 1].s - t.segments[i].s
                    } else {
                        t.total_length - t.segments[n - 1].s
                    }
                })
                .collect();
            let mut f = FT {
                name: p.file_stem().unwrap().to_str().unwrap().into(),
                n,
                k: t.segments.iter().map(|x| x.curvature.abs()).collect(),
                ds,
                ia: (0..n).collect(),
                ib: (0..n).collect(),
                w: vec![0.0; n],
                y: vec![],
            };
            let mut v = vec![];
            let amp: f64 = std::env::var("SPEC").ok().and_then(|x| x.parse().ok()).unwrap_or(0.0);
            let k0 = f.k.clone();
            if amp > 0.0 {
                use rand::Rng;
                let mut g = StdRng::seed_from_u64(4000 + us.len() as u64);
                let mut e = vec![0.0; n];
                for _ in 0..24 {
                    let (q, ph) = (
                        g.gen_range(2.0..f.ds.iter().sum::<f64>() / 150.0),
                        g.gen_range(0.0..6.283),
                    );
                    let w = 2.0f64.sqrt() / 24.0f64.sqrt();
                    let q = (q as f64).round();
                    for i in 0..n {
                        e[i] += w * (6.283185307179586 * q * i as f64 / n as f64 + ph).sin();
                    }
                }
                for i in 0..n {
                    f.k[i] *= (amp * e[i]).exp();
                }
            }
            fsim(&f, &truth, 0, &bs, &mut v);
            f.k = k0;
            f.y = v.clone();
            us.push(f);
        }
    }
    let cand: Vec<usize> = match a.get(10) {
        Some(p) => std::fs::read_to_string(p)
            .unwrap()
            .split_whitespace()
            .map(|n| BUGS.iter().position(|b| b.0 == n).unwrap())
            .collect(),
        _ => (0..32).collect(),
    };
    let mut rng = StdRng::seed_from_u64(seed);
    let sets: Vec<Vec<usize>> = (0..nsets)
        .map(|s| {
            if m == 1 {
                vec![cand[s % cand.len()]]
            } else {
                loop {
                    let mut c = cand.clone();
                    c.shuffle(&mut rng);
                    let mut u = vec![];
                    let mut r = vec![];
                    for i in c {
                        if !u.contains(&BUGS[i].1) {
                            u.push(BUGS[i].1);
                            r.push(i);
                        }
                        if r.len() == m {
                            break;
                        }
                    }
                    if r.len() == m {
                        break r;
                    }
                }
            }
        })
        .collect();
    let f = Mutex::new(std::io::BufWriter::new(std::fs::File::create(&a[3]).unwrap()));
    writeln!(f.lock().unwrap(), "set,bugs,sub,unit,rmse,wi_mean,wi_drag").unwrap();
    let z = Instant::now();
    let done = Mutex::new(0usize);
    let mut jobs = vec![];
    for s in 0..nsets {
        for u in 0..us.len() {
            jobs.push((s, u));
        }
    }
    jobs.par_iter().for_each(|&(s, u)| {
        if z.elapsed().as_secs_f64() > limit {
            return;
        }
        let t = &us[u];
        let set = &sets[s];
        let k = 1usize << m;
        let mut w = Work::new();
        let mut sol: Vec<(P6, f64)> = vec![([0.0; 6], f64::INFINITY); k];
        let mk = |x: usize| {
            (0..m)
                .filter(|i| x >> i & 1 == 1)
                .fold(bmask, |b, i| b | 1u64 << set[i])
        };
        let mut ord: Vec<usize> = (0..k).collect();
        ord.sort_by_key(|x| x.count_ones());
        for &x in &ord {
            let ex: Vec<P6> = (0..m)
                .filter(|i| x >> i & 1 == 1)
                .map(|i| sol[x ^ (1 << i)].0)
                .collect();
            sol[x] = ffit_from(t, &nom, &free, mk(x), &bs, &mut w, ns, 7 + x as u64, &ex);
        }
        // second sweep: re-fit any state for which a neighbour's parameters already do better
        for _ in 0..2 {
            let mut ch = false;
            for &x in &ord {
                let mut bst = (sol[x].1, 0usize);
                for i in 0..m {
                    let nb = x ^ (1 << i);
                    fsim(t, &sol[nb].0, mk(x), &bs, &mut w.v);
                    let e = (0..t.y.len())
                        .map(|j| {
                            let d = model(t, &w.v, j) - t.y[j];
                            if d.is_finite() {
                                d * d
                            } else {
                                0.0
                            }
                        })
                        .sum::<f64>();
                    let e = (e / t.y.len() as f64).sqrt();
                    if e < bst.0 * 0.9995 {
                        bst = (e, nb + 1);
                    }
                }
                if bst.1 > 0 {
                    let c = ffit_from(t, &nom, &free, mk(x), &bs, &mut w, 2, 91, &[sol[bst.1 - 1].0]);
                    if c.1 < sol[x].1 {
                        sol[x] = c;
                        ch = true;
                    }
                }
            }
            if !ch {
                break;
            }
        }
        let mut out = String::new();
        let bug = set.iter().map(|&i| BUGS[i].0).collect::<Vec<_>>().join("|");
        let wi = |p: &P6, b: u64, v: &mut Vec<f64>| -> [f64; 6] {
            let t0 = fsim(t, p, b, &bs, v);
            let mut o = [0.0; 6];
            for i in 0..6 {
                let mut q = *p;
                q[i] *= 1.1;
                o[i] = fsim(t, &q, b, &bs, v) - t0;
            }
            o
        };
        let tw = if real { [0.0; 6] } else { wi(&truth, 0, &mut w.v) };
        for x in 0..k {
            let (e1, e2) = if real {
                (f64::NAN, f64::NAN)
            } else {
                let q = wi(&sol[x].0, mk(x), &mut w.v);
                let e: Vec<f64> = (0..6)
                    .filter(|&i| tw[i].abs() > 1e-3)
                    .map(|i| ((q[i] - tw[i]) / tw[i]).abs())
                    .collect();
                (e.iter().sum::<f64>() / e.len() as f64, ((q[1] - tw[1]) / tw[1]).abs())
            };
            out += &format!("{s},{bug},{x},{},{:.6},{e1:.4},{e2:.4}\n", t.name, sol[x].1);
        }
        let mut g = f.lock().unwrap();
        g.write_all(out.as_bytes()).unwrap();
        g.flush().unwrap();
        *done.lock().unwrap() += 1;
    });
    eprintln!(
        "{}/{} set x unit jobs, {} units, {:.0}s",
        done.lock().unwrap(),
        jobs.len(),
        us.len(),
        z.elapsed().as_secs_f64()
    );
}
