//! Same judging as ljudge / rjudge, but the units of a data set share one group of settings instead of being tuned one by one.
//! shared race LAPROOT OUT nsets seed   (LAPROOT/varied + LAPROOT/<circuit>, one folder of laps per data set)
//! shared river DATADIR OUT nsets seed  (8 years of one river, drawn exactly as in rjudge)
use faultlab::{common::load_all, fast::*, opt::*, river};
use rand::{rngs::StdRng, seq::SliceRandom, Rng, SeedableRng};
use rayon::prelude::*;
use std::{fmt::Write as _, time::Instant};

const M: usize = 5;
const K: usize = 1 << M;

/// tune all 32 states of one bug set, then score every single fix straight away and after re-tuning
fn judge(
    tag: &str,
    k: usize,
    lo: &Q,
    hi: &Q,
    pool: usize,
    ns: usize,
    set: &[usize],
    mut f: impl FnMut(&Q, u64, &mut Vec<f64>) -> f64,
) -> String {
    let mk = |x: usize| (0..M).filter(|i| x >> i & 1 == 1).fold(0u64, |b, i| b | 1u64 << set[i]);
    let mut ord: Vec<usize> = (0..K).collect();
    ord.sort_by_key(|x| x.count_ones());
    let mut sol = vec![([0.0; 6], f64::INFINITY); K];
    for &x in &ord {
        let ex: Vec<Q> = (0..M)
            .filter(|i| x >> i & 1 == 1)
            .map(|i| sol[x ^ (1 << i)].0)
            .collect();
        sol[x] = search(k, lo, hi, &ex, pool, ns, 7 + x as u64, |q, r| f(q, mk(x), r));
    }
    for _ in 0..2 {
        for &x in &ord {
            let ex: Vec<Q> = (0..M).map(|i| sol[x ^ (1 << i)].0).collect();
            let c = search(k, lo, hi, &ex, 1, 1, 7 + x as u64, |q, r| f(q, mk(x), r));
            if c.1 < sol[x].1 {
                sol[x] = c;
            }
        }
    }
    let (mut out, mut r) = (String::new(), vec![]);
    for x in 1..K {
        for i in (0..M).filter(|i| x >> i & 1 == 1) {
            let y = x ^ (1 << i);
            let e = f(&sol[x].0, mk(y), &mut r);
            writeln!(
                out,
                "{tag},{x},{i},{:.6},{:.6},{:.6}",
                sol[x].1.sqrt(),
                e.sqrt(),
                sol[y].1.sqrt()
            )
            .unwrap();
        }
    }
    out
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (nsets, seed): (usize, u64) = (a[4].parse().unwrap(), a[5].parse().unwrap());
    let z = Instant::now();
    let mut rng = StdRng::seed_from_u64(seed);
    let rows: Vec<String> = if a[1] == "race" {
        let sets: Vec<Vec<usize>> = (0..nsets).map(|_| draw(&mut rng, 32, |i| BUGS[i].1)).collect();
        let mut dirs: Vec<_> = std::fs::read_dir(&a[2]).unwrap().map(|e| e.unwrap().path()).collect();
        dirs.sort();
        let data: Vec<(String, Vec<FT>)> = dirs
            .iter()
            .map(|d| {
                (
                    d.file_name().unwrap().to_str().unwrap().into(),
                    load_all("tracks", d.to_str().unwrap(), "")
                        .iter()
                        .map(FT::new)
                        .collect(),
                )
            })
            .collect();
        let bs = base();
        let nom = [5.683, 1.332, 1.018, 1.55, 798.0, 1.0];
        let (mut lo, mut hi) = ([0.0; 6], [0.0; 6]);
        for i in 0..3 {
            lo[i] = (faultlab::common::LO[i] / nom[i]).ln();
            hi[i] = (faultlab::common::HI[i] / nom[i]).ln();
        }
        let jobs: Vec<(usize, usize)> = (0..nsets).flat_map(|s| (0..data.len()).map(move |d| (s, d))).collect();
        jobs.par_iter()
            .map(|&(s, d)| {
                let mut v = vec![];
                judge(
                    &format!("{s},{}", data[d].0),
                    3,
                    &lo,
                    &hi,
                    60,
                    5,
                    &sets[s],
                    |q, b, r| {
                        r.clear();
                        let mut p = nom;
                        for i in 0..3 {
                            p[i] = nom[i] * q[i].exp();
                        }
                        let u = &data[d].1;
                        let mut s = 0.0;
                        for t in u {
                            fsim(t, &p, REPO | b, &bs, &mut v);
                            let w = 1.0 / ((t.y.len() * u.len()) as f64).sqrt();
                            for i in 0..t.y.len() {
                                let e = model(t, &v, i) - t.y[i];
                                let e = if e.is_finite() { e * w } else { 0.0 };
                                r.push(e);
                                s += e * e;
                            }
                        }
                        s
                    },
                )
            })
            .collect()
    } else {
        let rs = river::load(&a[2]);
        let nom = [695.754, -0.137, 45.764, 1.722, 1.0, 1.0];
        let sets: Vec<Vec<usize>> = (0..nsets)
            .map(|_| draw(&mut rng, river::RB.len(), |i| river::RB[i].1))
            .collect();
        let sq: Vec<Vec<f64>> = rs
            .iter()
            .map(|r| r.q.iter().map(|q| q.max(0.0).sqrt()).collect())
            .collect();
        let mut jobs = vec![];
        for s in 0..nsets {
            // same draws as rjudge, so the river and years match its "same" data sets
            let mut o: Vec<usize> = (0..rs.len()).collect();
            o.shuffle(&mut rng);
            for &r in &o[..8] {
                let _ = rng.gen_range(0..rs[r].years.len());
            }
            let mut ys = rs[o[8]].years.clone();
            ys.shuffle(&mut rng);
            jobs.push((
                s,
                river::Unit {
                    r: o[8],
                    name: rs[o[8]].id.clone(),
                    spans: ys[..8].iter().map(|y| river::span(&rs[o[8]], y.0)).collect(),
                },
            ));
        }
        jobs.par_iter()
            .map(|(s, u)| {
                let mut buf = vec![];
                judge(
                    &format!("{s},same"),
                    4,
                    &[-4.0; 6],
                    &[4.0; 6],
                    60,
                    3,
                    &sets[*s],
                    |q, b, r| {
                        let e = river::resid(
                            &rs[u.r],
                            u,
                            &river::dec(&nom, &[0, 2, 3, 1], q),
                            b,
                            &sq[u.r],
                            &mut buf,
                            r,
                        );
                        e / r.len() as f64
                    },
                )
            })
            .collect()
    };
    std::fs::write(
        &a[3],
        format!("set,bench,x,bit,before,straight,retuned\n{}", rows.concat()),
    )
    .unwrap();
    eprintln!("{} data sets, {:.0}s", rows.len(), z.elapsed().as_secs_f64());
}

/// 5 bugs from 5 different places in the code
fn draw(rng: &mut StdRng, n: usize, site: impl Fn(usize) -> u8) -> Vec<usize> {
    loop {
        let mut c: Vec<usize> = (0..n).collect();
        c.shuffle(rng);
        let (mut u, mut r) = (vec![], vec![]);
        for i in c {
            if !u.contains(&site(i)) {
                u.push(site(i));
                r.push(i);
            }
            if r.len() == M {
                return r;
            }
        }
    }
}
