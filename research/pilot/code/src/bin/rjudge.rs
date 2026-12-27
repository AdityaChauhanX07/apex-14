//! Rivers: how does the WAY a fix is judged matter? For every pair (bugs x, same bugs minus one) record the error
//! (a) before the fix, tuned  (b) right after the fix, settings left as they were  (c) after the fix, re-tuned.
use faultlab::{opt::*, river::*};
use rand::{rngs::StdRng, seq::SliceRandom, Rng, SeedableRng};
use rayon::prelude::*;
use std::{io::Write, sync::Mutex, time::Instant};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let rs = load(&a[1]);
    let nsets: usize = a[3].parse().unwrap();
    let m = 5usize;
    let seed: u64 = a[4].parse().unwrap();
    let z = Instant::now();
    let limit = f64::INFINITY;
    let free: &[usize] = &[0, 2, 3, 1];
    let (lo, hi) = ([-4.0; 6], [4.0; 6]);
    let nom = [695.754, -0.137, 45.764, 1.722, 1.0, 1.0];
    let sq: Vec<Vec<f64>> = rs
        .iter()
        .map(|r| r.q.iter().map(|q| q.max(0.0).sqrt()).collect())
        .collect();
    let mut rng = StdRng::seed_from_u64(seed);
    let sets: Vec<Vec<usize>> = (0..nsets)
        .map(|_| loop {
            let mut c: Vec<usize> = (0..RB.len()).collect();
            c.shuffle(&mut rng);
            let (mut u, mut r) = (vec![], vec![]);
            for i in c {
                if !u.contains(&RB[i].1) {
                    u.push(RB[i].1);
                    r.push(i);
                }
                if r.len() == m {
                    break;
                }
            }
            if r.len() == m {
                break r;
            }
        })
        .collect();
    let mut jobs: Vec<(usize, &str, Unit)> = vec![];
    for s in 0..nsets {
        let mut o: Vec<usize> = (0..rs.len()).collect();
        o.shuffle(&mut rng);
        for &r in &o[..8] {
            let y = rs[r].years[rng.gen_range(0..rs[r].years.len())].0;
            jobs.push((
                s,
                "varied",
                Unit {
                    r,
                    name: format!("{}_{y}", rs[r].id),
                    spans: vec![span(&rs[r], y)],
                },
            ));
        }
        let r = o[8];
        let mut ys = rs[r].years.clone();
        ys.shuffle(&mut rng);
        for y in &ys[..8] {
            jobs.push((
                s,
                "same",
                Unit {
                    r,
                    name: format!("{}_{}", rs[r].id, y.0),
                    spans: vec![span(&rs[r], y.0)],
                },
            ));
        }
    }
    let f = Mutex::new(std::io::BufWriter::new(std::fs::File::create(&a[2]).unwrap()));
    writeln!(f.lock().unwrap(), "set,bench,unit,x,bit,before,straight,retuned").unwrap();
    let done = Mutex::new(0);
    jobs.par_iter().for_each(|(s, bench, u)| {
        if z.elapsed().as_secs_f64() > limit {
            return;
        }
        let set = &sets[*s];
        let k = 1usize << m;
        let r = u.r;
        let mk = |x: usize| (0..m).filter(|i| x >> i & 1 == 1).fold(0u64, |b, i| b | 1u64 << set[i]);
        let mut buf = vec![];
        let mut sol = vec![([0.0; 6], f64::INFINITY); k];
        let mut ord: Vec<usize> = (0..k).collect();
        ord.sort_by_key(|x| x.count_ones());
        {
            let mut go = |x: usize, ex: &[Q], pool: usize, ns: usize| {
                search(free.len(), &lo, &hi, ex, pool, ns, 7 + x as u64, |q, out| {
                    resid(&rs[r], u, &dec(&nom, free, q), mk(x), &sq[r], &mut buf, out)
                })
            };
            for &x in &ord {
                let ex: Vec<Q> = (0..m)
                    .filter(|i| x >> i & 1 == 1)
                    .map(|i| sol[x ^ (1 << i)].0)
                    .collect();
                sol[x] = go(x, &ex, 60, 3);
            }
            for _ in 0..2 {
                for &x in &ord {
                    let ex: Vec<Q> = (0..m).map(|i| sol[x ^ (1 << i)].0).collect();
                    let c = go(x, &ex, 1, 1);
                    if c.1 < sol[x].1 {
                        sol[x] = c;
                    }
                }
            }
        }
        let mut out = String::new();
        for x in 1..k {
            for i in 0..m {
                if x >> i & 1 == 0 {
                    continue;
                }
                let y = x ^ (1 << i);
                let (mut b2, mut o) = (vec![], vec![]);
                let e = resid(&rs[r], u, &dec(&nom, free, &sol[x].0), mk(y), &sq[r], &mut b2, &mut o);
                let n = o.len() as f64;
                out += &format!(
                    "{s},{bench},{},{x},{i},{:.6},{:.6},{:.6}\n",
                    u.name,
                    (sol[x].1 / n).sqrt(),
                    (e / n).sqrt(),
                    (sol[y].1 / n).sqrt()
                );
            }
        }
        let mut g = f.lock().unwrap();
        g.write_all(out.as_bytes()).unwrap();
        g.flush().unwrap();
        *done.lock().unwrap() += 1;
    });
    eprintln!(
        "{}/{} jobs {:.0}s",
        done.lock().unwrap(),
        jobs.len(),
        z.elapsed().as_secs_f64()
    );
}
