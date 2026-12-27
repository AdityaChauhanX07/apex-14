//! Rivers: random sets of 5 planted bugs, every subset fitted. Units: 8 different rivers x 1 year ("varied") and 1 river x 8 years ("same").
use faultlab::{opt::*, river::*};
use rand::{rngs::StdRng, seq::SliceRandom, Rng, SeedableRng};
use rayon::prelude::*;
use std::{io::Write, sync::Mutex, time::Instant};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let rs = load(&a[1]);
    let nsets: usize = a[3].parse().unwrap();
    let m = 5usize;
    let kk: usize = a[4].parse().unwrap();
    let seed: u64 = a[5].parse().unwrap();
    let z = Instant::now();
    let limit = f64::INFINITY;
    let sets_free: [&[usize]; 7] = [
        &[],
        &[0],
        &[0, 2],
        &[0, 2, 3],
        &[0, 2, 3, 1],
        &[0, 2, 3, 1, 4],
        &[0, 2, 3, 1, 4, 5],
    ];
    let free = sets_free[kk];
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
    writeln!(f.lock().unwrap(), "set,bugs,sub,bench,unit,rmse,test,rain20").unwrap();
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
            sol[x] = go(x, &ex, 30, 2);
        }
        // second sweep: restart from any neighbour that does better
        for &x in &ord {
            let ex: Vec<Q> = (0..m).map(|i| sol[x ^ (1 << i)].0).collect();
            let c = go(x, &ex, 1, 1);
            if c.1 < sol[x].1 {
                sol[x] = c;
            }
        }
        let n = {
            let mut o = vec![];
            let mut b2 = vec![];
            resid(&rs[r], u, &nom, 0, &sq[r], &mut b2, &mut o);
            o.len() as f64
        };
        let bug = set.iter().map(|&i| RB[i].0).collect::<Vec<_>>().join("|");
        let mut out = String::new();
        let yy: i64 = u.name.rsplit_once('_').unwrap().1.parse().unwrap();
        let tu = Unit {
            r,
            name: "t".into(),
            spans: rs[r]
                .years
                .iter()
                .filter(|z| z.0 != yy)
                .step_by(3)
                .take(4)
                .map(|z| span(&rs[r], z.0))
                .collect(),
        };
        for x in 0..k {
            let p = dec(&nom, free, &sol[x].0);
            let (mut b2, mut o) = (vec![], vec![]);
            let e = resid(&rs[r], &tu, &p, mk(x), &sq[r], &mut b2, &mut o);
            let te = (e / o.len() as f64).sqrt();
            let mut v = [0.0; 2];
            for w in 0..2 {
                let mut q = p;
                if w == 1 {
                    q[5] *= 0.8;
                }
                for &(a, b, c) in &tu.spans {
                    rsim(&rs[r], a, c, &q, mk(x), &mut b2);
                    v[w] += b2[b - a..].iter().sum::<f64>();
                }
            }
            out += &format!(
                "{s},{bug},{x},{bench},{},{:.6},{te:.6},{:.4}\n",
                u.name,
                (sol[x].1 / n).sqrt(),
                v[1] / v[0] - 1.0
            );
        }
        let mut g = f.lock().unwrap();
        g.write_all(out.as_bytes()).unwrap();
        g.flush().unwrap();
        *done.lock().unwrap() += 1;
    });
    eprintln!(
        "rivers k{kk}: {}/{} jobs {:.0}s",
        done.lock().unwrap(),
        jobs.len(),
        z.elapsed().as_secs_f64()
    );
}
