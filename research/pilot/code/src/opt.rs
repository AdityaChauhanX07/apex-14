//! Generic small least-squares search: random pool + given starts -> LM -> Nelder-Mead polish. Works in a transformed space with box bounds.
use rand::{rngs::StdRng, Rng, SeedableRng};
pub type Q = [f64; 6];
fn solve(a: &mut [[f64; 7]; 6], k: usize) -> Option<Q> {
    for i in 0..k {
        let p = (i..k).max_by(|&x, &y| {
            a[x][i]
                .abs()
                .partial_cmp(&a[y][i].abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })?;
        if !(a[p][i].abs() > 1e-300) {
            return None;
        }
        a.swap(i, p);
        for q in 0..k {
            if q != i {
                let f = a[q][i] / a[i][i];
                for c in i..=k {
                    a[q][c] -= f * a[i][c];
                }
            }
        }
    }
    let mut x = [0.0; 6];
    for i in 0..k {
        x[i] = a[i][k] / a[i][i];
    }
    Some(x)
}
/// f(q, residual buffer) -> sum of squares. Returns (best q, sse)
pub fn search<F: FnMut(&Q, &mut Vec<f64>) -> f64>(
    k: usize,
    lo: &Q,
    hi: &Q,
    extra: &[Q],
    pool: usize,
    ns: usize,
    seed: u64,
    mut f: F,
) -> (Q, f64) {
    let mut r: Vec<f64> = vec![];
    let mut r2: Vec<f64> = vec![];
    let mut j: Vec<Vec<f64>> = vec![vec![]; k];
    if k == 0 {
        let s = f(&[0.0; 6], &mut r);
        return ([0.0; 6], s);
    }
    let cl = |q: &mut Q| {
        for a in 0..k {
            q[a] = q[a].clamp(lo[a], hi[a]);
        }
    };
    let mut rng = StdRng::seed_from_u64(seed);
    let mut ps: Vec<(f64, Q)> = vec![];
    let fin = |s: f64| if s.is_finite() { s } else { 1e300 };
    for z in 0..pool + extra.len() {
        let mut q = [0.0; 6];
        if z > 0 && z <= extra.len() {
            q = extra[z - 1];
        } else if z > 0 {
            for a in 0..k {
                q[a] = rng.gen_range(-1.5..1.5);
            }
        }
        cl(&mut q);
        let s = fin(f(&q, &mut r));
        ps.push((s, q));
    }
    let first = ps[0];
    ps.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    let mut st = vec![first];
    st.extend(ps.into_iter().take(ns));
    let mut best = (f64::INFINITY, [0.0; 6]);
    for s0 in st {
        let mut q = s0.1;
        let mut s = fin(f(&q, &mut r));
        let mut lam = 1e-2;
        for _ in 0..25 {
            for a in 0..k {
                let mut z = q;
                let h = if z[a] + 1e-4 > hi[a] { -1e-4 } else { 1e-4 };
                z[a] += h;
                f(&z, &mut j[a]);
                for (x, y) in j[a].iter_mut().zip(&r) {
                    *x = (*x - y) / h;
                }
            }
            let mut h = [[0.0; 6]; 6];
            let mut g = [0.0; 6];
            for a in 0..k {
                g[a] = -j[a].iter().zip(&r).map(|(x, y)| x * y).sum::<f64>();
                for c in a..k {
                    h[a][c] = j[a].iter().zip(&j[c]).map(|(x, y)| x * y).sum();
                    h[c][a] = h[a][c];
                }
            }
            let old = s;
            let mut ok = false;
            for _ in 0..8 {
                let mut m = [[0.0; 7]; 6];
                for a in 0..k {
                    for c in 0..k {
                        m[a][c] = h[a][c];
                    }
                    m[a][a] += lam * (h[a][a] + 1e-9);
                    m[a][k] = g[a];
                }
                if let Some(x) = solve(&mut m, k) {
                    let mut z = q;
                    for a in 0..k {
                        z[a] += if x[a].is_finite() { x[a].clamp(-0.7, 0.7) } else { 0.0 };
                    }
                    cl(&mut z);
                    let s2 = fin(f(&z, &mut r2));
                    if s2 < s {
                        std::mem::swap(&mut r, &mut r2);
                        q = z;
                        s = s2;
                        lam = (lam / 5.0f64).max(1e-9);
                        ok = true;
                        break;
                    }
                }
                lam *= 5.0;
            }
            if !ok || old - s < 1e-6 * old {
                break;
            }
        }
        if s < best.0 {
            best = (s, q);
        }
    }
    let mut c = |q: &Q| fin(f(q, &mut r));
    let mut sx: Vec<(Q, f64)> = vec![(best.1, best.0)];
    for a in 0..k {
        let mut q = best.1;
        q[a] += if q[a] + 0.12 > hi[a] { -0.12 } else { 0.12 };
        let s = c(&q);
        sx.push((q, s));
    }
    for _ in 0..30 * k {
        sx.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
        if sx[k].1 - sx[0].1 < 1e-6 * sx[0].1 {
            break;
        }
        let mut cen = [0.0; 6];
        for a in 0..k {
            cen[a] = sx[..k].iter().map(|s| s.0[a]).sum::<f64>() / k as f64;
        }
        let w = sx[k];
        let at = |m: f64| {
            let mut q = [0.0; 6];
            for a in 0..k {
                q[a] = (cen[a] + m * (w.0[a] - cen[a])).clamp(lo[a], hi[a]);
            }
            q
        };
        let q = at(-1.0);
        let rf = (q, c(&q));
        if rf.1 < sx[0].1 {
            let q = at(-2.0);
            let e = (q, c(&q));
            sx[k] = if e.1 < rf.1 { e } else { rf };
        } else if rf.1 < sx[k - 1].1 {
            sx[k] = rf;
        } else {
            let q = at(0.5);
            let e = (q, c(&q));
            if e.1 < sx[k].1 {
                sx[k] = e;
            } else {
                let b0 = sx[0].0;
                for i in 1..=k {
                    for a in 0..k {
                        sx[i].0[a] = 0.5 * (sx[i].0[a] + b0[a]);
                    }
                    let q = sx[i].0;
                    sx[i].1 = c(&q);
                }
            }
        }
    }
    sx.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
    sx[0]
}
