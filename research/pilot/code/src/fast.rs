//! Fast allocation-free point-mass QSS lap simulator that can hold SEVERAL bugs at once (bit mask).
//! Checked against the verified single-bug copy (`sim`) for the reference and all 32 bugs.
use crate::common::{Lap, HI, LO, P6};
use apex_physics::{CarParams, GRAVITY};
use rand::{rngs::StdRng, Rng, SeedableRng};
/// (name, site): at most one bug per site may be combined.
pub const BUGS: [(&str, u8); 34] = [
    ("DragHalfMissing", 0),
    ("DragLinear", 0),
    ("DragKmh", 0),
    ("DragOmitAll", 0),
    ("DragSignBrake", 1),
    ("DragOmitBrake", 1),
    ("DownforceHalfMissing", 2),
    ("DownforceLinear", 2),
    ("DownforceSign", 2),
    ("DownforceOmitAll", 2),
    ("DownforceOmitCorner", 3),
    ("DownforceOmitLong", 3),
    ("GravityOmit", 4),
    ("GravityMoon", 4),
    ("MassLbs", 5),
    ("CircleDiamond", 6),
    ("CircleUncoupled", 6),
    ("MuSquared", 7),
    ("CurvDiameter", 8),
    ("CurvHalf", 8),
    ("LatLinearV", 8),
    ("KineticNoTwo", 9),
    ("KineticEulerV", 9),
    ("DsDouble", 9),
    ("BrakeUsesDrive", 10),
    ("BrakeUnlimited", 10),
    ("RollSign", 11),
    ("RollOmit", 11),
    ("OffByOneCurv", 12),
    ("OnePass", 13),
    ("NoBrakePass", 13),
    ("DriveNoGripLimit", 14),
    ("EngineConstForce", 15),
    ("NoRearDrive", 16),
]; // last two = physics the repo model leaves out
pub const REPO: u64 = (1 << 32) | (1 << 33);
pub fn bit(name: &str) -> u64 {
    1u64 << BUGS
        .iter()
        .position(|b| b.0 == name)
        .unwrap_or_else(|| panic!("{name}"))
}
#[derive(Clone)]
pub struct FT {
    pub name: String,
    pub n: usize,
    pub k: Vec<f64>,
    pub ds: Vec<f64>,
    pub ia: Vec<usize>,
    pub ib: Vec<usize>,
    pub w: Vec<f64>,
    pub y: Vec<f64>,
}
#[derive(Clone, Copy)]
pub struct Base {
    rho_a: f64,
    roll: f64,
    drive: f64,
    brake: f64,
    share: f64,
}
pub fn base() -> Base {
    let b = CarParams::f1_2024_calibrated();
    Base {
        rho_a: 0.5 * b.air_density * b.frontal_area,
        roll: b.rolling_resistance_force() / b.mass,
        drive: b.max_drive_force,
        brake: b.max_brake_force,
        share: b.cog_to_front / b.wheelbase + 0.08,
    }
}
impl FT {
    pub fn new(l: &Lap) -> FT {
        let sg = &l.track.segments;
        let n = sg.len();
        let tl = l.track.total_length;
        let ds = (0..n)
            .map(|i| {
                if i + 1 < n {
                    sg[i + 1].s - sg[i].s
                } else {
                    tl - sg[n - 1].s
                }
            })
            .collect();
        // same rule as apex_correlate::metrics::resample_periodic, precomputed
        let (st, m) = (&l.st, l.st.len());
        let (mut ia, mut ib, mut w) = (vec![], vec![], vec![]);
        for &q0 in &l.grid {
            let q = q0.rem_euclid(l.l);
            let (a, b, t) = if q < st[0] || q >= st[m - 1] {
                let (x0, x1) = (st[m - 1], st[0] + l.l);
                let qq = if q < st[0] { q + l.l } else { q };
                (m - 1, 0, if x1 > x0 { (qq - x0) / (x1 - x0) } else { 0.0 })
            } else {
                let i = st.partition_point(|&z| z <= q) - 1;
                (i, i + 1, (q - st[i]) / (st[i + 1] - st[i]))
            };
            ia.push(l.order[a]);
            ib.push(l.order[b]);
            w.push(t);
        }
        FT {
            name: l.name.clone(),
            n,
            k: sg.iter().map(|x| x.curvature.abs()).collect(),
            ds,
            ia,
            ib,
            w,
            y: l.meas.clone(),
        }
    }
}
/// speeds into v, returns lap time. p = lift, drag, power, grip, mass, brake
pub fn fsim(t: &FT, p: &P6, b: u64, bs: &Base, v: &mut Vec<f64>) -> f64 {
    let h = |i: u64| b >> i & 1 == 1;
    let n = t.n;
    v.resize(n, 0.0);
    let m = p[4] * if h(14) { 2.20462 } else { 1.0 };
    let g = if h(12) {
        0.0
    } else if h(13) {
        1.62
    } else {
        GRAVITY
    };
    let w = m * g;
    let mu = if h(17) { p[3] * p[3] } else { p[3] };
    let (dlin, llin, latlin) = (h(1), h(7), h(20));
    let cd = bs.rho_a
        * p[1]
        * if h(0) {
            2.0
        } else if h(2) {
            12.96
        } else if h(3) {
            0.0
        } else {
            1.0
        };
    let cl = bs.rho_a
        * p[0]
        * if h(6) {
            2.0
        } else if h(8) {
            -1.0
        } else if h(9) {
            0.0
        } else {
            1.0
        };
    let clc = if h(10) { 0.0 } else { cl };
    let cll = if h(11) { 0.0 } else { cl };
    let cf = if h(18) {
        2.0
    } else if h(19) {
        0.5
    } else {
        1.0
    };
    let roll = bs.roll
        * p[4]
        * if h(26) {
            -1.0
        } else if h(27) {
            0.0
        } else {
            1.0
        };
    let f0 = bs.drive * p[2];
    let pw = f0 * crate::V_REF;
    let (cpl, rwd) = (h(32), !h(33));
    let bc = if h(24) {
        f0
    } else if h(25) {
        f64::INFINITY
    } else {
        bs.brake * p[5]
    };
    let kof = |i: usize| {
        if h(28) {
            t.k[if i + 1 < n { i + 1 } else { 0 }]
        } else {
            t.k[i]
        }
    };
    for i in 0..n {
        let k = kof(i);
        v[i] = if k < 1e-9 {
            200.0
        } else {
            let kk = k * cf;
            let lat = |u: f64| if latlin { m * u * kk } else { m * u * u * kk };
            let grip = |u: f64| (mu * (w + clc * if llin { u } else { u * u })).max(0.0);
            if latlin || llin {
                if lat(200.0) <= grip(200.0) {
                    200.0
                } else {
                    // closed form of lat = grip, smaller positive root
                    let (a, bb, c) = match (latlin, llin) {
                        (true, true) => (0.0, m * kk - mu * clc, -mu * w),
                        (true, false) => (mu * clc, -m * kk, mu * w),
                        _ => (m * kk, -mu * clc, -mu * w),
                    };
                    let r = if a.abs() < 1e-14 {
                        -c / bb
                    } else {
                        let d = (bb * bb - 4.0 * a * c).max(0.0).sqrt();
                        if latlin {
                            let q = -0.5 * (bb - d);
                            if q.abs() > 0.0 {
                                c / q
                            } else {
                                0.5
                            }
                        } else {
                            (-bb + d) / (2.0 * a)
                        }
                    };
                    r.clamp(0.5, 200.0)
                }
            } else {
                let den = m * kk - mu * clc;
                if den <= 0.0 {
                    200.0
                } else {
                    (mu * w / den).sqrt().min(200.0).max(0.1)
                }
            }
        }
    }
    let (dia, unc, nogl) = (h(15), h(16), h(31));
    let passes = if h(29) { 1 } else { 2 };
    let dsf = if h(23) { 2.0 } else { 1.0 };
    let (k2, keu) = (h(21), h(22));
    let step = |u: f64, a: f64, ds: f64| {
        let ds = ds * dsf;
        if k2 {
            (u * u + a * ds).max(0.01).sqrt()
        } else if keu {
            (u + a * ds / u.max(1.0)).max(0.1)
        } else {
            (u * u + 2.0 * a * ds).max(0.01).sqrt()
        }
    };
    let av = |u: f64, k: f64| {
        let fg = (mu * (w + cll * if llin { u } else { u * u })).max(0.0);
        let fl = m * cf * k * if latlin { u } else { u * u };
        (
            fg,
            if unc {
                fg
            } else if dia {
                (fg - fl).max(0.0)
            } else if fl >= fg {
                0.0
            } else {
                (fg * fg - fl * fl).sqrt()
            },
        )
    };
    for _ in 0..passes {
        for i in 0..n {
            let j = if i + 1 < n { i + 1 } else { 0 };
            let u = v[i];
            let (fg, mut a) = av(u, kof(i));
            if nogl {
                a = f64::INFINITY;
            }
            if rwd {
                a = (a * bs.share).min(fg * bs.share);
            }
            let dr = cd * if dlin { u } else { u * u };
            let c = step(
                u,
                (a.min(if cpl { f0 } else { pw / u.max(1.0) }) - dr - roll) / m,
                t.ds[i],
            );
            if c < v[j] {
                v[j] = c;
            }
        }
    }
    if !h(30) {
        let sgn = if h(4) {
            -1.0
        } else if h(5) {
            0.0
        } else {
            1.0
        };
        for _ in 0..passes {
            for i in (0..n).rev() {
                let q = if i == 0 { n - 1 } else { i - 1 };
                let u = v[i];
                let (_, a) = av(u, kof(i));
                let dr = sgn * cd * if dlin { u } else { u * u };
                let c = step(u, (a.min(bc) + dr + roll) / m, t.ds[q]);
                if c < v[q] {
                    v[q] = c;
                }
            }
        }
    }
    let mut tt = 0.0;
    for i in 0..n {
        let j = if i + 1 < n { i + 1 } else { 0 };
        let va = 0.5 * (v[i] + v[j]);
        if va > 0.0 {
            tt += t.ds[i] / va;
        }
    }
    tt
}
pub struct Work {
    pub v: Vec<f64>,
    r: Vec<f64>,
    r2: Vec<f64>,
    j: Vec<Vec<f64>>,
    pub evals: usize,
}
impl Work {
    pub fn new() -> Work {
        Work {
            v: vec![],
            r: vec![],
            r2: vec![],
            j: vec![vec![]; 6],
            evals: 0,
        }
    }
}
pub fn model(t: &FT, v: &[f64], i: usize) -> f64 {
    v[t.ia[i]] + t.w[i] * (v[t.ib[i]] - v[t.ia[i]])
}
fn resid(t: &FT, p: &P6, b: u64, bs: &Base, v: &mut Vec<f64>, r: &mut Vec<f64>) -> f64 {
    fsim(t, p, b, bs, v);
    let m = t.y.len();
    r.resize(m, 0.0);
    let mut s = 0.0;
    for i in 0..m {
        let d = model(t, v, i) - t.y[i];
        let d = if d.is_finite() { d } else { 0.0 };
        r[i] = d;
        s += d * d;
    }
    s
}
fn solve(a: &mut [[f64; 7]; 6], k: usize) -> Option<[f64; 6]> {
    for i in 0..k {
        let p = (i..k).max_by(|&x, &y| a[x][i].abs().partial_cmp(&a[y][i].abs()).unwrap())?;
        if a[p][i].abs() < 1e-300 {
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
/// log-parameter LM from `ns` starts, then Nelder-Mead polish. Returns (params, rmse)
pub fn ffit(t: &FT, nom: &P6, free: &[usize], b: u64, bs: &Base, w: &mut Work, ns: usize, seed: u64) -> (P6, f64) {
    ffit_from(t, nom, free, b, bs, w, ns, seed, &[])
}
pub fn ffit_from(
    t: &FT,
    nom: &P6,
    free: &[usize],
    b: u64,
    bs: &Base,
    w: &mut Work,
    ns: usize,
    seed: u64,
    extra: &[P6],
) -> (P6, f64) {
    let (k, m) = (free.len(), t.y.len() as f64);
    let dec = |q: &[f64; 6]| {
        let mut p = *nom;
        for (a, &i) in free.iter().enumerate() {
            p[i] = (nom[i] * q[a].exp()).clamp(LO[i], HI[i]);
        }
        p
    };
    if k == 0 {
        let s = resid(t, nom, b, bs, &mut w.v, &mut w.r);
        return (*nom, (s / m).sqrt());
    }
    let mut rng = StdRng::seed_from_u64(seed);
    let mut pool: Vec<(f64, [f64; 6])> = vec![];
    for z in 0..(10 * ns + extra.len()) {
        let mut q = [0.0; 6];
        if z > 0 && z <= extra.len() {
            for a in 0..k {
                let i = free[a];
                q[a] = (extra[z - 1][i] / nom[i]).ln();
            }
        } else if z > 0 {
            for a in 0..k {
                let i = free[a];
                q[a] = rng
                    .gen_range(-1.6f64..1.3)
                    .clamp((LO[i] / nom[i]).ln(), (HI[i] / nom[i]).ln());
            }
        }
        let s = resid(t, &dec(&q), b, bs, &mut w.v, &mut w.r);
        w.evals += 1;
        pool.push((if s.is_finite() { s } else { 1e300 }, q));
    }
    let first = pool[0];
    pool.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    let mut st = vec![first];
    st.extend(pool.into_iter().take(ns.saturating_sub(1).max(1)));
    let mut best = (f64::INFINITY, [0.0; 6]);
    for s0 in st {
        let mut q = s0.1;
        let mut s = resid(t, &dec(&q), b, bs, &mut w.v, &mut w.r);
        let mut lam = 1e-2;
        for _ in 0..25 {
            for a in 0..k {
                let mut z = q;
                z[a] += 1e-4;
                let mut rj = std::mem::take(&mut w.j[a]);
                resid(t, &dec(&z), b, bs, &mut w.v, &mut rj);
                w.evals += 1;
                for (x, y) in rj.iter_mut().zip(&w.r) {
                    *x = (*x - y) / 1e-4;
                }
                w.j[a] = rj;
            }
            let mut h = [[0.0; 6]; 6];
            let mut gr = [0.0; 6];
            for a in 0..k {
                gr[a] = -w.j[a].iter().zip(&w.r).map(|(x, y)| x * y).sum::<f64>();
                for c in a..k {
                    h[a][c] = w.j[a].iter().zip(&w.j[c]).map(|(x, y)| x * y).sum();
                    h[c][a] = h[a][c];
                }
            }
            let old = s;
            let mut ok = false;
            for _ in 0..8 {
                let mut mm = [[0.0; 7]; 6];
                for a in 0..k {
                    for c in 0..k {
                        mm[a][c] = h[a][c];
                    }
                    mm[a][a] += lam * (h[a][a] + 1e-6);
                    mm[a][k] = gr[a];
                }
                if let Some(x) = solve(&mut mm, k) {
                    let mut z = q;
                    for a in 0..k {
                        z[a] += x[a].clamp(-0.6, 0.6);
                        let i = free[a];
                        z[a] = z[a].clamp((LO[i] / nom[i]).ln(), (HI[i] / nom[i]).ln());
                    }
                    let mut r2 = std::mem::take(&mut w.r2);
                    let s2 = resid(t, &dec(&z), b, bs, &mut w.v, &mut r2);
                    w.evals += 1;
                    if s2 < s {
                        std::mem::swap(&mut w.r, &mut r2);
                        w.r2 = r2;
                        q = z;
                        s = s2;
                        lam = (lam / 5.0f64).max(1e-9);
                        ok = true;
                        break;
                    }
                    w.r2 = r2;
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
    // polish (objective has kinks)
    let mut c = |q: &[f64; 6]| {
        let s = resid(t, &dec(q), b, bs, &mut w.v, &mut w.r);
        w.evals += 1;
        if s.is_finite() {
            s
        } else {
            1e300
        }
    };
    let mut sx: Vec<([f64; 6], f64)> = vec![(best.1, best.0)];
    for a in 0..k {
        let mut q = best.1;
        q[a] += 0.08;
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
        let wst = sx[k];
        let at = |f: f64| {
            let mut q = [0.0; 6];
            for a in 0..k {
                q[a] = cen[a] + f * (wst.0[a] - cen[a]);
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
    (dec(&sx[0].0), (sx[0].1 / m).sqrt())
}
