#![allow(dead_code)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum B {
    None,
    PsNoSquare,
    PsNoTanh,
    EsHalf,
    EsFull,
    EsNone,
    PercInverted,
    PercNone,
    PercExp,
    PercLeak,
    Split50,
    SplitSwap,
    UhLinear,
    Uh2Short,
    UhDelay,
    ExchSign,
    ExchNone,
    ExchLinear,
    ExchOnlyRouting,
    QrExp,
    QrLinear,
    PetDouble,
    PetSeasonFlip,
    PetFahrenheit,
    RainLag,
    NoNetting,
    RainDoubleCount,
    OutputHalf,
    StoreNoCap,
}
use B::*;
const ALL: &[B] = &[
    None,
    PsNoSquare,
    PsNoTanh,
    EsHalf,
    EsFull,
    EsNone,
    PercInverted,
    PercNone,
    PercExp,
    PercLeak,
    Split50,
    SplitSwap,
    UhLinear,
    Uh2Short,
    UhDelay,
    ExchSign,
    ExchNone,
    ExchLinear,
    ExchOnlyRouting,
    QrExp,
    QrLinear,
    PetDouble,
    PetSeasonFlip,
    PetFahrenheit,
    RainLag,
    NoNetting,
    RainDoubleCount,
    OutputHalf,
    StoreNoCap,
];
struct Basin {
    id: String,
    p: Vec<f64>,
    e: Vec<f64>,
    ef: Vec<f64>,
    q: Vec<f64>,
    cal: Vec<bool>,
    tst: Vec<bool>,
}
fn uh(x4: f64, f: B) -> (Vec<f64>, Vec<f64>) {
    let ex = if f == UhLinear { 1.0 } else { 2.5 };
    let m2 = if f == Uh2Short { 1.0 } else { 2.0 };
    let s1 = |t: f64| {
        if t <= 0.0 {
            0.0
        } else if t < x4 {
            (t / x4).powf(ex)
        } else {
            1.0
        }
    };
    let x = x4 * m2 / 2.0;
    let s2 = |t: f64| {
        if t <= 0.0 {
            0.0
        } else if t <= x {
            0.5 * (t / x).powf(ex)
        } else if t < 2.0 * x {
            1.0 - 0.5 * (2.0 - t / x).powf(ex)
        } else {
            1.0
        }
    };
    let (n1, n2) = (x4.ceil() as usize, (2.0 * x).ceil() as usize);
    (
        (1..=n1.max(1)).map(|j| s1(j as f64) - s1(j as f64 - 1.0)).collect(),
        (1..=n2.max(1)).map(|j| s2(j as f64) - s2(j as f64 - 1.0)).collect(),
    )
}
/// params: x1, x2, x3, x4, pet mult, rain mult
fn sim(b: &Basin, x: &[f64; 6], f: B) -> Vec<f64> {
    let (x1, x2, x3, x4) = (x[0], x[1], x[2], x[3]);
    let n = b.p.len();
    let (u1, u2) = uh(x4, f);
    let (mut h1, mut h2) = (vec![0.0; u1.len() + 1], vec![0.0; u2.len() + 1]);
    let (mut s, mut r) = (0.5 * x1, 0.5 * x3);
    let mut out = vec![0.0; n];
    let mut dq = 0.0;
    for t in 0..n {
        let p = if f == RainLag {
            if t > 0 {
                b.p[t - 1]
            } else {
                0.0
            }
        } else {
            b.p[t]
        } * x[5];
        let e = match f {
            PetDouble => 2.0 * b.e[t],
            PetFahrenheit => b.ef[t],
            PetSeasonFlip => b.e[(t + 182) % n],
            _ => b.e[t],
        } * x[4];
        let (pn, en) = if f == NoNetting {
            (p, e)
        } else if p >= e {
            (p - e, 0.0)
        } else {
            (0.0, e - p)
        };
        let sr = (s / x1).min(if f == StoreNoCap { 9.0 } else { 1.0 });
        let ps = if pn > 0.0 {
            let w = (pn / x1).min(13.0).tanh();
            let v = if f == PsNoTanh {
                pn * (1.0 - sr * sr)
            } else if f == PsNoSquare {
                x1 * (1.0 - sr) * w / (1.0 + sr * w)
            } else {
                x1 * (1.0 - sr * sr) * w / (1.0 + sr * w)
            };
            v.clamp(if f == StoreNoCap { -s } else { 0.0 }, pn)
        } else {
            0.0
        };
        let es = if en > 0.0 {
            let w = (en / x1).min(13.0).tanh();
            match f {
                EsFull => en.min(s),
                EsNone => 0.0,
                EsHalf => s * (1.0 - sr).max(0.0) * w / (1.0 + (1.0 - sr) * w),
                _ => s * (2.0 - sr) * w / (1.0 + (1.0 - sr) * w),
            }
        } else {
            0.0
        };
        s = (s - es + ps).max(0.0);
        let c = if f == PercInverted { 9.0 / 4.0 } else { 4.0 / 9.0 };
        let z = (c * s / x1).powi(4);
        let pc = match f {
            PercNone => 0.0,
            PercExp => s * (1.0 - 1.0 / (1.0 + z).sqrt()),
            _ => s * (1.0 - 1.0 / (1.0 + z).sqrt().sqrt()),
        };
        s = (s - pc * if f == PercLeak { 2.0 } else { 1.0 }).max(0.0);
        let pr = pc + if f == RainDoubleCount { pn } else { pn - ps };
        let a = match f {
            Split50 => 0.5,
            SplitSwap => 0.1,
            _ => 0.9,
        };
        let (k1, k2) = (u1.len(), u2.len());
        for j in 0..k1 {
            h1[j] = h1[j + 1] + u1[j] * pr * a;
        }
        for j in 0..k2 {
            h2[j] = h2[j + 1] + u2[j] * pr * (1.0 - a);
        }
        let rr = (r / x3).max(0.0);
        let fx = match f {
            ExchNone => 0.0,
            ExchSign => -x2 * rr.powf(3.5),
            ExchLinear => x2 * rr,
            _ => x2 * rr * rr * rr * rr.sqrt(),
        };
        r = (r + h1[0] + fx).max(0.0);
        let y = (r / x3).powi(4);
        let qr = match f {
            QrExp => r * (1.0 - 1.0 / (1.0 + y).sqrt()),
            QrLinear => r * (1.0 / x3).min(1.0) * 5.0f64.min(x3),
            _ => r * (1.0 - 1.0 / (1.0 + y).sqrt().sqrt()),
        }
        .min(r);
        r -= qr;
        let qd = (h2[0] + if f == ExchOnlyRouting { 0.0 } else { fx }).max(0.0);
        let mut q = qr + qd;
        if f == OutputHalf {
            q *= 0.5;
        }
        if f == UhDelay {
            let o = dq;
            dq = q;
            q = o;
        }
        out[t] = q;
    }
    out
}

use faultlab::river::*;
use std::time::Instant;
fn main() {
    let rs = load(&std::env::args().nth(1).unwrap());
    let mut worst = 0.0f64;
    let mut n = 0;
    let mut buf = vec![];
    for r in rs.iter() {
        let l = r.p.len();
        let bb = Basin {
            id: r.id.clone(),
            p: r.p.clone(),
            e: r.e.clone(),
            ef: r.ef.clone(),
            q: r.q.clone(),
            cal: vec![],
            tst: vec![],
        };
        for x in [
            [350.0, 0.0, 90.0, 1.7, 1.0, 1.0],
            [900.0, -2.5, 40.0, 3.4, 1.1, 0.9],
            [120.0, 1.8, 200.0, 0.8, 0.9, 1.1],
        ] {
            for &f in ALL {
                let nm = format!("{f:?}");
                let m = if f == B::None {
                    0
                } else {
                    1u64 << RB.iter().position(|b| b.0 == nm).unwrap()
                };
                let o = sim(&bb, &x, f);
                rsim(r, 0, l, &x, m, &mut buf);
                let d = o
                    .iter()
                    .zip(&buf)
                    .map(|(a, b)| {
                        if a.is_finite() && b.is_finite() {
                            (a - b).abs()
                        } else if a.is_finite() != b.is_finite() {
                            9.0
                        } else {
                            0.0
                        }
                    })
                    .fold(0.0, f64::max);
                if d > 1e-7 {
                    println!("DIFF {} {nm} {d:.2e}", r.id);
                }
                worst = worst.max(d);
                n += 1;
            }
        }
    }
    println!(
        "rivers {} ; {n} river x bug x setting runs, max flow difference {worst:.2e} mm/day",
        rs.len()
    );
    for r in &rs {
        print!("{}:{} ", r.id, r.years.len());
    }
    println!();
    let z = Instant::now();
    for _ in 0..2000 {
        rsim(&rs[0], 0, 730, &NOM, 0, &mut buf);
    }
    println!("730-day run {:.1} us", z.elapsed().as_secs_f64() * 1e6 / 2000.0);
}
