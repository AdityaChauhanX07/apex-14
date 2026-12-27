//! GR4J daily river-flow model that can hold several bugs at once (bit mask). Same equations as the checked single-bug version.
pub const RB: [(&str, u8); 28] = [
    ("PsNoSquare", 0),
    ("PsNoTanh", 0),
    ("EsHalf", 1),
    ("EsFull", 1),
    ("EsNone", 1),
    ("PercInverted", 2),
    ("PercNone", 2),
    ("PercExp", 2),
    ("PercLeak", 3),
    ("Split50", 4),
    ("SplitSwap", 4),
    ("UhLinear", 5),
    ("Uh2Short", 6),
    ("UhDelay", 7),
    ("ExchSign", 8),
    ("ExchNone", 8),
    ("ExchLinear", 8),
    ("ExchOnlyRouting", 9),
    ("QrExp", 10),
    ("QrLinear", 10),
    ("PetDouble", 11),
    ("PetSeasonFlip", 11),
    ("PetFahrenheit", 11),
    ("RainLag", 12),
    ("NoNetting", 13),
    ("RainDoubleCount", 14),
    ("OutputHalf", 15),
    ("StoreNoCap", 16),
];
pub struct Riv {
    pub id: String,
    pub yr: Vec<i64>,
    pub p: Vec<f64>,
    pub e: Vec<f64>,
    pub ef: Vec<f64>,
    pub q: Vec<f64>,
    pub years: Vec<(i64, f64)>,
}
pub fn load(dir: &str) -> Vec<Riv> {
    let mut fs: Vec<_> = std::fs::read_dir(dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().map(|x| x == "csv").unwrap_or(false))
        .collect();
    fs.sort();
    fs.iter()
        .map(|p| {
            let t = std::fs::read_to_string(p).unwrap();
            let mut v: Vec<Vec<f64>> = vec![vec![]; 5];
            for l in t.lines().skip(1) {
                for (i, x) in l.split(',').enumerate() {
                    v[i].push(x.parse().unwrap());
                }
            }
            let mut ys: Vec<(i64, f64, usize, usize)> = vec![];
            for i in 0..v[0].len() {
                let y = v[0][i] as i64;
                let ok = (v[4][i] >= 0.0) as usize;
                match ys.iter_mut().find(|z| z.0 == y) {
                    Some(z) => {
                        z.1 += v[1][i];
                        z.2 += 1;
                        z.3 += ok;
                    }
                    _ => ys.push((y, v[1][i], 1, ok)),
                }
            }
            let y0 = ys[0].0;
            Riv {
                id: p.file_stem().unwrap().to_str().unwrap().into(),
                years: ys
                    .iter()
                    .filter(|z| z.2 > 360 && z.3 > 350 && z.0 > y0)
                    .map(|z| (z.0, z.1))
                    .collect(),
                yr: v[0].iter().map(|y| *y as i64).collect(),
                p: v[1].clone(),
                e: v[2].clone(),
                ef: v[3].clone(),
                q: v[4].clone(),
            }
        })
        .collect()
}
/// simulate days a..b (states start half full at a). x = x1,x2,x3,x4,pet mult,rain mult
pub fn rsim(r: &Riv, a: usize, b: usize, x: &[f64; 6], m: u64, out: &mut Vec<f64>) {
    let h = |i: u64| m >> i & 1 == 1;
    let (x1, x2, x3, x4) = (x[0], x[1], x[2], x[3]);
    let n = r.p.len();
    out.clear();
    let ex = if h(11) { 1.0 } else { 2.5 };
    let m2 = if h(12) { 1.0 } else { 2.0 };
    let s1 = |t: f64| {
        if t <= 0.0 {
            0.0
        } else if t < x4 {
            (t / x4).powf(ex)
        } else {
            1.0
        }
    };
    let xx = x4 * m2 / 2.0;
    let s2 = |t: f64| {
        if t <= 0.0 {
            0.0
        } else if t <= xx {
            0.5 * (t / xx).powf(ex)
        } else if t < 2.0 * xx {
            1.0 - 0.5 * (2.0 - t / xx).powf(ex)
        } else {
            1.0
        }
    };
    let (k1, k2) = ((x4.ceil() as usize).max(1), ((2.0 * xx).ceil() as usize).max(1));
    let (mut u1, mut u2, mut h1, mut h2) = ([0.0f64; 32], [0.0f64; 32], [0.0f64; 33], [0.0f64; 33]);
    for j in 0..k1 {
        u1[j] = s1(j as f64 + 1.0) - s1(j as f64);
    }
    for j in 0..k2 {
        u2[j] = s2(j as f64 + 1.0) - s2(j as f64);
    }
    let (mut s, mut rr0) = (0.5 * x1, 0.5 * x3);
    let mut dq = 0.0;
    let ix1 = 1.0 / x1;
    let ix3 = 1.0 / x3;
    let c = if h(5) { 9.0 / 4.0 } else { 4.0 / 9.0 };
    let aa = if h(9) {
        0.5
    } else if h(10) {
        0.1
    } else {
        0.9
    };
    for t in a..b {
        let p = if h(23) {
            if t > 0 {
                r.p[t - 1]
            } else {
                0.0
            }
        } else {
            r.p[t]
        } * x[5];
        let e = if h(20) {
            2.0 * r.e[t]
        } else if h(21) {
            r.e[(t + 182) % n]
        } else if h(22) {
            r.ef[t]
        } else {
            r.e[t]
        } * x[4];
        let (pn, en) = if h(24) {
            (p, e)
        } else if p >= e {
            (p - e, 0.0)
        } else {
            (0.0, e - p)
        };
        let sr = (s * ix1).min(if h(27) { 9.0 } else { 1.0 });
        let ps = if pn > 0.0 {
            let w = (pn * ix1).min(13.0).tanh();
            let v = if h(1) {
                pn * (1.0 - sr * sr)
            } else if h(0) {
                x1 * (1.0 - sr) * w / (1.0 + sr * w)
            } else {
                x1 * (1.0 - sr * sr) * w / (1.0 + sr * w)
            };
            v.clamp(if h(27) { -s } else { 0.0 }, pn)
        } else {
            0.0
        };
        let es = if en > 0.0 {
            if h(3) {
                en.min(s)
            } else if h(4) {
                0.0
            } else {
                let w = (en * ix1).min(13.0).tanh();
                if h(2) {
                    s * (1.0 - sr).max(0.0) * w / (1.0 + (1.0 - sr) * w)
                } else {
                    s * (2.0 - sr) * w / (1.0 + (1.0 - sr) * w)
                }
            }
        } else {
            0.0
        };
        s = (s - es + ps).max(0.0);
        let z = c * s * ix1;
        let z = z * z * z * z;
        let pc = if h(6) {
            0.0
        } else if h(7) {
            s * (1.0 - 1.0 / (1.0 + z).sqrt())
        } else {
            s * (1.0 - 1.0 / (1.0 + z).sqrt().sqrt())
        };
        s = (s - pc * if h(8) { 2.0 } else { 1.0 }).max(0.0);
        let pr = pc + if h(25) { pn } else { pn - ps };
        for j in 0..k1 {
            h1[j] = h1[j + 1] + u1[j] * pr * aa;
        }
        for j in 0..k2 {
            h2[j] = h2[j + 1] + u2[j] * pr * (1.0 - aa);
        }
        let rr = (rr0 * ix3).max(0.0);
        let fx = if h(15) {
            0.0
        } else if h(14) {
            -x2 * rr * rr * rr * rr.sqrt()
        } else if h(16) {
            x2 * rr
        } else {
            x2 * rr * rr * rr * rr.sqrt()
        };
        rr0 = (rr0 + h1[0] + fx).max(0.0);
        let y = rr0 * ix3;
        let y = y * y * y * y;
        let qr = (if h(18) {
            rr0 * (1.0 - 1.0 / (1.0 + y).sqrt())
        } else if h(19) {
            rr0 * ix3.min(1.0) * 5.0f64.min(x3)
        } else {
            rr0 * (1.0 - 1.0 / (1.0 + y).sqrt().sqrt())
        })
        .min(rr0);
        rr0 -= qr;
        let qd = (h2[0] + if h(17) { 0.0 } else { fx }).max(0.0);
        let mut q = qr + qd;
        if h(26) {
            q *= 0.5;
        }
        if h(13) {
            let o = dq;
            dq = q;
            q = o;
        }
        out.push(q);
    }
}
pub const NOM: [f64; 6] = [350.0, 0.0, 90.0, 1.7, 1.0, 1.0];
pub fn dec(nom: &[f64; 6], free: &[usize], u: &[f64; 6]) -> [f64; 6] {
    let mut x = *nom;
    for (k, &i) in free.iter().enumerate() {
        x[i] = if i == 1 {
            (nom[1] + 5.0 * u[k]).clamp(-15.0, 15.0)
        } else {
            nom[i] * u[k].exp()
        };
    }
    x[0] = x[0].clamp(10.0, 5000.0);
    x[2] = x[2].clamp(1.0, 1500.0);
    x[3] = x[3].clamp(0.5, 12.0);
    x[4] = x[4].clamp(0.3, 2.5);
    x[5] = x[5].clamp(0.5, 1.8);
    x
}
/// one unit = one river + a set of scored years; each scored year is run with one warm-up year before it
pub struct Unit {
    pub r: usize,
    pub name: String,
    pub spans: Vec<(usize, usize, usize)>,
}
pub fn span(r: &Riv, y: i64) -> (usize, usize, usize) {
    let s = r.yr.iter().position(|z| *z == y).unwrap();
    let e = r.yr.iter().rposition(|z| *z == y).unwrap() + 1;
    (s.saturating_sub(365), s, e)
}
pub fn resid(r: &Riv, u: &Unit, x: &[f64; 6], m: u64, sq: &[f64], buf: &mut Vec<f64>, out: &mut Vec<f64>) -> f64 {
    out.clear();
    let mut s = 0.0;
    for &(a, b, c) in &u.spans {
        rsim(r, a, c, x, m, buf);
        for t in b..c {
            if r.q[t] >= 0.0 {
                let d = buf[t - a].max(0.0).sqrt() - sq[t];
                out.push(d);
                s += d * d;
            }
        }
    }
    s
}
