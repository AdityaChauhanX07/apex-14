//! GR4J river-flow model (Perrin et al. 2003) with evaporation worked out from temperature (Oudin et al. 2005).
use crate::{places::*, Bugs, Model, Scale, Settings, K, L, V};

pub const SETTINGS: Settings = Settings {
    names: &["x1", "x2", "x3", "x4"],
    untuned: [350.0, 0.0, 90.0, 1.7, 0.0],
    low: [10.0, -20.0, 1.0, 0.5, 0.0],
    high: [5000.0, 20.0, 1000.0, 20.0, 0.0],
    scale: [Scale::Log, Scale::Both, Scale::Log, Scale::Log, Scale::Plain(1.0)],
};
/// how full the soil store and the routing store are on the first day
const START: (f64, f64) = (0.3, 0.5);

/// one river, all its days
pub struct River {
    pub name: String,
    /// latitude in radians
    pub lat: f64,
    /// water year, day of the calendar year, rain (mm), temperature (C), flow (mm, NaN if missing)
    pub year: Vec<i32>,
    pub day: Vec<f64>,
    pub rain: Vec<f64>,
    pub warmth: Vec<f64>,
    pub flow: Vec<f64>,
}

/// one water year of a river with the years before it that fill the stores, for one version
pub struct Rivers {
    /// net rain and net demand of each day
    net: Vec<(f64, f64)>,
    /// days that are scored
    scored: Vec<bool>,
    len: usize,
    bugs: Bugs,
    fine: bool,
}

/// days of the scored year with a measured flow, and the square root of that flow
pub fn measured(r: &River, year: i32) -> Vec<f64> {
    (0..r.year.len()).filter(|&i| r.year[i] == year && r.flow[i] >= 0.0).map(|i| r.flow[i].sqrt()).collect()
}

impl Rivers {
    #[allow(non_snake_case)]
    pub fn new(r: &River, year: i32, warm_up: i32, bugs: Bugs) -> Rivers {
        let b = &bugs.0;
        let days: Vec<usize> = (0..r.year.len()).filter(|&i| (year - warm_up..=year).contains(&r.year[i])).collect();
        assert!(r.year[days[0]] == year - warm_up, "{} has no {} years before {year}", r.name, warm_up);
        let mut fine = true;
        // sunlight above the atmosphere depends on the day of the year only
        let above: Vec<f64> = (0..=366)
            .map(|J| {
                let J = J as f64;
                let dec = W01(b[0], J);
                let ws = W02(b[1], dec, r.lat);
                let dr = W03(b[2], J);
                let Ra = W04(b[3], dec, dr, r.lat, ws);
                fine &= (dec + ws + dr + Ra).is_finite();
                Ra
            })
            .collect();
        let net: Vec<(f64, f64)> = days
            .iter()
            .map(|&i| {
                let E = W05(b[4], above[r.day[i] as usize], r.warmth[i]);
                let (Pn, En) = W06(b[5], E, r.rain[i]);
                fine &= (E + Pn + En).is_finite();
                (Pn, En)
            })
            .collect();
        let scored: Vec<bool> = days.iter().map(|&i| r.year[i] == year && r.flow[i] >= 0.0).collect();
        Rivers { net, len: scored.iter().filter(|s| **s).count(), scored, bugs, fine }
    }

    /// share of the water that arrives 1, 2, ... days later, for eight values of x4
    fn delays(&self, x4: V) -> ([V; 21], usize, [V; 41], usize) {
        let (mut u1, mut u2) = ([[0.0f64; L]; 21], [[0.0f64; L]; 41]);
        let (mut n1, mut n2) = (1, 1);
        for (l, &x4) in x4.to_array().iter().enumerate() {
            let s1 = |t: usize| if t == 0 { 0.0 } else if t as f64 >= x4 { 1.0 } else { W14(self.bugs.0[13], t as f64, x4) };
            let s2 = |t: usize| if t == 0 { 0.0 } else if t as f64 >= 2.0 * x4 { 1.0 } else { W15(self.bugs.0[14], t as f64, x4) };
            let (a, b) = (x4.ceil() as usize, (2.0 * x4).ceil() as usize);
            (0..a).for_each(|j| u1[j][l] = s1(j + 1) - s1(j));
            (0..b).for_each(|j| u2[j][l] = s2(j + 1) - s2(j));
            (n1, n2) = (n1.max(a), n2.max(b));
        }
        (u1.map(V::from), n1, u2.map(V::from), n2)
    }
}

impl Model for Rivers {
    fn len(&self) -> usize {
        self.len
    }

    #[allow(non_snake_case)]
    fn run(&self, x: &[V; K], out: &mut Vec<V>, _: &mut Vec<V>) -> V {
        let b = &self.bugs.0;
        let zero = V::splat(0.0);
        let [x1, x2, x3, x4, _] = *x;
        let (u1, n1, u2, n2) = self.delays(x4);
        let (mut slow, mut fast) = ([zero; 22], [zero; 42]);
        let (mut S, mut R) = (START.0 * x1, START.1 * x3);
        let mut check = V::splat(if self.fine { 0.0 } else { f64::NAN });
        out.clear();
        for (&(Pn, En), &scored) in self.net.iter().zip(&self.scored) {
            // on a day without net rain or demand the equation gives exactly zero, whatever the bug
            let Ps = if Pn == 0.0 { zero } else { W07(b[6], Pn, S, x1) };
            let Es = if En == 0.0 { zero } else { W08(b[7], En, S, x1) };
            let full = W09(b[8], Es, Ps, S).fast_max(zero);
            let Pc = W10(b[9], full, x1);
            S = W11(b[10], Pc, full).fast_max(zero);
            let Pr = W12(b[11], Pc, Pn, Ps);
            let (U9, U1) = W13(b[12], Pr);
            (0..n1).for_each(|j| slow[j] = slow[j + 1] + U9 * u1[j]);
            (0..n2).for_each(|j| fast[j] = fast[j + 1] + U1 * u2[j]);
            let (Q9, Q1) = (slow[0], fast[0]);
            let F = W16(b[15], R, x2, x3);
            let full_r = W17(b[16], F, Q9, R);
            let Qr = W18(b[17], full_r, x3);
            R = W19(b[18], Qr, full_r).fast_max(zero);
            let Qd = W20(b[19], F, Q1);
            let Q = W21(b[20], Qd, Qr);
            check += (Ps + Es + full + Pc + S + Pr + Q9 + Q1 + F + full_r + Qr + R + Qd + Q) * 0.0;
            if scored {
                out.push(Q.fast_max(zero).sqrt());
            }
        }
        check
    }
}
