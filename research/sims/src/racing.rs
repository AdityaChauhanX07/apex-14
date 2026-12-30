//! apex-14's point-mass lap simulator (crates/apex-physics/src/qss.rs), rebuilt from the listed equations.
use crate::{places::*, Bugs, Model, Scale, Settings, K, V};

pub mod constants {
    //! the f1_2024_calibrated car in crates/apex-physics/src/car_params.rs
    #![allow(non_upper_case_globals)]
    pub const m: f64 = 798.0;
    pub const g: f64 = 9.81;
    pub const rho: f64 = 1.225;
    pub const A: f64 = 1.5;
    pub const Crr: f64 = 0.015;
}
const FASTEST: f64 = 200.0;
const SLOWEST: f64 = 0.1;
const STRAIGHT: f64 = 1e-9;
/// A car at the limit of a corner uses all its grip. Forces that differ in the last digits only count as equal there,
/// otherwise rounding would decide whether any grip is left.
const ALL_GRIP: f64 = 1.0 - 1e-12;

pub const SETTINGS: Settings = Settings {
    names: &["Cl", "Cd", "Fe", "Fb", "mu"],
    untuned: [2.8, 1.1, 11000.0, 25000.0, 1.55],
    low: [0.05, 0.01, 550.0, 2500.0, 0.5],
    high: [25.0, 8.0, 66000.0, 125000.0, 5.0],
    scale: [Scale::Log; 5],
};

/// one lap: the line the car drove, and where on it the speed is read
#[derive(Clone)]
pub struct Lap {
    pub name: String,
    /// curvature at each point of the line, and distance to the next point
    pub k: Vec<f64>,
    pub ds: Vec<f64>,
    /// where along the map the speed is read (m)
    pub grid: Vec<f64>,
    /// reading i lies between points at[i].0 and at[i].1, a share at[i].2 of the way
    pub at: Vec<(usize, usize, f64)>,
    pub measured: Vec<f64>,
}

pub struct Racing<'a> {
    pub lap: &'a Lap,
    pub bugs: Bugs,
    /// off only for the check against apex-14, which has no such rule
    pub ties: bool,
}

impl<'a> Racing<'a> {
    pub fn new(lap: &'a Lap, bugs: Bugs) -> Racing<'a> {
        Racing { lap, bugs, ties: true }
    }
}

impl Model for Racing<'_> {
    fn len(&self) -> usize {
        self.lap.at.len()
    }

    #[allow(non_snake_case)]
    fn run(&self, x: &[V; K], out: &mut Vec<V>, v: &mut Vec<V>) -> V {
        let (k, ds, b) = (&self.lap.k[..], &self.lap.ds[..], &self.bugs.0);
        let n = k.len();
        let [Cl, Cd, Fe, Fb, mu] = *x;
        let zero = V::splat(0.0);
        let (fastest, slowest2) = (V::splat(FASTEST), V::splat(SLOWEST * SLOWEST));
        let mut check = zero;
        let all_grip = if self.ties { ALL_GRIP } else { 1.0 };

        // speed limit of each corner
        v.clear();
        for &k in k {
            v.push(if k < STRAIGHT {
                fastest
            } else {
                let (top, bottom) = R05(b[4], Cl, k, mu);
                let v2 = bottom.simd_le(zero).select(fastest * fastest, top / bottom);
                check += (top + bottom + v2) * 0.0;
                v2.sqrt().fast_min(fastest).fast_max(V::splat(SLOWEST))
            });
        }

        let Fr = R03(b[2]);
        // forward: how fast can the car be one step ahead?
        let ahead = |v: V, k: f64, ds: f64, check: &mut V| {
            let Fl = R01(b[0], Cl, v);
            let Fd = R02(b[1], Cd, v);
            let Fg = R04(b[3], Fl, mu);
            let Fy = R06(b[5], k, v);
            let Fx = Fy.simd_ge(Fg * all_grip).select(zero, R07(b[6], Fg, Fy));
            let a = R08(b[7], Fd, Fe, Fr, Fx);
            let v2 = R09(b[8], a, ds, v);
            *check += (Fl + Fd + Fg + Fy + Fx + a + v2) * 0.0;
            v2.fast_max(slowest2).sqrt()
        };
        // backward: how fast can the car have been one step before?
        let before = |v: V, k: f64, ds: f64, check: &mut V| {
            let Fl = R01(b[0], Cl, v);
            let Fd = R02(b[1], Cd, v);
            let Fg = R04(b[3], Fl, mu);
            let Fy = R10(b[9], k, v);
            let Fx = Fy.simd_ge(Fg * all_grip).select(zero, R11(b[10], Fg, Fy));
            let a = R12(b[11], Fb, Fd, Fr, Fx);
            let v2 = R13(b[12], a, ds, v);
            *check += (Fl + Fd + Fg + Fy + Fx + a + v2) * 0.0;
            v2.fast_max(slowest2).sqrt()
        };
        // Each direction goes round twice, because the lap is closed. In the second round nothing can change any more
        // from the first point on that is not slowed down.
        for round in 0..2 {
            for i in 0..n {
                let j = if i + 1 < n { i + 1 } else { 0 };
                let new = ahead(v[i], k[i], ds[i], &mut check);
                if round == 1 && !new.simd_lt(v[j]).any() {
                    break;
                }
                v[j] = new.fast_min(v[j]);
            }
        }
        for round in 0..2 {
            for i in (0..n).rev() {
                let j = if i == 0 { n - 1 } else { i - 1 };
                let new = before(v[i], k[i], ds[j], &mut check);
                if round == 1 && !new.simd_lt(v[j]).any() {
                    break;
                }
                v[j] = new.fast_min(v[j]);
            }
        }

        out.clear();
        out.extend(self.lap.at.iter().map(|&(a, b, share)| v[a] + share * (v[b] - v[a])));
        check
    }
}
