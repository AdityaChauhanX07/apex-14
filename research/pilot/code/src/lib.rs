//! Fault-injectable copy of apex_physics::qss_lap_sim (point-mass QSS).
//! `Fault::None` must be bitwise identical to the original; asserted in main before any run.
use apex_physics::{CarParams, GRAVITY};
use apex_track::Track;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(non_camel_case_types)]
pub enum Fault {
    None,          // repo model: constant drive force
    PowerLimit,    // adds the missing P/v engine limit (3 free params, same count)
    PowerLimitRwd, // P/v + rear-axle-only traction
    DragHalfMissing,
    DragLinear,
    DragSignBrake,
    DragOmitBrake,
    DragOmitAll,
    DragKmh,
    DownforceHalfMissing,
    DownforceLinear,
    DownforceSign,
    DownforceOmitCorner,
    DownforceOmitLong,
    DownforceOmitAll,
    GravityOmit,
    GravityMoon,
    MassLbs,
    CircleDiamond,
    CircleUncoupled,
    MuSquared,
    CurvDiameter,
    CurvHalf,
    LatLinearV,
    KineticNoTwo,
    KineticEulerV,
    DsDouble,
    BrakeUsesDrive,
    BrakeUnlimited,
    RollSign,
    RollOmit,
    OffByOneCurv,
    OnePass,
    NoBrakePass,
    DriveNoGripLimit,
}
use Fault::*;
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct S {
    pub f: Fault,
    pub pl: bool,
    pub rwd: bool,
}
impl From<Fault> for S {
    fn from(f: Fault) -> S {
        S {
            f,
            pl: matches!(f, PowerLimit | PowerLimitRwd),
            rwd: f == PowerLimitRwd,
        }
    }
}
pub const ALL: &[Fault] = &[
    None,
    PowerLimit,
    PowerLimitRwd,
    DragHalfMissing,
    DragLinear,
    DragSignBrake,
    DragOmitBrake,
    DragOmitAll,
    DragKmh,
    DownforceHalfMissing,
    DownforceLinear,
    DownforceSign,
    DownforceOmitCorner,
    DownforceOmitLong,
    DownforceOmitAll,
    GravityOmit,
    GravityMoon,
    MassLbs,
    CircleDiamond,
    CircleUncoupled,
    MuSquared,
    CurvDiameter,
    CurvHalf,
    LatLinearV,
    KineticNoTwo,
    KineticEulerV,
    DsDouble,
    BrakeUsesDrive,
    BrakeUnlimited,
    RollSign,
    RollOmit,
    OffByOneCurv,
    OnePass,
    NoBrakePass,
    DriveNoGripLimit,
];

const V_CAP: f64 = 200.0;
const V_FLOOR: f64 = 0.1;
/// Speed at which the repo's constant drive force equals its documented "~900 HP at ~300 km/h".
pub const V_REF: f64 = 300.0 / 3.6;

fn g(f: S) -> f64 {
    match f.f {
        GravityMoon => 1.62,
        GravityOmit => 0.0,
        _ => GRAVITY,
    }
}
fn mass(p: &CarParams, f: S) -> f64 {
    if f.f == MassLbs {
        p.mass * 2.20462
    } else {
        p.mass
    }
}
fn drag(p: &CarParams, v: f64, f: S) -> f64 {
    let base = p.drag_force(v);
    match f.f {
        DragHalfMissing => 2.0 * base,
        DragLinear => 0.5 * p.air_density * p.drag_coeff * p.frontal_area * v,
        DragOmitAll => 0.0,
        DragKmh => base * 3.6 * 3.6,
        _ => base,
    }
}
fn downforce(p: &CarParams, v: f64, f: S) -> f64 {
    let base = p.downforce(v);
    match f.f {
        DownforceHalfMissing => 2.0 * base,
        DownforceLinear => 0.5 * p.air_density * p.lift_coeff * p.frontal_area * v,
        DownforceSign => -base,
        DownforceOmitAll => 0.0,
        _ => base,
    }
}
fn mu(p: &CarParams, f: S) -> f64 {
    if f.f == MuSquared {
        p.tire_mu * p.tire_mu
    } else {
        p.tire_mu
    }
}
fn grip(p: &CarParams, v: f64, f: S) -> f64 {
    if f.f == None {
        return p.max_grip_force(v);
    }
    let df = if f.f == DownforceOmitLong {
        0.0
    } else {
        downforce(p, v, f)
    };
    (mu(p, f) * (mass(p, f) * g(f) + df)).max(0.0)
}
fn roll(p: &CarParams, f: S) -> f64 {
    match f.f {
        RollSign => -p.rolling_resistance_force(),
        RollOmit => 0.0,
        _ => p.rolling_resistance_force(),
    }
}
fn lat(p: &CarParams, v: f64, k: f64, f: S) -> f64 {
    match f.f {
        LatLinearV => mass(p, f) * v * k,
        CurvDiameter => mass(p, f) * v * v * k * 2.0,
        CurvHalf => mass(p, f) * v * v * k * 0.5,
        _ => mass(p, f) * v * v * k,
    }
}
fn cornering(p: &CarParams, kappa: f64, f: S) -> f64 {
    if kappa < 1e-9 {
        return V_CAP;
    }
    if f.f == LatLinearV || f.f == DownforceLinear {
        // no closed form with the original algebra: bisection on lat <= grip
        let (mut lo, mut hi) = (0.5, V_CAP);
        if lat(p, hi, kappa, f) <= grip(p, hi, f) {
            return V_CAP;
        }
        for _ in 0..50 {
            let m = 0.5 * (lo + hi);
            if lat(p, m, kappa, f) <= grip(p, m, f) {
                lo = m
            } else {
                hi = m
            }
        }
        return lo;
    }
    let k = match f.f {
        CurvDiameter => 2.0 * kappa,
        CurvHalf => 0.5 * kappa,
        _ => kappa,
    };
    let dfc = match f.f {
        DownforceHalfMissing => 2.0,
        DownforceSign => -1.0,
        DownforceOmitCorner | DownforceOmitAll => 0.0,
        _ => 1.0,
    };
    let denom = mass(p, f) * k
        - if f.f == None {
            p.tire_mu * 0.5 * p.air_density * p.lift_coeff * p.frontal_area
        } else {
            dfc * mu(p, f) * 0.5 * p.air_density * p.lift_coeff * p.frontal_area
        };
    if denom <= 0.0 {
        return V_CAP;
    }
    let v2 = if f.f == None {
        p.tire_mu * p.mass * GRAVITY / denom
    } else {
        mu(p, f) * mass(p, f) * g(f) / denom
    };
    v2.sqrt().min(V_CAP).max(if f.f == None { 0.0 } else { V_FLOOR })
}
fn flon(fg: f64, fl: f64, f: S) -> f64 {
    match f.f {
        CircleDiamond => (fg - fl).max(0.0),
        CircleUncoupled => fg,
        _ => {
            if fl >= fg {
                0.0
            } else {
                (fg * fg - fl * fl).sqrt()
            }
        }
    }
}
fn step(v: f64, a: f64, ds: f64, f: S) -> f64 {
    let ds = if f.f == DsDouble { 2.0 * ds } else { ds };
    match f.f {
        KineticNoTwo => (v * v + a * ds).max(V_FLOOR * V_FLOOR).sqrt(),
        KineticEulerV => (v + a * ds / v.max(1.0)).max(V_FLOOR),
        _ => (v * v + 2.0 * a * ds).max(V_FLOOR * V_FLOOR).sqrt(),
    }
}
fn fwd(p: &CarParams, v: f64, k: f64, ds: f64, f: S) -> f64 {
    let fg = grip(p, v, f);
    let fl = lat(p, v, k, f);
    let mut avail = flon(fg, fl, f);
    if f.f == DriveNoGripLimit {
        avail = f64::INFINITY;
    }
    let drive_cap = if f.pl {
        p.max_drive_force * V_REF / v.max(1.0)
    } else {
        p.max_drive_force
    };
    if f.rwd {
        let share = p.cog_to_front / p.wheelbase + 0.08;
        avail = (avail * share).min(fg * share);
    }
    let fa = avail.min(drive_cap) - drag(p, v, f) - roll(p, f);
    step(v, fa / mass(p, f), ds, f)
}
fn bwd(p: &CarParams, v: f64, k: f64, ds: f64, f: S) -> f64 {
    let fg = grip(p, v, f);
    let fl = lat(p, v, k, f);
    let avail = flon(fg, fl, f);
    let cap = match f.f {
        BrakeUsesDrive => p.max_drive_force,
        BrakeUnlimited => f64::INFINITY,
        _ => p.max_brake_force,
    };
    let d = match f.f {
        DragSignBrake => -drag(p, v, f),
        DragOmitBrake => 0.0,
        _ => drag(p, v, f),
    };
    step(v, (avail.min(cap) + d + roll(p, f)) / mass(p, f), ds, f)
}
/// Speeds + lap time on a closed track.
pub fn sim(track: &Track, p: &CarParams, f: S) -> (Vec<f64>, f64) {
    let n = track.segments.len();
    let s: Vec<f64> = track.segments.iter().map(|x| x.s).collect();
    let kap: Vec<f64> = track.segments.iter().map(|x| x.curvature.abs()).collect();
    let l = track.total_length;
    let ds = |i: usize| if i + 1 < n { s[i + 1] - s[i] } else { l - s[n - 1] };
    let kk = |i: usize| if f.f == OffByOneCurv { kap[(i + 1) % n] } else { kap[i] };
    let mut v: Vec<f64> = (0..n).map(|i| cornering(p, kk(i), f)).collect();
    let passes = if f.f == OnePass { 1 } else { 2 };
    for _ in 0..passes {
        for i in 0..n {
            let j = if i + 1 < n { i + 1 } else { 0 };
            let c = fwd(p, v[i], kk(i), ds(i), f);
            if c < v[j] {
                v[j] = c;
            }
        }
    }
    if f.f != NoBrakePass {
        for _ in 0..passes {
            for i in (0..n).rev() {
                let q = if i == 0 { n - 1 } else { i - 1 };
                let d = if i == 0 { l - s[n - 1] } else { s[i] - s[i - 1] };
                let c = bwd(p, v[i], kk(i), d, f);
                if c < v[q] {
                    v[q] = c;
                }
            }
        }
    }
    let mut t = 0.0;
    for i in 0..n {
        let j = if i + 1 < n { i + 1 } else { 0 };
        let va = 0.5 * (v[i] + v[j]);
        if va > 0.0 {
            t += ds(i) / va;
        }
    }
    (v, t)
}
pub mod common;
pub mod fast;
pub mod opt;
pub mod river;
