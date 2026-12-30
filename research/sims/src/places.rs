//! Written by make_places.py from bugs/bugs.csv. Do not edit by hand.
#![allow(non_snake_case, unused_variables, unused_parens, unused_braces, clippy::all)]
use crate::racing::constants::*;
use crate::{Num, V};
use std::f64::consts::PI as pi;

pub const RACING: [(&str, &[&str]); 13] = [
    ("R01", &["R01-N1", "R01-N2", "R01-N3", "R01-N4", "R01-U1"]),
    ("R02", &["R02-N1", "R02-N2", "R02-N3", "R02-N4", "R02-U1"]),
    ("R03", &["R03-N1", "R03-N2", "R03-U1"]),
    ("R04", &["R04-S1", "R04-M1", "R04-N1", "R04-N2", "R04-U1"]),
    ("R05", &["R05-S1", "R05-M1", "R05-N1", "R05-N2", "R05-N3", "R05-N4", "R05-U1", "R05-U2"]),
    ("R06", &["R06-N1", "R06-N2", "R06-U1", "R06-U2", "R06-U3"]),
    ("R07", &["R07-S1", "R07-M1", "R07-N1", "R07-N2", "R07-N3", "R07-N4"]),
    ("R08", &["R08-S1", "R08-S2", "R08-M1", "R08-M2", "R08-M3", "R08-M4", "R08-U1"]),
    ("R09", &["R09-S1", "R09-M1", "R09-N1", "R09-N2", "R09-N3", "R09-N4", "R09-U1", "R09-U2"]),
    ("R10", &["R10-N1", "R10-N2", "R10-U1", "R10-U2", "R10-U3"]),
    ("R11", &["R11-S1", "R11-M1", "R11-N1", "R11-N2", "R11-N3", "R11-N4"]),
    ("R12", &["R12-S1", "R12-S2", "R12-M1", "R12-M2", "R12-M3", "R12-M4", "R12-U1"]),
    ("R13", &["R13-S1", "R13-M1", "R13-N1", "R13-N2", "R13-N3", "R13-N4", "R13-U1", "R13-U2"]),
];
pub const RIVERS: [(&str, &[&str]); 21] = [
    ("W01", &["W01-S1", "W01-M1", "W01-N1", "W01-N2", "W01-N3", "W01-N4", "W01-N5", "W01-N6"]),
    ("W02", &["W02-S1", "W02-U1", "W02-U2"]),
    ("W03", &["W03-S1", "W03-M1", "W03-N1", "W03-N2", "W03-N3", "W03-N4"]),
    ("W04", &["W04-S1", "W04-M1", "W04-N1", "W04-N2", "W04-U1", "W04-U2", "W04-U3"]),
    ("W05", &["W05-S1", "W05-M1", "W05-N1", "W05-N2", "W05-N3", "W05-N4", "W05-U1", "W05-U2"]),
    ("W06", &["W06-S1", "W06-S2", "W06-M1", "W06-M2", "W06-U1", "W06-U2"]),
    ("W07", &["W07-S1", "W07-S2", "W07-M1", "W07-M2", "W07-N1", "W07-N2", "W07-U1", "W07-U2"]),
    ("W08", &["W08-S1", "W08-S2", "W08-S3", "W08-M1", "W08-M2", "W08-M3", "W08-N1", "W08-N2", "W08-U1", "W08-U2"]),
    ("W09", &["W09-S1", "W09-S2", "W09-M1", "W09-M2", "W09-U1", "W09-U2"]),
    ("W10", &["W10-S1", "W10-S2", "W10-S3", "W10-M1", "W10-M2", "W10-N1", "W10-N2", "W10-N3", "W10-N4", "W10-N5", "W10-N6", "W10-U1"]),
    ("W11", &["W11-S1", "W11-M1", "W11-U1"]),
    ("W12", &["W12-S1", "W12-S2", "W12-M1", "W12-M2", "W12-U1", "W12-U2", "W12-U3"]),
    ("W13", &["W13-N1", "W13-N2", "W13-N3", "W13-N4", "W13-U1"]),
    ("W14", &["W14-N1", "W14-N2"]),
    ("W15", &["W15-S1", "W15-S2", "W15-M1", "W15-M2", "W15-N1", "W15-N2", "W15-N3", "W15-N4", "W15-N5", "W15-N6", "W15-N7", "W15-N8", "W15-N9", "W15-N10"]),
    ("W16", &["W16-N1", "W16-N2", "W16-U1"]),
    ("W17", &["W17-S1", "W17-S2", "W17-M1", "W17-M2", "W17-U1", "W17-U2"]),
    ("W18", &["W18-S1", "W18-S2", "W18-S3", "W18-M1", "W18-M2", "W18-N1", "W18-N2", "W18-N3", "W18-N4", "W18-U1"]),
    ("W19", &["W19-S1", "W19-M1", "W19-U1"]),
    ("W20", &["W20-S1", "W20-M1", "W20-U1", "W20-U2"]),
    ("W21", &["W21-S1", "W21-M1", "W21-U1", "W21-U2"]),
];
pub const SOLAR: [(&str, &[&str]); 16] = [
    ("P01", &["P01-S1", "P01-M1", "P01-N1", "P01-N2", "P01-N3", "P01-N4", "P01-N5", "P01-N6"]),
    ("P02", &["P02-S1", "P02-S2", "P02-S3", "P02-M1", "P02-M2", "P02-M3", "P02-N1", "P02-N2", "P02-N3", "P02-N4", "P02-N5", "P02-N6", "P02-N7", "P02-N8", "P02-N9", "P02-N10", "P02-N11", "P02-N12"]),
    ("P03", &["P03-S1", "P03-S2", "P03-M1", "P03-M2", "P03-N1", "P03-N2", "P03-N3", "P03-N4", "P03-U1", "P03-U2"]),
    ("P04", &["P04-S1", "P04-M1", "P04-N1", "P04-N2", "P04-N3", "P04-N4"]),
    ("P05", &["P05-S1", "P05-M1", "P05-U1", "P05-U2", "P05-U3"]),
    ("P06", &["P06-S1", "P06-S2", "P06-S3", "P06-S4", "P06-M1", "P06-M2", "P06-M3", "P06-M4", "P06-U1", "P06-U2", "P06-U3", "P06-U4", "P06-U5"]),
    ("P07", &["P07-S1", "P07-M1", "P07-U1", "P07-U2"]),
    ("P08", &["P08-S1", "P08-S2", "P08-M1", "P08-M2", "P08-N1", "P08-N2"]),
    ("P09", &["P09-S1", "P09-M1", "P09-N1", "P09-N2", "P09-U1", "P09-U2"]),
    ("P10", &["P10-S1", "P10-M1", "P10-N1", "P10-N2", "P10-U1", "P10-U2"]),
    ("P11", &["P11-S1", "P11-S2", "P11-M1", "P11-M2", "P11-U1", "P11-U2", "P11-U3"]),
    ("P12", &["P12-S1", "P12-S2", "P12-S3", "P12-M1", "P12-M2", "P12-M3", "P12-N1", "P12-N2", "P12-N3", "P12-N4", "P12-N5", "P12-N6", "P12-N7", "P12-N8", "P12-U1", "P12-U2", "P12-U3"]),
    ("P13", &["P13-S1", "P13-S2", "P13-M1", "P13-M2", "P13-N1", "P13-N2", "P13-N3", "P13-N4", "P13-U1", "P13-U2"]),
    ("P14", &["P14-S1", "P14-S2", "P14-M1", "P14-M2", "P14-N1", "P14-N2", "P14-N3", "P14-N4", "P14-N5", "P14-N6"]),
    ("P15", &["P15-M1", "P15-M2"]),
    ("P16", &["P16-N1", "P16-N2"]),
];

/// Fl = 0.5*rho*A * Cl * v**2
#[inline(always)]
pub fn R01(bug: u8, Cl: V, v: V) -> V {
    match bug {
        0 => { ((((0.5f64 * rho) * A) * Cl) * (v).pw(2)) } // right
        1 => { (((((2.0f64 * 0.5f64) * rho) * A) * Cl) * (v).pw(2)) } // R01-N1
        2 => { (((((0.5f64 * rho) * A) / 2.0f64) * Cl) * (v).pw(2)) } // R01-N2
        3 => { ((((0.5f64 * rho) * A) * Cl) * (v).pw(4)) } // R01-N3
        4 => { ((((0.5f64 * rho) * A) * Cl) * v) } // R01-N4
        5 => { ((((0.5f64 * rho) * A) * Cl) * ((3.6f64 * v)).pw(2)) } // R01-U1
        _ => unreachable!(),
    }
}

/// Fd = 0.5*rho*A * Cd * v**2
#[inline(always)]
pub fn R02(bug: u8, Cd: V, v: V) -> V {
    match bug {
        0 => { ((((0.5f64 * rho) * A) * Cd) * (v).pw(2)) } // right
        1 => { (((((2.0f64 * 0.5f64) * rho) * A) * Cd) * (v).pw(2)) } // R02-N1
        2 => { (((((0.5f64 * rho) * A) / 2.0f64) * Cd) * (v).pw(2)) } // R02-N2
        3 => { ((((0.5f64 * rho) * A) * Cd) * (v).pw(4)) } // R02-N3
        4 => { ((((0.5f64 * rho) * A) * Cd) * v) } // R02-N4
        5 => { ((((0.5f64 * rho) * A) * Cd) * ((3.6f64 * v)).pw(2)) } // R02-U1
        _ => unreachable!(),
    }
}

/// Fr = Crr*g * m
#[inline(always)]
pub fn R03(bug: u8, ) -> f64 {
    match bug {
        0 => { ((Crr * g) * m) } // right
        1 => { (((2.0f64 * Crr) * g) * m) } // R03-N1
        2 => { (((Crr * g) / 2.0f64) * m) } // R03-N2
        3 => { ((Crr * g) * (2.205f64 * m)) } // R03-U1
        _ => unreachable!(),
    }
}

/// Fg = mu * (m*g + Fl)
#[inline(always)]
pub fn R04(bug: u8, Fl: V, mu: V) -> V {
    match bug {
        0 => { (mu * ((m * g) + Fl)) } // right
        1 => { (mu * ((m * g) - Fl)) } // R04-S1
        2 => { (mu * (m * g)) } // R04-M1
        3 => { (mu * ((m * (2.0f64 * g)) + Fl)) } // R04-N1
        4 => { (mu * ((m * (g / 2.0f64)) + Fl)) } // R04-N2
        5 => { (mu * (((2.205f64 * m) * g) + Fl)) } // R04-U1
        _ => unreachable!(),
    }
}

/// vc = sqrt(mu*m*g / (m*k - mu*0.5*rho*A*Cl))
#[inline(always)]
pub fn R05(bug: u8, Cl: V, k: f64, mu: V) -> (V, V) {
    match bug {
        0 => { (((mu * m) * g), ((m * k) - ((((mu * 0.5f64) * rho) * A) * Cl))) } // right
        1 => { (((mu * m) * g), ((m * k) + ((((mu * 0.5f64) * rho) * A) * Cl))) } // R05-S1
        2 => { (((mu * m) * g), V::splat((m * k))) } // R05-M1
        3 => { (((mu * m) * (2.0f64 * g)), ((m * k) - ((((mu * 0.5f64) * rho) * A) * Cl))) } // R05-N1
        4 => { (((mu * m) * (g / 2.0f64)), ((m * k) - ((((mu * 0.5f64) * rho) * A) * Cl))) } // R05-N2
        5 => { (((mu * m) * g), ((m * k) - ((mu * (((2.0f64 * 0.5f64) * rho) * A)) * Cl))) } // R05-N3
        6 => { (((mu * m) * g), ((m * k) - ((mu * (((0.5f64 * rho) * A) / 2.0f64)) * Cl))) } // R05-N4
        7 => { (((mu * (2.205f64 * m)) * g), (((2.205f64 * m) * k) - ((((mu * 0.5f64) * rho) * A) * Cl))) } // R05-U1
        8 => { (((mu * m) * g), ((m * (k / 3.281f64)) - ((((mu * 0.5f64) * rho) * A) * Cl))) } // R05-U2
        _ => unreachable!(),
    }
}

/// Fy = m * v**2 * k
#[inline(always)]
pub fn R06(bug: u8, k: f64, v: V) -> V {
    match bug {
        0 => { ((m * (v).pw(2)) * k) } // right
        1 => { ((m * (v).pw(4)) * k) } // R06-N1
        2 => { ((m * v) * k) } // R06-N2
        3 => { (((2.205f64 * m) * (v).pw(2)) * k) } // R06-U1
        4 => { ((m * ((3.6f64 * v)).pw(2)) * k) } // R06-U2
        5 => { ((m * (v).pw(2)) * (k / 3.281f64)) } // R06-U3
        _ => unreachable!(),
    }
}

/// Fx = sqrt(Fg**2 - Fy**2)
#[inline(always)]
pub fn R07(bug: u8, Fg: V, Fy: V) -> V {
    match bug {
        0 => { (((Fg).pw(2) - (Fy).pw(2))).sqrt() } // right
        1 => { (((Fg).pw(2) + (Fy).pw(2))).sqrt() } // R07-S1
        2 => { ((Fg).pw(2)).sqrt() } // R07-M1
        3 => { (((Fg).pw(4) - (Fy).pw(2))).sqrt() } // R07-N1
        4 => { ((Fg - (Fy).pw(2))).sqrt() } // R07-N2
        5 => { (((Fg).pw(2) - (Fy).pw(4))).sqrt() } // R07-N3
        6 => { (((Fg).pw(2) - Fy)).sqrt() } // R07-N4
        _ => unreachable!(),
    }
}

/// a = (min(Fx, Fe) - Fd - Fr) / m
#[inline(always)]
pub fn R08(bug: u8, Fd: V, Fe: V, Fr: f64, Fx: V) -> V {
    match bug {
        0 => { ((((Fx).min(Fe) - Fd) - Fr) / m) } // right
        1 => { ((((Fx).min(Fe) + Fd) - Fr) / m) } // R08-S1
        2 => { ((((Fx).min(Fe) - Fd) + Fr) / m) } // R08-S2
        3 => { (((Fx).min(Fe) - Fr) / m) } // R08-M1
        4 => { (((Fx).min(Fe) - Fd) / m) } // R08-M2
        5 => { (((Fe - Fd) - Fr) / m) } // R08-M3
        6 => { (((Fx - Fd) - Fr) / m) } // R08-M4
        7 => { ((((Fx).min(Fe) - Fd) - Fr) / (2.205f64 * m)) } // R08-U1
        _ => unreachable!(),
    }
}

/// vn = sqrt(v**2 + 2*a*ds)
#[inline(always)]
pub fn R09(bug: u8, a: V, ds: f64, v: V) -> V {
    match bug {
        0 => { ((v).pw(2) + ((2.0f64 * a) * ds)) } // right
        1 => { ((v).pw(2) - ((2.0f64 * a) * ds)) } // R09-S1
        2 => { (v).pw(2) } // R09-M1
        3 => { ((v).pw(4) + ((2.0f64 * a) * ds)) } // R09-N1
        4 => { (v + ((2.0f64 * a) * ds)) } // R09-N2
        5 => { ((v).pw(2) + ((4.0f64 * a) * ds)) } // R09-N3
        6 => { ((v).pw(2) + ((1.0f64 * a) * ds)) } // R09-N4
        7 => { (((3.6f64 * v)).pw(2) + ((2.0f64 * a) * ds)) } // R09-U1
        8 => { ((v).pw(2) + ((2.0f64 * a) * (3.281f64 * ds))) } // R09-U2
        _ => unreachable!(),
    }
}

/// Fy = m * v**2 * k
#[inline(always)]
pub fn R10(bug: u8, k: f64, v: V) -> V {
    match bug {
        0 => { ((m * (v).pw(2)) * k) } // right
        1 => { ((m * (v).pw(4)) * k) } // R10-N1
        2 => { ((m * v) * k) } // R10-N2
        3 => { (((2.205f64 * m) * (v).pw(2)) * k) } // R10-U1
        4 => { ((m * ((3.6f64 * v)).pw(2)) * k) } // R10-U2
        5 => { ((m * (v).pw(2)) * (k / 3.281f64)) } // R10-U3
        _ => unreachable!(),
    }
}

/// Fx = sqrt(Fg**2 - Fy**2)
#[inline(always)]
pub fn R11(bug: u8, Fg: V, Fy: V) -> V {
    match bug {
        0 => { (((Fg).pw(2) - (Fy).pw(2))).sqrt() } // right
        1 => { (((Fg).pw(2) + (Fy).pw(2))).sqrt() } // R11-S1
        2 => { ((Fg).pw(2)).sqrt() } // R11-M1
        3 => { (((Fg).pw(4) - (Fy).pw(2))).sqrt() } // R11-N1
        4 => { ((Fg - (Fy).pw(2))).sqrt() } // R11-N2
        5 => { (((Fg).pw(2) - (Fy).pw(4))).sqrt() } // R11-N3
        6 => { (((Fg).pw(2) - Fy)).sqrt() } // R11-N4
        _ => unreachable!(),
    }
}

/// a = (min(Fx, Fb) + Fd + Fr) / m
#[inline(always)]
pub fn R12(bug: u8, Fb: V, Fd: V, Fr: f64, Fx: V) -> V {
    match bug {
        0 => { ((((Fx).min(Fb) + Fd) + Fr) / m) } // right
        1 => { ((((Fx).min(Fb) - Fd) + Fr) / m) } // R12-S1
        2 => { ((((Fx).min(Fb) + Fd) - Fr) / m) } // R12-S2
        3 => { (((Fx).min(Fb) + Fr) / m) } // R12-M1
        4 => { (((Fx).min(Fb) + Fd) / m) } // R12-M2
        5 => { (((Fb + Fd) + Fr) / m) } // R12-M3
        6 => { (((Fx + Fd) + Fr) / m) } // R12-M4
        7 => { ((((Fx).min(Fb) + Fd) + Fr) / (2.205f64 * m)) } // R12-U1
        _ => unreachable!(),
    }
}

/// vn = sqrt(v**2 + 2*a*ds)
#[inline(always)]
pub fn R13(bug: u8, a: V, ds: f64, v: V) -> V {
    match bug {
        0 => { ((v).pw(2) + ((2.0f64 * a) * ds)) } // right
        1 => { ((v).pw(2) - ((2.0f64 * a) * ds)) } // R13-S1
        2 => { (v).pw(2) } // R13-M1
        3 => { ((v).pw(4) + ((2.0f64 * a) * ds)) } // R13-N1
        4 => { (v + ((2.0f64 * a) * ds)) } // R13-N2
        5 => { ((v).pw(2) + ((4.0f64 * a) * ds)) } // R13-N3
        6 => { ((v).pw(2) + ((1.0f64 * a) * ds)) } // R13-N4
        7 => { (((3.6f64 * v)).pw(2) + ((2.0f64 * a) * ds)) } // R13-U1
        8 => { ((v).pw(2) + ((2.0f64 * a) * (3.281f64 * ds))) } // R13-U2
        _ => unreachable!(),
    }
}

/// dec = 0.409 * sin(2*pi/365*J - 1.39)
#[inline(always)]
pub fn W01(bug: u8, J: f64) -> f64 {
    match bug {
        0 => { (0.409f64 * (((((2.0f64 * pi) / 365.0f64) * J) - 1.39f64)).sin()) } // right
        1 => { (0.409f64 * (((((2.0f64 * pi) / 365.0f64) * J) + 1.39f64)).sin()) } // W01-S1
        2 => { (0.409f64 * ((((2.0f64 * pi) / 365.0f64) * J)).sin()) } // W01-M1
        3 => { (0.818f64 * (((((2.0f64 * pi) / 365.0f64) * J) - 1.39f64)).sin()) } // W01-N1
        4 => { (0.2045f64 * (((((2.0f64 * pi) / 365.0f64) * J) - 1.39f64)).sin()) } // W01-N2
        5 => { (0.409f64 * ((((((2.0f64 * 2.0f64) * pi) / 365.0f64) * J) - 1.39f64)).sin()) } // W01-N3
        6 => { (0.409f64 * ((((((2.0f64 * pi) / 365.0f64) / 2.0f64) * J) - 1.39f64)).sin()) } // W01-N4
        7 => { (0.409f64 * (((((2.0f64 * pi) / 365.0f64) * J) - 2.78f64)).sin()) } // W01-N5
        8 => { (0.409f64 * (((((2.0f64 * pi) / 365.0f64) * J) - 0.695f64)).sin()) } // W01-N6
        _ => unreachable!(),
    }
}

/// ws = arccos(-tan(lat)*tan(dec))
#[inline(always)]
pub fn W02(bug: u8, dec: f64, lat: f64) -> f64 {
    match bug {
        0 => { (((-(lat).tan()) * (dec).tan())).clamp(-1.0, 1.0).acos() } // right
        1 => { (((lat).tan() * (dec).tan())).clamp(-1.0, 1.0).acos() } // W02-S1
        2 => { (((-((57.3f64 * lat)).tan()) * (dec).tan())).clamp(-1.0, 1.0).acos() } // W02-U1
        3 => { (((-(lat).tan()) * ((57.3f64 * dec)).tan())).clamp(-1.0, 1.0).acos() } // W02-U2
        _ => unreachable!(),
    }
}

/// dr = 1 + 0.033*cos(2*pi/365*J)
#[inline(always)]
pub fn W03(bug: u8, J: f64) -> f64 {
    match bug {
        0 => { (1.0f64 + (0.033f64 * ((((2.0f64 * pi) / 365.0f64) * J)).cos())) } // right
        1 => { (1.0f64 - (0.033f64 * ((((2.0f64 * pi) / 365.0f64) * J)).cos())) } // W03-S1
        2 => { 1.0f64 } // W03-M1
        3 => { (1.0f64 + (0.066f64 * ((((2.0f64 * pi) / 365.0f64) * J)).cos())) } // W03-N1
        4 => { (1.0f64 + (0.0165f64 * ((((2.0f64 * pi) / 365.0f64) * J)).cos())) } // W03-N2
        5 => { (1.0f64 + (0.033f64 * (((((2.0f64 * 2.0f64) * pi) / 365.0f64) * J)).cos())) } // W03-N3
        6 => { (1.0f64 + (0.033f64 * (((((2.0f64 * pi) / 365.0f64) / 2.0f64) * J)).cos())) } // W03-N4
        _ => unreachable!(),
    }
}

/// Ra = 37.6 * dr * (ws*sin(lat)*sin(dec) + cos(lat)*cos(dec)*sin(ws))
#[inline(always)]
pub fn W04(bug: u8, dec: f64, dr: f64, lat: f64, ws: f64) -> f64 {
    match bug {
        0 => { ((37.6f64 * dr) * (((ws * (lat).sin()) * (dec).sin()) + (((lat).cos() * (dec).cos()) * (ws).sin()))) } // right
        1 => { ((37.6f64 * dr) * (((ws * (lat).sin()) * (dec).sin()) - (((lat).cos() * (dec).cos()) * (ws).sin()))) } // W04-S1
        2 => { ((37.6f64 * dr) * ((ws * (lat).sin()) * (dec).sin())) } // W04-M1
        3 => { ((75.2f64 * dr) * (((ws * (lat).sin()) * (dec).sin()) + (((lat).cos() * (dec).cos()) * (ws).sin()))) } // W04-N1
        4 => { ((18.8f64 * dr) * (((ws * (lat).sin()) * (dec).sin()) + (((lat).cos() * (dec).cos()) * (ws).sin()))) } // W04-N2
        5 => { ((37.6f64 * dr) * ((((57.3f64 * ws) * (lat).sin()) * (dec).sin()) + (((lat).cos() * (dec).cos()) * ((57.3f64 * ws)).sin()))) } // W04-U1
        6 => { ((37.6f64 * dr) * (((ws * ((57.3f64 * lat)).sin()) * (dec).sin()) + ((((57.3f64 * lat)).cos() * (dec).cos()) * (ws).sin()))) } // W04-U2
        7 => { ((37.6f64 * dr) * (((ws * (lat).sin()) * ((57.3f64 * dec)).sin()) + (((lat).cos() * ((57.3f64 * dec)).cos()) * (ws).sin()))) } // W04-U3
        _ => unreachable!(),
    }
}

/// E = max(0, Ra*(T + 5) / (2.45*100))
#[inline(always)]
pub fn W05(bug: u8, Ra: f64, T: f64) -> f64 {
    match bug {
        0 => { (0.0f64).max(((Ra * (T + 5.0f64)) / (2.45f64 * 100.0f64))) } // right
        1 => { (0.0f64).max(((Ra * (T - 5.0f64)) / (2.45f64 * 100.0f64))) } // W05-S1
        2 => { (0.0f64).max(((Ra * T) / (2.45f64 * 100.0f64))) } // W05-M1
        3 => { (0.0f64).max(((Ra * (T + 10.0f64)) / (2.45f64 * 100.0f64))) } // W05-N1
        4 => { (0.0f64).max(((Ra * (T + 2.5f64)) / (2.45f64 * 100.0f64))) } // W05-N2
        5 => { (0.0f64).max(((Ra * (T + 5.0f64)) / ((2.0f64 * 2.45f64) * 100.0f64))) } // W05-N3
        6 => { (0.0f64).max(((Ra * (T + 5.0f64)) / ((2.45f64 * 100.0f64) / 2.0f64))) } // W05-N4
        7 => { (0.0f64).max((((Ra / 3.6f64) * (T + 5.0f64)) / (2.45f64 * 100.0f64))) } // W05-U1
        8 => { (0.0f64).max(((Ra * (((1.8f64 * T) + 32.0f64) + 5.0f64)) / (2.45f64 * 100.0f64))) } // W05-U2
        _ => unreachable!(),
    }
}

/// Pn = max(0, P - E); En = max(0, E - P)
#[inline(always)]
pub fn W06(bug: u8, E: f64, P: f64) -> (f64, f64) {
    match bug {
        0 => { ((0.0f64).max((P - E)), (0.0f64).max((E - P))) } // right
        1 => { ((0.0f64).max((P + E)), (0.0f64).max((E - P))) } // W06-S1
        2 => { ((0.0f64).max((P - E)), (0.0f64).max((E + P))) } // W06-S2
        3 => { ((0.0f64).max(P), (0.0f64).max((E - P))) } // W06-M1
        4 => { ((0.0f64).max((P - E)), (0.0f64).max(E)) } // W06-M2
        5 => { ((0.0f64).max(((P / 25.4f64) - E)), (0.0f64).max((E - (P / 25.4f64)))) } // W06-U1
        6 => { ((0.0f64).max((P - (E / 25.4f64))), (0.0f64).max(((E / 25.4f64) - P))) } // W06-U2
        _ => unreachable!(),
    }
}

/// Ps = x1*(1 - (S/x1)**2)*tanh(Pn/x1) / (1 + S/x1*tanh(Pn/x1))
#[inline(always)]
pub fn W07(bug: u8, Pn: f64, S: V, x1: V) -> V {
    match bug {
        0 => { let h = ((Pn / x1)).th(); (((x1 * (1.0f64 - ((S * (1.0 / x1))).pw(2))) * h) / (1.0f64 + ((S * (1.0 / x1)) * h))) } // right
        1 => { let h = ((Pn / x1)).th(); (((x1 * (1.0f64 + ((S * (1.0 / x1))).pw(2))) * h) / (1.0f64 + ((S * (1.0 / x1)) * h))) } // W07-S1
        2 => { let h = ((Pn / x1)).th(); (((x1 * (1.0f64 - ((S * (1.0 / x1))).pw(2))) * h) / (1.0f64 - ((S * (1.0 / x1)) * h))) } // W07-S2
        3 => { let h = ((Pn / x1)).th(); (((x1 * 1.0f64) * h) / (1.0f64 + ((S * (1.0 / x1)) * h))) } // W07-M1
        4 => { (((x1 * (1.0f64 - ((S * (1.0 / x1))).pw(2))) * ((Pn / x1)).th()) * (1.0 / 1.0f64)) } // W07-M2
        5 => { let h = ((Pn / x1)).th(); (((x1 * (1.0f64 - ((S * (1.0 / x1))).pw(4))) * h) / (1.0f64 + ((S * (1.0 / x1)) * h))) } // W07-N1
        6 => { let h = ((Pn / x1)).th(); (((x1 * (1.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + ((S * (1.0 / x1)) * h))) } // W07-N2
        7 => { let h = ((Pn / x1)).th(); (((x1 * (1.0f64 - (((S * (1.0 / 25.4f64)) * (1.0 / x1))).pw(2))) * h) / (1.0f64 + (((S * (1.0 / 25.4f64)) * (1.0 / x1)) * h))) } // W07-U1
        8 => { let h = (((Pn / 25.4f64) / x1)).th(); (((x1 * (1.0f64 - ((S * (1.0 / x1))).pw(2))) * h) / (1.0f64 + ((S * (1.0 / x1)) * h))) } // W07-U2
        _ => unreachable!(),
    }
}

/// Es = S*(2 - S/x1)*tanh(En/x1) / (1 + (1 - S/x1)*tanh(En/x1))
#[inline(always)]
pub fn W08(bug: u8, En: f64, S: V, x1: V) -> V {
    match bug {
        0 => { let h = ((En / x1)).th(); (((S * (2.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 - (S * (1.0 / x1))) * h))) } // right
        1 => { let h = ((En / x1)).th(); (((S * (2.0f64 + (S * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 - (S * (1.0 / x1))) * h))) } // W08-S1
        2 => { let h = ((En / x1)).th(); (((S * (2.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 - ((1.0f64 - (S * (1.0 / x1))) * h))) } // W08-S2
        3 => { let h = ((En / x1)).th(); (((S * (2.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 + (S * (1.0 / x1))) * h))) } // W08-S3
        4 => { let h = ((En / x1)).th(); (((S * 2.0f64) * h) / (1.0f64 + ((1.0f64 - (S * (1.0 / x1))) * h))) } // W08-M1
        5 => { (((S * (2.0f64 - (S * (1.0 / x1)))) * ((En / x1)).th()) * (1.0 / 1.0f64)) } // W08-M2
        6 => { let h = ((En / x1)).th(); (((S * (2.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + (1.0f64 * h))) } // W08-M3
        7 => { let h = ((En / x1)).th(); (((S * (4.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 - (S * (1.0 / x1))) * h))) } // W08-N1
        8 => { let h = ((En / x1)).th(); (((S * (1.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 - (S * (1.0 / x1))) * h))) } // W08-N2
        9 => { let h = ((En / x1)).th(); ((((S * (1.0 / 25.4f64)) * (2.0f64 - ((S * (1.0 / 25.4f64)) * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 - ((S * (1.0 / 25.4f64)) * (1.0 / x1))) * h))) } // W08-U1
        10 => { let h = (((En / 25.4f64) / x1)).th(); (((S * (2.0f64 - (S * (1.0 / x1)))) * h) / (1.0f64 + ((1.0f64 - (S * (1.0 / x1))) * h))) } // W08-U2
        _ => unreachable!(),
    }
}

/// S1 = S + Ps - Es
#[inline(always)]
pub fn W09(bug: u8, Es: V, Ps: V, S: V) -> V {
    match bug {
        0 => { ((S + Ps) - Es) } // right
        1 => { ((S - Ps) - Es) } // W09-S1
        2 => { ((S + Ps) + Es) } // W09-S2
        3 => { (S - Es) } // W09-M1
        4 => { (S + Ps) } // W09-M2
        5 => { ((S + (Ps * (1.0 / 25.4f64))) - Es) } // W09-U1
        6 => { ((S + Ps) - (Es * (1.0 / 25.4f64))) } // W09-U2
        _ => unreachable!(),
    }
}

/// Pc = S*(1 - (1 + (4/9*S/x1)**4)**(-0.25))
#[inline(always)]
pub fn W10(bug: u8, S: V, x1: V) -> V {
    match bug {
        0 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() }))) } // right
        1 => { (S * (1.0f64 + (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() }))) } // W10-S1
        2 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 - ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() }))) } // W10-S2
        3 => { (S * (1.0f64 - { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() })) } // W10-S3
        4 => { (S * 1.0f64) } // W10-M1
        5 => { (S * (1.0f64 - (1.0 / { let b = 1.0f64; b.sqrt().sqrt() }))) } // W10-M2
        6 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + (((((2.0f64 * 4.0f64) / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() }))) } // W10-N1
        7 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + (((((4.0f64 / 9.0f64) / 2.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() }))) } // W10-N2
        8 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(8)); b.sqrt().sqrt() }))) } // W10-N3
        9 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(2)); b.sqrt().sqrt() }))) } // W10-N4
        10 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt() }))) } // W10-N5
        11 => { (S * (1.0f64 - (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * S) * (1.0 / x1))).pw(4)); b.sqrt().sqrt().sqrt() }))) } // W10-N6
        12 => { ((S * (1.0 / 25.4f64)) * (1.0f64 - (1.0 / { let b = (1.0f64 + ((((4.0f64 / 9.0f64) * (S * (1.0 / 25.4f64))) * (1.0 / x1))).pw(4)); b.sqrt().sqrt() }))) } // W10-U1
        _ => unreachable!(),
    }
}

/// S1 = S - Pc
#[inline(always)]
pub fn W11(bug: u8, Pc: V, S: V) -> V {
    match bug {
        0 => { (S - Pc) } // right
        1 => { (S + Pc) } // W11-S1
        2 => { S } // W11-M1
        3 => { (S - (Pc * (1.0 / 25.4f64))) } // W11-U1
        _ => unreachable!(),
    }
}

/// Pr = Pc + (Pn - Ps)
#[inline(always)]
pub fn W12(bug: u8, Pc: V, Pn: f64, Ps: V) -> V {
    match bug {
        0 => { (Pc + (Pn - Ps)) } // right
        1 => { (Pc - (Pn - Ps)) } // W12-S1
        2 => { (Pc + (Pn + Ps)) } // W12-S2
        3 => { Pc } // W12-M1
        4 => { (Pc + Pn) } // W12-M2
        5 => { ((Pc * (1.0 / 25.4f64)) + (Pn - Ps)) } // W12-U1
        6 => { (Pc + ((Pn / 25.4f64) - Ps)) } // W12-U2
        7 => { (Pc + (Pn - (Ps * (1.0 / 25.4f64)))) } // W12-U3
        _ => unreachable!(),
    }
}

/// U9 = 0.9*Pr; U1 = 0.1*Pr
#[inline(always)]
pub fn W13(bug: u8, Pr: V) -> (V, V) {
    match bug {
        0 => { ((0.9f64 * Pr), (0.1f64 * Pr)) } // right
        1 => { ((1.8f64 * Pr), (0.1f64 * Pr)) } // W13-N1
        2 => { ((0.45f64 * Pr), (0.1f64 * Pr)) } // W13-N2
        3 => { ((0.9f64 * Pr), (0.2f64 * Pr)) } // W13-N3
        4 => { ((0.9f64 * Pr), (0.05f64 * Pr)) } // W13-N4
        5 => { ((0.9f64 * (Pr * (1.0 / 25.4f64))), (0.1f64 * (Pr * (1.0 / 25.4f64)))) } // W13-U1
        _ => unreachable!(),
    }
}

/// H1 = (t/x4)**2.5
#[inline(always)]
pub fn W14(bug: u8, t: f64, x4: f64) -> f64 {
    match bug {
        0 => { { let b = (t / x4); (b * b * b.sqrt()) } } // right
        1 => { ((t / x4)).pw(5) } // W14-N1
        2 => { { let b = (t / x4); (b * b.sqrt().sqrt()) } } // W14-N2
        _ => unreachable!(),
    }
}

/// H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 - t/x4)**2.5
#[inline(always)]
pub fn W15(bug: u8, t: f64, x4: f64) -> f64 {
    match bug {
        0 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // right
        1 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 + (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-S1
        2 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 + (t / x4)); (b * b * b.sqrt()) })) }) } // W15-S2
        3 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { 1.0f64 }) } // W15-M1
        4 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = 2.0f64; (b * b * b.sqrt()) })) }) } // W15-M2
        5 => { (if t <= x4 { (1.0f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N1
        6 => { (if t <= x4 { (0.25f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N2
        7 => { (if t <= x4 { (0.5f64 * ((t / x4)).pw(5)) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N3
        8 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b.sqrt().sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N4
        9 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (1.0f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N5
        10 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.25f64 * { let b = (2.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N6
        11 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (4.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N7
        12 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (1.0f64 - (t / x4)); (b * b * b.sqrt()) })) }) } // W15-N8
        13 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * ((2.0f64 - (t / x4))).pw(5))) }) } // W15-N9
        14 => { (if t <= x4 { (0.5f64 * { let b = (t / x4); (b * b * b.sqrt()) }) } else { (1.0f64 - (0.5f64 * { let b = (2.0f64 - (t / x4)); (b * b.sqrt().sqrt()) })) }) } // W15-N10
        _ => unreachable!(),
    }
}

/// F = x2*(R/x3)**3.5
#[inline(always)]
pub fn W16(bug: u8, R: V, x2: V, x3: V) -> V {
    match bug {
        0 => { (x2 * { let b = (R * (1.0 / x3)); (b * b * b * b.sqrt()) }) } // right
        1 => { (x2 * ((R * (1.0 / x3))).pw(7)) } // W16-N1
        2 => { (x2 * { let b = (R * (1.0 / x3)); (b * b.sqrt() * b.sqrt().sqrt()) }) } // W16-N2
        3 => { (x2 * { let b = ((R * (1.0 / 25.4f64)) * (1.0 / x3)); (b * b * b * b.sqrt()) }) } // W16-U1
        _ => unreachable!(),
    }
}

/// R1 = max(0, R + Q9 + F)
#[inline(always)]
pub fn W17(bug: u8, F: V, Q9: V, R: V) -> V {
    match bug {
        0 => { (V::splat(0.0f64)).max(((R + Q9) + F)) } // right
        1 => { (V::splat(0.0f64)).max(((R - Q9) + F)) } // W17-S1
        2 => { (V::splat(0.0f64)).max(((R + Q9) - F)) } // W17-S2
        3 => { (V::splat(0.0f64)).max((R + F)) } // W17-M1
        4 => { (V::splat(0.0f64)).max((R + Q9)) } // W17-M2
        5 => { (V::splat(0.0f64)).max(((R + (Q9 * (1.0 / 25.4f64))) + F)) } // W17-U1
        6 => { (V::splat(0.0f64)).max(((R + Q9) + (F * (1.0 / 25.4f64)))) } // W17-U2
        _ => unreachable!(),
    }
}

/// Qr = R*(1 - (1 + (R/x3)**4)**(-0.25))
#[inline(always)]
pub fn W18(bug: u8, R: V, x3: V) -> V {
    match bug {
        0 => { (R * (1.0f64 - (1.0 / { let b = (1.0f64 + ((R * (1.0 / x3))).pw(4)); b.sqrt().sqrt() }))) } // right
        1 => { (R * (1.0f64 + (1.0 / { let b = (1.0f64 + ((R * (1.0 / x3))).pw(4)); b.sqrt().sqrt() }))) } // W18-S1
        2 => { (R * (1.0f64 - (1.0 / { let b = (1.0f64 - ((R * (1.0 / x3))).pw(4)); b.sqrt().sqrt() }))) } // W18-S2
        3 => { (R * (1.0f64 - { let b = (1.0f64 + ((R * (1.0 / x3))).pw(4)); b.sqrt().sqrt() })) } // W18-S3
        4 => { (R * 1.0f64) } // W18-M1
        5 => { (R * (1.0f64 - (1.0 / { let b = 1.0f64; b.sqrt().sqrt() }))) } // W18-M2
        6 => { (R * (1.0f64 - (1.0 / { let b = (1.0f64 + ((R * (1.0 / x3))).pw(8)); b.sqrt().sqrt() }))) } // W18-N1
        7 => { (R * (1.0f64 - (1.0 / { let b = (1.0f64 + ((R * (1.0 / x3))).pw(2)); b.sqrt().sqrt() }))) } // W18-N2
        8 => { (R * (1.0f64 - (1.0 / { let b = (1.0f64 + ((R * (1.0 / x3))).pw(4)); b.sqrt() }))) } // W18-N3
        9 => { (R * (1.0f64 - (1.0 / { let b = (1.0f64 + ((R * (1.0 / x3))).pw(4)); b.sqrt().sqrt().sqrt() }))) } // W18-N4
        10 => { ((R * (1.0 / 25.4f64)) * (1.0f64 - (1.0 / { let b = (1.0f64 + (((R * (1.0 / 25.4f64)) * (1.0 / x3))).pw(4)); b.sqrt().sqrt() }))) } // W18-U1
        _ => unreachable!(),
    }
}

/// R1 = R - Qr
#[inline(always)]
pub fn W19(bug: u8, Qr: V, R: V) -> V {
    match bug {
        0 => { (R - Qr) } // right
        1 => { (R + Qr) } // W19-S1
        2 => { R } // W19-M1
        3 => { (R - (Qr * (1.0 / 25.4f64))) } // W19-U1
        _ => unreachable!(),
    }
}

/// Qd = max(0, Q1 + F)
#[inline(always)]
pub fn W20(bug: u8, F: V, Q1: V) -> V {
    match bug {
        0 => { (V::splat(0.0f64)).max((Q1 + F)) } // right
        1 => { (V::splat(0.0f64)).max((Q1 - F)) } // W20-S1
        2 => { (V::splat(0.0f64)).max(Q1) } // W20-M1
        3 => { (V::splat(0.0f64)).max(((Q1 * (1.0 / 25.4f64)) + F)) } // W20-U1
        4 => { (V::splat(0.0f64)).max((Q1 + (F * (1.0 / 25.4f64)))) } // W20-U2
        _ => unreachable!(),
    }
}

/// Q = Qr + Qd
#[inline(always)]
pub fn W21(bug: u8, Qd: V, Qr: V) -> V {
    match bug {
        0 => { (Qr + Qd) } // right
        1 => { (Qr - Qd) } // W21-S1
        2 => { Qr } // W21-M1
        3 => { ((Qr * (1.0 / 25.4f64)) + Qd) } // W21-U1
        4 => { (Qr + (Qd * (1.0 / 25.4f64))) } // W21-U2
        _ => unreachable!(),
    }
}

/// dec = 0.4093 * sin(2*pi/365*(284 + n))
#[inline(always)]
pub fn P01(bug: u8, n: f64) -> f64 {
    match bug {
        0 => { (0.4093f64 * ((((2.0f64 * pi) / 365.0f64) * (284.0f64 + n))).sin()) } // right
        1 => { (0.4093f64 * ((((2.0f64 * pi) / 365.0f64) * (284.0f64 - n))).sin()) } // P01-S1
        2 => { (0.4093f64 * ((((2.0f64 * pi) / 365.0f64) * 284.0f64)).sin()) } // P01-M1
        3 => { (0.8186f64 * ((((2.0f64 * pi) / 365.0f64) * (284.0f64 + n))).sin()) } // P01-N1
        4 => { (0.20465f64 * ((((2.0f64 * pi) / 365.0f64) * (284.0f64 + n))).sin()) } // P01-N2
        5 => { (0.4093f64 * (((((2.0f64 * 2.0f64) * pi) / 365.0f64) * (284.0f64 + n))).sin()) } // P01-N3
        6 => { (0.4093f64 * (((((2.0f64 * pi) / 365.0f64) / 2.0f64) * (284.0f64 + n))).sin()) } // P01-N4
        7 => { (0.4093f64 * ((((2.0f64 * pi) / 365.0f64) * (568.0f64 + n))).sin()) } // P01-N5
        8 => { (0.4093f64 * ((((2.0f64 * pi) / 365.0f64) * (142.0f64 + n))).sin()) } // P01-N6
        _ => unreachable!(),
    }
}

/// B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)
#[inline(always)]
pub fn P02(bug: u8, n: f64) -> f64 {
    match bug {
        0 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // right
        1 => { let B = (((2.0f64 * pi) / 365.0f64) * (n + 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-S1
        2 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) + (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-S2
        3 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) + (1.5f64 * (B).sin())) } // P02-S3
        4 => { let B = (((2.0f64 * pi) / 365.0f64) * n); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-M1
        5 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); ((9.87f64 * ((2.0f64 * B)).sin()) - (1.5f64 * (B).sin())) } // P02-M2
        6 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); ((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) } // P02-M3
        7 => { let B = ((((2.0f64 * 2.0f64) * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N1
        8 => { let B = ((((2.0f64 * pi) / 365.0f64) / 2.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N2
        9 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 162.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N3
        10 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 40.5f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N4
        11 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((19.74f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N5
        12 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((4.935f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N6
        13 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((4.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N7
        14 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((1.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N8
        15 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (15.06f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N9
        16 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (3.765f64 * (B).cos())) - (1.5f64 * (B).sin())) } // P02-N10
        17 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (3.0f64 * (B).sin())) } // P02-N11
        18 => { let B = (((2.0f64 * pi) / 365.0f64) * (n - 81.0f64)); (((9.87f64 * ((2.0f64 * B)).sin()) - (7.53f64 * (B).cos())) - (0.75f64 * (B).sin())) } // P02-N12
        _ => unreachable!(),
    }
}

/// ts = t + lon/15 + Et/60
#[inline(always)]
pub fn P03(bug: u8, Et: f64, lon: f64, t: f64) -> f64 {
    match bug {
        0 => { ((t + (lon / 15.0f64)) + (Et / 60.0f64)) } // right
        1 => { ((t - (lon / 15.0f64)) + (Et / 60.0f64)) } // P03-S1
        2 => { ((t + (lon / 15.0f64)) - (Et / 60.0f64)) } // P03-S2
        3 => { (t + (Et / 60.0f64)) } // P03-M1
        4 => { (t + (lon / 15.0f64)) } // P03-M2
        5 => { ((t + (lon / 30.0f64)) + (Et / 60.0f64)) } // P03-N1
        6 => { ((t + (lon / 7.5f64)) + (Et / 60.0f64)) } // P03-N2
        7 => { ((t + (lon / 15.0f64)) + (Et / 120.0f64)) } // P03-N3
        8 => { ((t + (lon / 15.0f64)) + (Et / 30.0f64)) } // P03-N4
        9 => { ((t + ((lon / 57.3f64) / 15.0f64)) + (Et / 60.0f64)) } // P03-U1
        10 => { ((t + (lon / 15.0f64)) + ((Et / 60.0f64) / 60.0f64)) } // P03-U2
        _ => unreachable!(),
    }
}

/// ha = pi/12 * (ts - 12)
#[inline(always)]
pub fn P04(bug: u8, ts: f64) -> f64 {
    match bug {
        0 => { ((pi / 12.0f64) * (ts - 12.0f64)) } // right
        1 => { ((pi / 12.0f64) * (ts + 12.0f64)) } // P04-S1
        2 => { ((pi / 12.0f64) * ts) } // P04-M1
        3 => { (((2.0f64 * pi) / 12.0f64) * (ts - 12.0f64)) } // P04-N1
        4 => { (((pi / 12.0f64) / 2.0f64) * (ts - 12.0f64)) } // P04-N2
        5 => { ((pi / 12.0f64) * (ts - 24.0f64)) } // P04-N3
        6 => { ((pi / 12.0f64) * (ts - 6.0f64)) } // P04-N4
        _ => unreachable!(),
    }
}

/// cosz = sin(lat)*sin(dec) + cos(lat)*cos(dec)*cos(ha)
#[inline(always)]
pub fn P05(bug: u8, dec: f64, ha: f64, lat: f64) -> f64 {
    match bug {
        0 => { (((lat).sin() * (dec).sin()) + (((lat).cos() * (dec).cos()) * (ha).cos())) } // right
        1 => { (((lat).sin() * (dec).sin()) - (((lat).cos() * (dec).cos()) * (ha).cos())) } // P05-S1
        2 => { ((lat).sin() * (dec).sin()) } // P05-M1
        3 => { ((((57.3f64 * lat)).sin() * (dec).sin()) + ((((57.3f64 * lat)).cos() * (dec).cos()) * (ha).cos())) } // P05-U1
        4 => { (((lat).sin() * ((57.3f64 * dec)).sin()) + (((lat).cos() * ((57.3f64 * dec)).cos()) * (ha).cos())) } // P05-U2
        5 => { (((lat).sin() * (dec).sin()) + (((lat).cos() * (dec).cos()) * ((57.3f64 * ha)).cos())) } // P05-U3
        _ => unreachable!(),
    }
}

/// cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)
#[inline(always)]
pub fn P06(bug: u8, az: f64, dec: f64, ha: f64, lat: f64, tilt: f64) -> f64 {
    match bug {
        0 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // right
        1 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) + ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-S1
        2 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) - ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-S2
        3 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) - (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-S3
        4 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) - ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-S4
        5 => { ((((((dec).sin() * (lat).sin()) * (tilt).cos()) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-M1
        6 => { ((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-M2
        7 => { ((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-M3
        8 => { ((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) } // P06-M4
        9 => { ((((((((57.3f64 * dec)).sin() * (lat).sin()) * (tilt).cos()) - (((((57.3f64 * dec)).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + (((((57.3f64 * dec)).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + ((((((57.3f64 * dec)).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + (((((57.3f64 * dec)).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-U1
        10 => { (((((((dec).sin() * ((57.3f64 * lat)).sin()) * (tilt).cos()) - ((((dec).sin() * ((57.3f64 * lat)).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * ((57.3f64 * lat)).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * ((57.3f64 * lat)).sin()) * (tilt).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * (ha).sin())) } // P06-U2
        11 => { (((((((dec).sin() * (lat).sin()) * ((57.3f64 * tilt)).cos()) - ((((dec).sin() * (lat).cos()) * ((57.3f64 * tilt)).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * ((57.3f64 * tilt)).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * ((57.3f64 * tilt)).sin()) * (az).cos()) * (ha).cos())) + ((((dec).cos() * ((57.3f64 * tilt)).sin()) * (az).sin()) * (ha).sin())) } // P06-U3
        12 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * ((57.3f64 * az)).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * (ha).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * ((57.3f64 * az)).cos()) * (ha).cos())) + ((((dec).cos() * (tilt).sin()) * ((57.3f64 * az)).sin()) * (ha).sin())) } // P06-U4
        13 => { (((((((dec).sin() * (lat).sin()) * (tilt).cos()) - ((((dec).sin() * (lat).cos()) * (tilt).sin()) * (az).cos())) + ((((dec).cos() * (lat).cos()) * (tilt).cos()) * ((57.3f64 * ha)).cos())) + (((((dec).cos() * (lat).sin()) * (tilt).sin()) * (az).cos()) * ((57.3f64 * ha)).cos())) + ((((dec).cos() * (tilt).sin()) * (az).sin()) * ((57.3f64 * ha)).sin())) } // P06-U5
        _ => unreachable!(),
    }
}

/// Ib = max(0, GHI - DHI) / cosz
#[inline(always)]
pub fn P07(bug: u8, DHI: f64, GHI: f64, cosz: f64) -> f64 {
    match bug {
        0 => { ((0.0f64).max((GHI - DHI)) / cosz) } // right
        1 => { ((0.0f64).max((GHI + DHI)) / cosz) } // P07-S1
        2 => { ((0.0f64).max(GHI) / cosz) } // P07-M1
        3 => { ((0.0f64).max(((3.6f64 * GHI) - DHI)) / cosz) } // P07-U1
        4 => { ((0.0f64).max((GHI - (3.6f64 * DHI))) / cosz) } // P07-U2
        _ => unreachable!(),
    }
}

/// K = 1 - 0.05*(1/cosi - 1)
#[inline(always)]
pub fn P08(bug: u8, cosi: f64) -> f64 {
    match bug {
        0 => { (1.0f64 - (0.05f64 * ((1.0f64 / cosi) - 1.0f64))) } // right
        1 => { (1.0f64 + (0.05f64 * ((1.0f64 / cosi) - 1.0f64))) } // P08-S1
        2 => { (1.0f64 - (0.05f64 * ((1.0f64 / cosi) + 1.0f64))) } // P08-S2
        3 => { 1.0f64 } // P08-M1
        4 => { (1.0f64 - (0.05f64 * (1.0f64 / cosi))) } // P08-M2
        5 => { (1.0f64 - (0.1f64 * ((1.0f64 / cosi) - 1.0f64))) } // P08-N1
        6 => { (1.0f64 - (0.025f64 * ((1.0f64 / cosi) - 1.0f64))) } // P08-N2
        _ => unreachable!(),
    }
}

/// Id = DHI*(1 + cos(tilt))/2
#[inline(always)]
pub fn P09(bug: u8, DHI: f64, tilt: f64) -> f64 {
    match bug {
        0 => { ((DHI * (1.0f64 + (tilt).cos())) / 2.0f64) } // right
        1 => { ((DHI * (1.0f64 - (tilt).cos())) / 2.0f64) } // P09-S1
        2 => { ((DHI * 1.0f64) / 2.0f64) } // P09-M1
        3 => { ((DHI * (1.0f64 + (tilt).cos())) / 4.0f64) } // P09-N1
        4 => { ((DHI * (1.0f64 + (tilt).cos())) / 1.0f64) } // P09-N2
        5 => { (((3.6f64 * DHI) * (1.0f64 + (tilt).cos())) / 2.0f64) } // P09-U1
        6 => { ((DHI * (1.0f64 + ((57.3f64 * tilt)).cos())) / 2.0f64) } // P09-U2
        _ => unreachable!(),
    }
}

/// Ig = GHI*0.2/2*(1 - cos(tilt))
#[inline(always)]
pub fn P10(bug: u8, GHI: f64, tilt: f64) -> f64 {
    match bug {
        0 => { (((GHI * 0.2f64) / 2.0f64) * (1.0f64 - (tilt).cos())) } // right
        1 => { (((GHI * 0.2f64) / 2.0f64) * (1.0f64 + (tilt).cos())) } // P10-S1
        2 => { (((GHI * 0.2f64) / 2.0f64) * 1.0f64) } // P10-M1
        3 => { ((GHI * ((2.0f64 * 0.2f64) / 2.0f64)) * (1.0f64 - (tilt).cos())) } // P10-N1
        4 => { ((GHI * ((0.2f64 / 2.0f64) / 2.0f64)) * (1.0f64 - (tilt).cos())) } // P10-N2
        5 => { ((((3.6f64 * GHI) * 0.2f64) / 2.0f64) * (1.0f64 - (tilt).cos())) } // P10-U1
        6 => { (((GHI * 0.2f64) / 2.0f64) * (1.0f64 - ((57.3f64 * tilt)).cos())) } // P10-U2
        _ => unreachable!(),
    }
}

/// G = Ib*cosi*K + Id + Ig
#[inline(always)]
pub fn P11(bug: u8, Ib: f64, Id: f64, Ig: f64, K: f64, cosi: f64) -> f64 {
    match bug {
        0 => { ((((Ib * cosi) * K) + Id) + Ig) } // right
        1 => { ((((Ib * cosi) * K) - Id) + Ig) } // P11-S1
        2 => { ((((Ib * cosi) * K) + Id) - Ig) } // P11-S2
        3 => { (((Ib * cosi) * K) + Ig) } // P11-M1
        4 => { (((Ib * cosi) * K) + Id) } // P11-M2
        5 => { (((((3.6f64 * Ib) * cosi) * K) + Id) + Ig) } // P11-U1
        6 => { ((((Ib * cosi) * K) + (3.6f64 * Id)) + Ig) } // P11-U2
        7 => { ((((Ib * cosi) * K) + Id) + (3.6f64 * Ig)) } // P11-U3
        _ => unreachable!(),
    }
}

/// Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7 + 3.8*w)
#[inline(always)]
pub fn P12(bug: u8, G: f64, Ta: f64, Tn: V, w: f64) -> V {
    match bug {
        0 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // right
        1 => { (Ta - (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-S1
        2 => { (Ta + (((((Tn + 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-S2
        3 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 - (3.8f64 * w))))) } // P12-S3
        4 => { V::splat(Ta) } // P12-M1
        5 => { (Ta + ((((Tn * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-M2
        6 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / 5.7f64))) } // P12-M3
        7 => { (Ta + (((((Tn - 40.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-N1
        8 => { (Ta + (((((Tn - 10.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-N2
        9 => { (Ta + ((((Tn - 20.0f64) * G) * ((2.0f64 * 9.5f64) / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-N3
        10 => { (Ta + ((((Tn - 20.0f64) * G) * ((9.5f64 / 800.0f64) / 2.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-N4
        11 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (11.4f64 + (3.8f64 * w))))) } // P12-N5
        12 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (2.85f64 + (3.8f64 * w))))) } // P12-N6
        13 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (7.6f64 * w))))) } // P12-N7
        14 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (1.9f64 * w))))) } // P12-N8
        15 => { (((1.8f64 * Ta) + 32.0f64) + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-U1
        16 => { (Ta + (((((Tn - 20.0f64) * (3.6f64 * G)) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * w))))) } // P12-U2
        17 => { (Ta + (((((Tn - 20.0f64) * G) * 9.5f64) * (1.0 / 800.0f64)) * (1.0 / (5.7f64 + (3.8f64 * (3.6f64 * w)))))) } // P12-U3
        _ => unreachable!(),
    }
}

/// Pd = P0*G/1000*(1 + gamma*(Tc - 25))
#[inline(always)]
pub fn P13(bug: u8, G: f64, P0: V, Tc: V, gamma: V) -> V {
    match bug {
        0 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * (Tc - 25.0f64)))) } // right
        1 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 - (gamma * (Tc - 25.0f64)))) } // P13-S1
        2 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * (Tc + 25.0f64)))) } // P13-S2
        3 => { (((P0 * G) * (1.0 / 1000.0f64)) * 1.0f64) } // P13-M1
        4 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * Tc))) } // P13-M2
        5 => { (((P0 * G) * (1.0 / 2000.0f64)) * (1.0f64 + (gamma * (Tc - 25.0f64)))) } // P13-N1
        6 => { (((P0 * G) * (1.0 / 500.0f64)) * (1.0f64 + (gamma * (Tc - 25.0f64)))) } // P13-N2
        7 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * (Tc - 50.0f64)))) } // P13-N3
        8 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * (Tc - 12.5f64)))) } // P13-N4
        9 => { (((P0 * (3.6f64 * G)) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * (Tc - 25.0f64)))) } // P13-U1
        10 => { (((P0 * G) * (1.0 / 1000.0f64)) * (1.0f64 + (gamma * (((1.8f64 * Tc) + 32.0f64) - 25.0f64)))) } // P13-U2
        _ => unreachable!(),
    }
}

/// z = Pd/Pa; eta = 0.9858 - 0.0162*z - 0.0059/z
#[inline(always)]
pub fn P14(bug: u8, Pa: V, Pd: V) -> V {
    match bug {
        0 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 - (0.0162f64 * z)) - (0.0059f64 / z)) } // right
        1 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 + (0.0162f64 * z)) - (0.0059f64 / z)) } // P14-S1
        2 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 - (0.0162f64 * z)) + (0.0059f64 / z)) } // P14-S2
        3 => { let z = (Pd * (1.0 / Pa)); (0.9858f64 - (0.0059f64 / z)) } // P14-M1
        4 => { let z = (Pd * (1.0 / Pa)); (0.9858f64 - (0.0162f64 * z)) } // P14-M2
        5 => { let z = (Pd * (1.0 / Pa)); ((1.9716f64 - (0.0162f64 * z)) - (0.0059f64 / z)) } // P14-N1
        6 => { let z = (Pd * (1.0 / Pa)); ((0.4929f64 - (0.0162f64 * z)) - (0.0059f64 / z)) } // P14-N2
        7 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 - (0.0324f64 * z)) - (0.0059f64 / z)) } // P14-N3
        8 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 - (0.0081f64 * z)) - (0.0059f64 / z)) } // P14-N4
        9 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 - (0.0162f64 * z)) - (0.0118f64 / z)) } // P14-N5
        10 => { let z = (Pd * (1.0 / Pa)); ((0.9858f64 - (0.0162f64 * z)) - (0.00295f64 / z)) } // P14-N6
        _ => unreachable!(),
    }
}

/// Pg = min(eta*Pd, Pa)
#[inline(always)]
pub fn P15(bug: u8, Pa: V, Pd: V, eta: V) -> V {
    match bug {
        0 => { ((eta * Pd)).min(Pa) } // right
        1 => { Pa } // P15-M1
        2 => { (eta * Pd) } // P15-M2
        _ => unreachable!(),
    }
}

/// dE = 0.5*Pg
#[inline(always)]
pub fn P16(bug: u8, Pg: V) -> V {
    match bug {
        0 => { (0.5f64 * Pg) } // right
        1 => { (1.0f64 * Pg) } // P16-N1
        2 => { (0.25f64 * Pg) } // P16-N2
        _ => unreachable!(),
    }
}
