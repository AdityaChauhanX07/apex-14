use crate::*;
use apex_correlate::driven::{build_driven_geometry, DrivenLineMode};
use apex_correlate::metrics::{resample_linear, resample_periodic};
use apex_correlate::{import_telemetry, Mapping};
use apex_physics::CarParams;
use apex_telemetry::ChannelId;
use apex_track::{load_track_json, Track};
use rayon::prelude::*;
use std::{collections::HashMap, path::Path};
pub struct Lap {
    pub name: String,
    pub track: Track,
    pub order: Vec<usize>,
    pub st: Vec<f64>,
    pub l: f64,
    pub grid: Vec<f64>,
    pub meas: Vec<f64>,
}
/// parameter order everywhere: lift, drag, power, grip, mass, brake
pub type P6 = [f64; 6];
pub const LO: P6 = [0.05, 0.01, 0.05, 0.5, 400.0, 0.1];
pub const HI: P6 = [25.0, 8.0, 6.0, 5.0, 1600.0, 5.0];
pub fn car(p: &P6) -> CarParams {
    let b = CarParams::f1_2024_calibrated();
    let mut c = b.clone();
    c.lift_coeff = p[0];
    c.drag_coeff = p[1];
    c.max_drive_force = b.max_drive_force * p[2];
    c.tire_mu = p[3];
    c.mass = p[4];
    c.max_brake_force = b.max_brake_force * p[5];
    c
}
pub fn trace(lap: &Lap, p: &P6, s: S) -> (Vec<f64>, f64) {
    let (v, t) = sim(&lap.track, &car(p), s);
    let sp: Vec<f64> = lap.order.iter().map(|&i| v[i]).collect();
    (resample_periodic(&lap.st, &sp, lap.l, &lap.grid), t)
}
pub fn load_all(tdir: &str, ldir: &str, pat: &str) -> Vec<Lap> {
    let mut tracks = HashMap::new();
    for e in std::fs::read_dir(tdir).unwrap() {
        let p = e.unwrap().path();
        if p.extension().map(|x| x == "json").unwrap_or(false) {
            tracks.insert(
                p.file_stem().unwrap().to_str().unwrap().to_string(),
                load_track_json(&p).unwrap(),
            );
        }
    }
    let mut files: Vec<String> = std::fs::read_dir(ldir)
        .unwrap()
        .map(|e| e.unwrap().path().to_str().unwrap().to_string())
        .filter(|p| p.ends_with(".al.csv") && (pat.is_empty() || pat.split('|').any(|q| p.contains(q))))
        .collect();
    files.sort();
    files
        .par_iter()
        .filter_map(|f| {
            let name = Path::new(f).file_name()?.to_str()?.replace(".al.csv", "");
            let tr = tracks.get(name.split('_').next()?)?;
            let tel = import_telemetry(Path::new(f), &Mapping::identity()).ok()?;
            let geom = build_driven_geometry(tr, &tel, DrivenLineMode::Direct(0.75)).ok()?;
            let (l, step) = (geom.centerline_length, 10.0);
            let (ms, mv) = (tel.channel(ChannelId::S)?, tel.channel(ChannelId::Speed)?);
            let (lo, hi) = ((ms[0] / step).ceil() * step, (ms[ms.len() - 1] / step).floor() * step);
            let mut grid = vec![];
            let mut g = lo;
            while g <= hi + 1e-9 {
                grid.push(g);
                g += step;
            }
            let meas = resample_linear(ms, mv, &grid);
            let md: Vec<f64> = geom.station_per_segment.iter().map(|s| s.rem_euclid(l)).collect();
            let mut ord: Vec<usize> = (0..md.len()).collect();
            ord.sort_by(|&a, &b| md[a].partial_cmp(&md[b]).unwrap());
            let (mut ko, mut st, mut last) = (vec![], vec![], f64::NEG_INFINITY);
            for i in ord {
                if md[i] - last > 1e-6 {
                    ko.push(i);
                    st.push(md[i]);
                    last = md[i];
                }
            }
            Some(Lap {
                name,
                track: geom.track,
                order: ko,
                st,
                l,
                grid,
                meas,
            })
        })
        .collect()
}
