//! Reads the phase 4 data. Nothing here depends on a bug or a setting.
use crate::{racing::Lap, rivers::River, solar::Year};
use apex_correlate::driven::{build_driven_geometry, DrivenGeometry, DrivenLineMode};
use apex_correlate::metrics::resample_linear;
use apex_correlate::{import_telemetry, Mapping};
use apex_telemetry::ChannelId;
use apex_track::{load_track_json, Track};
use rayon::prelude::*;
use std::collections::HashMap;
use std::io::Read;
use std::path::{Path, PathBuf};

/// distance between two speed readings, and how far the driven line may be smoothed
const EVERY: f64 = 10.0;
const SMOOTH: f64 = 0.75;

pub fn research() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf()
}

/// a csv file as one map per row, for the small lists
pub fn table(path: &Path) -> Vec<HashMap<String, String>> {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let split = |l: &str| {
        let (mut cells, mut quoted) = (vec![String::new()], false);
        for c in l.chars() {
            match c {
                '"' => quoted = !quoted,
                ',' if !quoted => cells.push(String::new()),
                c => cells.last_mut().unwrap().push(c),
            }
        }
        cells
    };
    let mut lines = text.lines();
    let head = split(lines.next().unwrap());
    lines.map(|l| head.iter().cloned().zip(split(l)).collect()).collect()
}

fn lap(name: &str, track: &Track, file: &Path) -> (DrivenGeometry, Lap) {
    let t = import_telemetry(file, &Mapping::identity()).unwrap();
    let line = build_driven_geometry(track, &t, DrivenLineMode::Direct(SMOOTH)).unwrap();
    let (s, speed) = (t.channel(ChannelId::S).unwrap(), t.channel(ChannelId::Speed).unwrap());
    let (first, last) = ((s[0] / EVERY).ceil() as i64, (s[s.len() - 1] / EVERY).floor() as i64);
    let grid: Vec<f64> = (first..=last).map(|i| i as f64 * EVERY).collect();

    // points of the driven line in the order of their distance along the map
    let around = line.centerline_length;
    let place: Vec<f64> = line.station_per_segment.iter().map(|s| s.rem_euclid(around)).collect();
    let mut sorted: Vec<usize> = (0..place.len()).collect();
    sorted.sort_by(|&a, &b| place[a].partial_cmp(&place[b]).unwrap());
    let mut order: Vec<usize> = vec![];
    for i in sorted {
        if order.last().map_or(true, |&p| place[i] - place[p] > 1e-6) {
            order.push(i);
        }
    }
    let n = order.len();
    let at = grid
        .iter()
        .map(|g| {
            let q = g.rem_euclid(around);
            let next = order.partition_point(|&i| place[i] <= q);
            if next == 0 || next == n {
                let (from, to) = (place[order[n - 1]], place[order[0]] + around);
                let q = if next == 0 { q + around } else { q };
                (order[n - 1], order[0], (q - from) / (to - from))
            } else {
                let (a, b) = (order[next - 1], order[next]);
                (a, b, (q - place[a]) / (place[b] - place[a]))
            }
        })
        .collect();
    let (seg, n) = (&line.track.segments, line.track.segments.len());
    let ds = (0..n).map(|i| if i + 1 < n { seg[i + 1].s - seg[i].s } else { line.track.total_length - seg[i].s }).collect();
    let lap = Lap { name: name.into(), k: seg.iter().map(|x| x.curvature.abs()).collect(), ds, at, measured: resample_linear(s, speed, &grid), grid };
    (line, lap)
}

/// all kept laps of a season with their row in the index, and the driven line for the check against apex-14
pub fn laps(season: u32) -> Vec<(HashMap<String, String>, DrivenGeometry, Lap)> {
    let dir = research().join("data/racing");
    let index = table(&dir.join(format!("{season}/index.csv")));
    let mut tracks = HashMap::new();
    for r in &index {
        tracks.entry(r["circuit"].clone()).or_insert_with(|| load_track_json(&dir.join(format!("tracks/{}.json", r["circuit"]))).unwrap());
    }
    index
        .into_par_iter()
        .map(|r| {
            let (line, lap) = lap(&r["name"], &tracks[&r["circuit"]], &dir.join(format!("{season}/laps/{}.csv", r["name"])));
            (r, line, lap)
        })
        .collect()
}

fn numbers(cell: &str) -> f64 {
    if cell.is_empty() { f64::NAN } else { cell.parse().unwrap() }
}

/// all rivers of a group ("main" or "trial") with their good years
pub fn rivers(group: &str) -> Vec<(River, Vec<i32>)> {
    let list = table(&research().join("get_data/lists/rivers.csv"));
    list.into_par_iter()
        .filter(|r| r["group"] == group)
        .map(|r| {
            let text = std::fs::read_to_string(research().join(format!("data/rivers/{}.csv", r["gauge"]))).unwrap();
            let mut v = River { name: r["gauge"].clone(), lat: r["lat"].parse::<f64>().unwrap().to_radians(), year: vec![], day: vec![], rain: vec![], warmth: vec![], flow: vec![] };
            for l in text.lines().skip(1) {
                let c: Vec<&str> = l.split(',').collect();
                v.year.push(c[0].parse().unwrap());
                v.day.push(numbers(c[1]));
                v.rain.push(numbers(c[2]));
                v.warmth.push(numbers(c[3]));
                v.flow.push(numbers(c[4]));
            }
            (v, r["years"].split(' ').map(|y| y.parse().unwrap()).collect())
        })
        .collect()
}

fn npz(path: &Path, name: &str) -> Vec<f32> {
    let mut zip = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut raw = vec![];
    zip.by_name(&format!("{name}.npy")).unwrap().read_to_end(&mut raw).unwrap();
    let start = 10 + u16::from_le_bytes([raw[8], raw[9]]) as usize;
    assert!(String::from_utf8_lossy(&raw[10..start]).contains("'<f4'"));
    raw[start..].chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect()
}

/// days since 1 January 1970
fn day_number(date: &str) -> i64 {
    let p: Vec<i64> = date.split('-').map(|x| x.parse().unwrap()).collect();
    let (y, m) = if p[1] > 2 { (p[0], p[1] - 3) } else { (p[0] - 1, p[1] + 9) };
    365 * y + y / 4 - y / 100 + y / 400 + (153 * m + 2) / 5 + p[2] - 1 - 719468
}

pub struct SolarRow {
    pub group: String,
    pub system: String,
    pub used: Vec<i32>,
    pub set_aside: Vec<i32>,
}

pub fn solar_list() -> Vec<SolarRow> {
    let years = |s: &String| s.split(' ').map(|y| y.parse().unwrap()).collect();
    table(&research().join("get_data/lists/solar.csv"))
        .iter()
        .map(|r| SolarRow { group: r["group"].clone(), system: r["system"].clone(), used: years(&r["used"]), set_aside: years(&r["set_aside"]) })
        .collect()
}

/// one solar system in one year. A day runs from midnight to midnight by the sun
pub fn solar(systems: &[HashMap<String, String>], system: &str, year: i32) -> Year {
    let dir = research().join("data/solar");
    let s = systems.iter().find(|r| r["system"] == system).unwrap();
    let f = |k: &str| s[k].parse::<f64>().unwrap();
    let sun = dir.join(format!("sun/{system}_{year}.npz"));
    let [ghi, dhi, air, wind] = ["ghi", "dhi", "air_temperature", "wind_speed"].map(|n| npz(&sun, n));
    let first = day_number(&format!("{year}-01-01"));
    let days = ghi.len() / 48;
    let mut energy = vec![f64::NAN; days];
    for l in std::fs::read_to_string(dir.join(format!("energy/{system}.csv"))).unwrap().lines().skip(1) {
        let (d, e) = l.split_once(',').unwrap();
        let d = day_number(&d[..10]) - first;
        if (0..days as i64).contains(&d) {
            energy[d as usize] = numbers(e);
        }
    }
    let mut number = vec![-1i32; days];
    let mut measured = vec![];
    for d in 0..days {
        if energy[d].is_finite() {
            number[d] = measured.len() as i32;
            measured.push(energy[d]);
        }
    }
    let lon = f("lon");
    let day = (0..ghi.len())
        .map(|i| {
            let d = ((i as f64 * 30.0 + (lon * 4.0).round()) / 1440.0).floor();
            if d < 0.0 { -1 } else { number[d as usize] }
        })
        .collect();
    Year {
        name: format!("{system}_{year}"),
        lat: f("lat").to_radians(),
        lon,
        tilt: f("tilt").to_radians(),
        az: (f("azimuth") - 180.0).to_radians(),
        rated: f("kw") * 1000.0,
        ghi,
        dhi,
        air,
        wind,
        day,
        measured,
    }
}

pub fn solar_systems() -> Vec<HashMap<String, String>> {
    table(&research().join("data/solar/systems.csv"))
}
