//! The bug-free lap simulator against apex-14's own code, reading of the speeds included: every kept lap of the seasons
//! given, at the untuned settings and at 5 random ones. Then what the tie rule of racing.rs changes on the same laps.
use apex_correlate::{driven::geometry_to_trace, metrics::resample_periodic};
use apex_physics::{qss_lap_sim, CarParams};
use rand::{rngs::StdRng, Rng, SeedableRng};
use rayon::prelude::*;
use sims::*;

fn main() {
    let s = &racing::SETTINGS;
    for season in std::env::args().skip(1) {
        let laps = data::laps(season.parse().unwrap());
        // largest gap to apex-14, largest change by the tie rule, largest RMS change by the tie rule
        let gaps: Vec<[f64; 3]> = laps
            .par_iter()
            .enumerate()
            .map(|(i, (_, line, lap))| {
                let mut rng = StdRng::seed_from_u64(1406 + i as u64);
                let mut worst = [0.0f64; 3];
                for t in 0..6 {
                    let x: X = std::array::from_fn(|k| if t == 0 { s.untuned[k] } else { rng.gen_range(s.low[k].ln()..s.high[k].ln()).exp() });
                    let mut car = CarParams::f1_2024_calibrated();
                    (car.lift_coeff, car.drag_coeff, car.max_drive_force, car.max_brake_force, car.tire_mu) = (x[0], x[1], x[2], x[3], x[4]);
                    let trace = geometry_to_trace(line, &qss_lap_sim(&line.track, &car));
                    let theirs = resample_periodic(&trace.station, &trace.speed, line.centerline_length, &lap.grid);
                    let run = |ties| once(&racing::Racing { ties, ..racing::Racing::new(lap, Bugs::default()) }, &x).expect("the bug-free simulator failed");
                    let (plain, ours) = (run(false), run(true));
                    let gap = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
                    let rms = (plain.iter().zip(&ours).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / ours.len() as f64).sqrt();
                    for (w, g) in worst.iter_mut().zip([gap(&plain, &theirs), gap(&plain, &ours), rms]) {
                        *w = w.max(g);
                    }
                }
                worst
            })
            .collect();
        let top = |k: usize| gaps.iter().map(|g| g[k]).fold(0.0, f64::max);
        println!("racing {season}: {} laps, 6 groups of settings each, largest gap to apex-14 {:.0e} m/s", laps.len(), top(0));
        println!("racing {season}: the tie rule changes a speed by {:.0e} m/s at most, a lap by {:.0e} m/s RMS at most", top(1), top(2));
    }
}
