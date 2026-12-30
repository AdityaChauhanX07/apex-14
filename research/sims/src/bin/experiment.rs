//! The experiments of section 6 of the design: experiment trial|main <simulator> <sets> <drawn>
//!
//! Goes down ../runs/plan_*.csv until <sets> bug sets count. The first <drawn> sets are tuned even if they do not count.
//! Adds two lines a set (one place, varied) to data/runs/<trial|main>_<simulator>.jsonl, and the tuned settings to a second
//! file. Started again, it goes on where it stopped. With MINUTES=110 in front it starts no new set after that time. What
//! the lines hold, u being one of the 8 units:
//!
//!   explained         share of the variance that the version with all five bugs explains in the typical unit, both kinds
//!   mean              [u] average of the measured series
//!   tuned             [u][96] error of each version with its own best settings. Version v holds bug i if bit i of v is
//!                     set, +32 with the first outside bug as well, +64 with the second. Only 32 if the set does not count
//!   untuned           [u][32] error at the untuned settings
//!   straight          [u][211] error of version w at the best settings of version v, for v from 1 to 31 and every w that
//!                     lacks some bugs of v, both counting up
//!   wrong             [u][64] error of v+32, then v+64, at the best settings of v
//!   unseen            [u][set-aside unit][32] error of v at its best settings on data it was not tuned on
//!   clean, noisy      [u][32] like tuned, on the two controls, and clean_straight, noisy_straight [u][80] like straight
//!                     for single fixes only
//!   shared            [u][32] error with one group of settings for all 8 units, and shared_straight [u][80]. Tuned to the
//!                     lowest root of the mean squared error over the units. Not for eight different rivers
//! An error is null if the run failed.
use rand::{rngs::StdRng, Rng, SeedableRng};
use rayon::prelude::*;
use sims::{cases::*, search::*, table::*, *};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::io::Write as _;
use std::time::Instant;

const N: usize = 32;

/// the 8 units together, with one group of settings
struct Shared<'a>(Vec<(Box<dyn Model + 'a>, f64)>);
impl Model for Shared<'_> {
    fn len(&self) -> usize {
        self.0.iter().map(|m| m.0.len()).sum()
    }
    fn run(&self, x: &[V; K], out: &mut Vec<V>, room: &mut Vec<V>) -> V {
        let (mut all, mut ok) = (Vec::with_capacity(self.len()), V::splat(0.0));
        for (m, weight) in &self.0 {
            ok += m.run(x, out, room);
            all.extend(out.iter().map(|o| *o * *weight));
        }
        *out = all;
        ok
    }
}

fn error(m: &dyn Model, y: &[f64], x: &X) -> f64 {
    once(m, x).map_or(f64::INFINITY, |o| (o.iter().zip(y).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / y.len() as f64).sqrt())
}

fn json(v: &[f64]) -> String {
    let n: Vec<String> = v.iter().map(|x| if x.is_finite() { format!("{x:.5e}") } else { "null".into() }).collect();
    format!("[{}]", n.join(","))
}
fn rows(v: &[Vec<f64>]) -> String {
    format!("[{}]", v.iter().map(|r| json(r)).collect::<Vec<_>>().join(","))
}
/// every digit, so that the stored settings give the stored error back
fn settings(fits: &[Vec<Fit>], k: usize) -> String {
    let list = |v: Vec<String>| format!("[{}]", v.join(","));
    list(fits.iter().map(|u| list(u.iter().map(|f| list(f.x[..k].iter().map(|x| format!("{x:e}")).collect())).collect())).collect())
}
fn errors(fits: &[Vec<Fit>]) -> Vec<Vec<f64>> {
    fits.iter().map(|u| u.iter().map(|f| f.error).collect()).collect()
}
fn single() -> Vec<(usize, usize)> {
    (1..N).flat_map(|v| (0..5).filter(move |i| v >> i & 1 == 1).map(move |i| (v, v ^ 1 << i))).collect()
}
fn several() -> Vec<(usize, usize)> {
    (1..N).flat_map(|v| (0..v).filter(move |w| w & v == *w).map(move |w| (v, w))).collect()
}

struct Data {
    kind: &'static str,
    names: Vec<String>,
    units: Vec<usize>,
    aside: Vec<Vec<usize>>,
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (run, sim, sets, drawn): (_, _, usize, usize) = (&a[1], &a[2], a[3].parse().unwrap(), a[4].parse().unwrap());
    let units = Units::load(sim, run == "trial", true);
    let (s, k) = (units.settings(), units.settings().names.len());
    let index: HashMap<String, usize> = (0..units.len())
        .map(|i| {
            let name = units.name(i);
            (if sim == "racing" { format!("{}_{i}", name.split('_').next().unwrap()) } else { name.replace(' ', "_") }, i)
        })
        .collect();
    let find = |n: &str| *index.get(n).unwrap_or_else(|| panic!("no unit {n}"));

    let dir = data::research().join("data/runs");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("{run}_{sim}.jsonl"));
    let done: HashSet<usize> = std::fs::read_to_string(&path)
        .unwrap_or_default()
        .lines()
        .filter_map(|l| l.strip_prefix("{\"set\":")?.split(',').next()?.parse().ok())
        .collect();
    let mut counted = std::fs::read_to_string(&path).unwrap_or_default().lines().filter(|l| l.contains("\"kind\":\"one\",\"counts\":true")).count();
    let open = |p: &std::path::Path| std::fs::OpenOptions::new().create(true).append(true).open(p).unwrap();
    let (mut file, mut second) = (open(&path), open(&dir.join(format!("{run}_{sim}_settings.jsonl"))));
    let git = |args: &[&str]| String::from_utf8(std::process::Command::new("git").args(args).current_dir(data::research()).output().unwrap().stdout).unwrap().trim().to_string();
    let changed = !git(&["status", "--porcelain", "--untracked-files=no"]).is_empty();
    writeln!(file, "{{\"start\":\"{}\",\"changed\":{changed},\"simulator\":\"{sim}\",\"run\":\"{run}\",\"search\":\"{ALONE:?} {AGAIN:?} {ROUNDS}\"}}", git(&["rev-parse", "HEAD"])).unwrap();

    let plan = data::table(&data::research().join(format!("runs/plan_{run}_{sim}.csv")));
    let mut near = flips(5);
    near.iter_mut().enumerate().for_each(|(v, n)| n.extend([v + N, v + 2 * N]));
    for add in [N, 2 * N] {
        near.extend((0..N).map(|v| flips(5)[v].iter().map(|w| w + add).chain([v]).collect::<Vec<_>>()));
    }
    let (one_fix, any_fix) = (single(), several());

    let (began, minutes) = (Instant::now(), std::env::var("MINUTES").map_or(f64::INFINITY, |m| m.parse().unwrap()));
    for row in &plan {
        if began.elapsed().as_secs_f64() > 60.0 * minutes {
            println!("{sim}: stopped after {minutes} minutes, {counted} count so far");
            return;
        }
        let set: usize = row["set"].parse().unwrap();
        if counted >= sets && set >= drawn {
            break;
        }
        if done.contains(&set) {
            continue;
        }
        let t = Instant::now();
        let bugs: Vec<&str> = row["bugs"].split(' ').collect();
        let outside: Vec<&str> = row["outside"].split(' ').collect();
        let both = ["one", "varied"].map(|kind| {
            let names: Vec<String> = row[kind].split(' ').map(String::from).collect();
            let aside = row[&format!("{kind}_aside")].split(' ').map(|u| u.split(',').map(find).collect()).collect();
            Data { kind, units: names.iter().map(|n| find(n)).collect(), names, aside }
        });
        let explained: Vec<f64> = both.iter().map(|d| 1.0 - left_over(&units, &d.units, &bugs, &ALONE, 1000 * set as u64)).collect();
        let counts = explained.iter().all(|e| *e >= 0.5);
        if !counts && set >= drawn {
            writeln!(file, "{{\"set\":{set},\"counts\":false,\"explained\":{}}}", json(&explained)).unwrap();
            continue;
        }

        let mut lines = [String::new(), String::new()];
        for (which, d) in both.iter().enumerate() {
            let seed = (100 * set + 10 * which) as u64;
            let nv = if counts { 3 * N } else { N };
            let versions: Vec<Bugs> = (0..nv)
                .map(|v| {
                    let mut b: Vec<&str> = (0..5).filter(|i| v % N >> i & 1 == 1).map(|i| bugs[i]).collect();
                    if v >= N {
                        b.push(outside[v / N - 1]);
                    }
                    Bugs::new(units.table(), &b)
                })
                .collect();
            let model = |u: usize, v: usize| units.unit(d.units[u], versions[v]).2;
            let effort = (&ALONE, &AGAIN, ROUNDS);
            let y: Vec<Vec<f64>> = d.units.iter().map(|&u| units.unit(u, Bugs::default()).1).collect();
            let near_now: Vec<Vec<usize>> = near[..nv].iter().map(|n| n.iter().copied().filter(|w| *w < nv).collect()).collect();
            let real = tune_versions(nv, s, model, &y, &near_now, |_, _| vec![], effort, seed);
            let all = |f: &(dyn Fn(usize) -> Vec<f64> + Sync)| -> Vec<Vec<f64>> { (0..8).into_par_iter().map(|u| f(u)).collect() };
            // error of version w at the settings that `fits` found for version v
            let at = |fits: &[Vec<Fit>], y: &[Vec<f64>], pairs: &[(usize, usize)]| -> Vec<Vec<f64>> {
                all(&|u| pairs.iter().map(|&(v, w)| error(&*model(u, w), &y[u], &fits[u][v].x)).collect())
            };

            let line = &mut lines[which];
            let head = format!("{{\"set\":{set},\"kind\":\"{}\",\"counts\":{counts}", d.kind);
            write!(line, "{head},\"explained\":{},\"bugs\":\"{}\",\"outside\":\"{}\",\"units\":\"{}\"", json(&explained), row["bugs"], row["outside"], d.names.join(" ")).unwrap();
            write!(line, ",\"mean\":{}", json(&y.iter().map(|y| y.iter().sum::<f64>() / y.len() as f64).collect::<Vec<_>>())).unwrap();
            write!(line, ",\"tuned\":{}", rows(&errors(&real))).unwrap();
            write!(line, ",\"untuned\":{}", rows(&all(&|u| (0..N).map(|v| error(&*model(u, v), &y[u], &s.untuned)).collect()))).unwrap();
            write!(line, ",\"straight\":{}", rows(&at(&real, &y, &any_fix))).unwrap();
            let unseen: Vec<String> = (0..8)
                .into_par_iter()
                .map(|u| {
                    rows(
                        &d.aside[u]
                            .iter()
                            .map(|&other| {
                                let y = units.unit(other, Bugs::default()).1;
                                (0..N).map(|v| error(&*units.unit(other, versions[v]).2, &y, &real[u][v].x)).collect()
                            })
                            .collect::<Vec<_>>(),
                    )
                })
                .collect();
            write!(line, ",\"unseen\":[{}]", unseen.join(",")).unwrap();
            let mut kept = format!("{head},\"real\":{}", settings(&real, k));

            if counts {
                let wrong: Vec<(usize, usize)> = [N, 2 * N].iter().flat_map(|w| (0..N).map(move |v| (v, v + w))).collect();
                write!(line, ",\"wrong\":{}", rows(&at(&real, &y, &wrong))).unwrap();

                // the controls: the bug-free tuned output, and the same with the real misfit moved to the wrong time
                let mut rng = StdRng::seed_from_u64(77_000_000 + seed);
                let right: Vec<Vec<f64>> = (0..8).map(|u| once(&*model(u, 0), &real[u][0].x).unwrap()).collect();
                let noisy: Vec<Vec<f64>> = (0..8)
                    .map(|u| {
                        let n = y[u].len();
                        let least = if sim == "racing" { n.div_ceil(10) } else { 30 };
                        let by = rng.gen_range(least..=n - least);
                        (0..n).map(|i| right[u][i] + y[u][(i + by) % n] - right[u][(i + by) % n]).collect()
                    })
                    .collect();
                for (name, series, more) in [("clean", &right, 1), ("noisy", &noisy, 2)] {
                    let fits = tune_versions(N, s, model, series, &flips(5), |u, v| vec![real[u][v].x], effort, seed + more);
                    write!(line, ",\"{name}\":{},\"{name}_straight\":{}", rows(&errors(&fits)), rows(&at(&fits, series, &one_fix))).unwrap();
                    write!(kept, ",\"{name}\":{}", settings(&fits, k)).unwrap();
                }

                if sim != "rivers" || d.kind == "one" {
                    let weight: Vec<f64> = y.iter().map(|y| 1.0 / (8.0 * y.len() as f64).sqrt()).collect();
                    let joint: Vec<f64> = y.iter().zip(&weight).flat_map(|(y, w)| y.iter().map(move |v| v * w)).collect();
                    let together = |_: usize, v: usize| -> Box<dyn Model + '_> { Box::new(Shared((0..8).map(|u| (model(u, v), weight[u])).collect())) };
                    let fits = tune_versions(N, s, together, &[joint], &flips(5), |_, v| (0..8).map(|u| real[u][v].x).collect(), effort, seed + 3);
                    let every: Vec<Vec<Fit>> = (0..8).map(|_| fits[0].clone()).collect();
                    let own: Vec<(usize, usize)> = (0..N).map(|v| (v, v)).collect();
                    write!(line, ",\"shared\":{},\"shared_straight\":{}", rows(&at(&every, &y, &own)), rows(&at(&every, &y, &one_fix))).unwrap();
                    write!(kept, ",\"shared\":{}", settings(&fits, k)).unwrap();
                }
            }
            writeln!(second, "{kept}}}").unwrap();
        }
        let seconds = t.elapsed().as_secs_f64();
        counted += counts as usize;
        let text: String = lines.iter().map(|l| format!("{l},\"seconds\":{seconds:.1}}}\n")).collect();
        file.write_all(text.as_bytes()).unwrap();
        println!("{sim} set {set}: {} {seconds:.0} s, {counted} count so far", if counts { "counts," } else { "does not count," });
    }
}
