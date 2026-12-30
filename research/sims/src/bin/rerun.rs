//! The reruns of section 9 of the design: rerun trial|main absolute|flow|three|long <simulator> <sets>
//!
//! Takes the first <sets> bug sets that count from data/runs/<trial|main>_<simulator>.jsonl, with the same units, and tunes
//! the 32 versions without outside bugs on real data again. Adds two lines a set (one place, varied) to
//! data/runs/<trial|main>_<change>_<simulator>.jsonl, and the settings to a second file:
//!
//!   tuned             [u][v] error of version v tuned on unit u
//!   straight          [u][p] the error straight after one fix, over the 80 pairs (v, v without bug i), v and i rising
//!
//! long: every version alone gets the search that is ten times as long, and later rounds also start from the settings of the
//! main runs. MINUTES=110 in front works as in `experiment`.
use rayon::prelude::*;
use sims::{cases::*, changes::*, lines::*, search::*, table::*, *};
use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (run, what, sim, sets): (_, _, _, usize) = (&a[1], &a[2], &a[3], a[4].parse().unwrap());
    assert!(["absolute", "flow", "three", "long"].contains(&what.as_str()) && (what != "flow" || sim == "rivers") && (what != "three" || sim == "racing"));
    let (change, units) = (Change::named(what), Units::load(sim, run == "trial", false));
    let s = change.settings(&units);
    let k = s.names.len();
    let index = units.index(sim);

    let dir = data::research().join("data/runs");
    let read = |name: String| std::fs::read_to_string(dir.join(name)).unwrap_or_default();
    let table = read(format!("{run}_{sim}.jsonl"));
    let mut kept: HashMap<String, String> = HashMap::new();
    if what == "long" {
        kept.extend(read(format!("{run}_{sim}_settings.jsonl")).lines().filter(|l| l.contains("\"kind\"")).map(|l| (head(l), l.to_string())));
    }
    let name = format!("{run}_{what}_{sim}");
    let done: HashSet<String> = read(format!("{name}.jsonl")).lines().map(head).collect();
    let open = |n: String| std::fs::OpenOptions::new().create(true).append(true).open(dir.join(n)).unwrap();
    let (mut file, mut second) = (open(format!("{name}.jsonl")), open(format!("{name}_settings.jsonl")));

    let fixes: Vec<(usize, usize)> = (1..32).flat_map(|v| (0..5).filter(move |i| v >> i & 1 == 1).map(move |i| (v, v ^ 1 << i))).collect();
    let numbers = |v: Vec<f64>| format!("[{}]", v.iter().map(|x| if x.is_finite() { format!("{x:.5e}") } else { "null".into() }).collect::<Vec<_>>().join(","));
    let rows = |v: Vec<Vec<f64>>| format!("[{}]", v.into_iter().map(numbers).collect::<Vec<_>>().join(","));

    let (began, minutes) = (Instant::now(), std::env::var("MINUTES").map_or(f64::INFINITY, |m| m.parse().unwrap()));
    let counting: Vec<&str> = table.lines().filter(|l| l.contains("\"kind\"") && l.contains("\"counts\":true")).collect();
    assert!(counting.len() >= 2 * sets, "only {} sets count so far", counting.len() / 2);
    for (n, line) in counting[..2 * sets].iter().enumerate() {
        if done.contains(&head(line)) {
            continue;
        }
        if began.elapsed().as_secs_f64() > 60.0 * minutes {
            println!("{sim} {what}: stopped after {minutes} minutes at {n} of {} data sets", 2 * sets);
            return;
        }
        let t = Instant::now();
        let set: usize = head(line).split(':').nth(1).unwrap().split('"').next().unwrap().parse().unwrap();
        let (bugs, names) = (word(line, "bugs"), word(line, "units"));
        let bugs: Vec<&str> = bugs.split(' ').collect();
        let eight: Vec<usize> = names.split(' ').map(|n| index[n]).collect();
        let versions: Vec<Bugs> = mixes(5).iter().map(|m| Bugs::new(units.table(), &m.iter().map(|&i| bugs[i]).collect::<Vec<_>>())).collect();
        let model = |u: usize, v: usize| change.unit(&units, eight[u], versions[v]).1;
        let y: Vec<Vec<f64>> = eight.iter().map(|&u| change.unit(&units, u, Bugs::default()).0).collect();
        let from = kept.get(&head(line)).map(|l| (list(l, "real"), list(line, "tuned").len() / 8));
        let extra = |u: usize, v: usize| -> Vec<X> {
            let Some((x, nv)) = &from else { return vec![] };
            let at = (u * nv + v) * k;
            x[at..at + k].iter().copied().collect::<Option<Vec<f64>>>().map(|x| std::array::from_fn(|i| if i < k { x[i] } else { 0.0 })).into_iter().collect()
        };
        assert!(what != "long" || from.is_some(), "no settings for {}", head(line));
        let effort = (if what == "long" { &LONG } else { &ALONE }, &AGAIN, ROUNDS);
        let fits = tune_versions(32, &s, model, &y, &flips(5), extra, effort, 500_000 + n as u64);

        let straight: Vec<Vec<f64>> = (0..8).into_par_iter().map(|u| fixes.iter().map(|&(v, w)| error(&*model(u, w), &y[u], &fits[u][v].x)).collect()).collect();
        let kind = word(line, "kind");
        let start = format!("{{\"set\":{set},\"kind\":\"{kind}\"");
        let x: Vec<String> = fits.iter().flatten().map(|f| format!("[{}]", f.x[..k].iter().map(|x| format!("{x:e}")).collect::<Vec<_>>().join(","))).collect();
        writeln!(second, "{start},\"real\":[{}]}}", x.chunks(32).map(|c| format!("[{}]", c.join(","))).collect::<Vec<_>>().join(",")).unwrap();
        let mean = numbers(y.iter().map(|y| y.iter().sum::<f64>() / y.len() as f64).collect());
        let tuned = rows(fits.iter().map(|u| u.iter().map(|f| f.error).collect()).collect());
        let seconds = t.elapsed().as_secs_f64();
        writeln!(file, "{start},\"counts\":true,\"bugs\":\"{}\",\"units\":\"{names}\",\"mean\":{mean},\"tuned\":{tuned},\"straight\":{},\"seconds\":{seconds:.1}}}", bugs.join(" "), rows(straight)).unwrap();
        println!("{sim} {what} set {set} {kind}: {seconds:.0} s");
    }
}
