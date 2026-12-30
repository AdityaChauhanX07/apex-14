//! Runs the jobs it reads from standard input, for check_bugs.py. One job a line: simulator|unit|bugs|settings
//! Prints the scored series, or "failed". `jobs lines <name> ...` prints the driven lines of those 2024 laps instead.
use rayon::prelude::*;
use sims::*;
use std::collections::HashMap;
use std::io::Read;

fn text(v: &[f64]) -> String {
    v.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(" ")
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let laps = |names: &[String]| -> HashMap<String, racing::Lap> {
        if names.is_empty() {
            return HashMap::new();
        }
        data::laps(2024).into_iter().filter(|(_, _, l)| names.contains(&l.name)).map(|(_, _, l)| (l.name.clone(), l)).collect()
    };
    if args.first().map_or(false, |a| a == "lines") {
        for (name, l) in laps(&args[1..]) {
            let at: Vec<f64> = l.at.iter().flat_map(|&(a, b, w)| [a as f64, b as f64, w]).collect();
            println!("{name}|{}|{}|{}", text(&l.k), text(&l.ds), text(&at));
        }
        return;
    }
    let mut all = String::new();
    std::io::stdin().read_to_string(&mut all).unwrap();
    let jobs: Vec<Vec<&str>> = all.lines().map(|l| l.split('|').collect()).collect();
    let mut names: Vec<String> = jobs.iter().filter(|j| j[0] == "racing").map(|j| j[1].to_string()).collect();
    names.sort();
    names.dedup();
    let laps = laps(&names);
    let rivers: HashMap<String, rivers::River> = data::rivers("trial").into_iter().map(|(r, _)| (r.name.clone(), r)).collect();
    let systems = data::solar_systems();
    let done: Vec<String> = jobs
        .par_iter()
        .map(|j| {
            let bugs: Vec<&str> = j[2].split_whitespace().collect();
            let mut x = [0.0; K];
            j[3].split(' ').enumerate().for_each(|(i, v)| x[i] = v.parse().unwrap());
            let out = match j[0] {
                "racing" => once(&racing::Racing::new(&laps[j[1]], Bugs::new(&places::RACING, &bugs)), &x),
                "rivers" => {
                    let (r, y) = j[1].split_once(' ').unwrap();
                    once(&rivers::Rivers::new(&rivers[r], y.parse().unwrap(), 4, Bugs::new(&places::RIVERS, &bugs)), &x)
                }
                _ => {
                    let (s, y) = j[1].split_once(' ').unwrap();
                    once(&solar::Solar::new(&data::solar(&systems, s, y.parse().unwrap()), Bugs::new(&places::SOLAR, &bugs)), &x)
                }
            };
            out.map_or("failed".into(), |o| text(&o))
        })
        .collect();
    println!("{}", done.join("\n"));
}
