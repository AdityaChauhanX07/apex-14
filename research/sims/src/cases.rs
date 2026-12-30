//! Random cases for testing: a unit, and 0 to 5 bugs drawn the way draw_sets.py does it.
use crate::*;
use rand::{rngs::StdRng, seq::SliceRandom, Rng};
use rayon::prelude::*;
use std::collections::HashMap;

pub enum Units {
    Racing(Vec<racing::Lap>),
    Rivers(Vec<(rivers::River, Vec<i32>)>),
    Solar(Vec<solar::Year>),
}

impl Units {
    /// the units of the trial run
    pub fn trial(sim: &str) -> Units {
        Units::load(sim, true, false)
    }
    /// units of the trial run or of the main runs, solar with or without the years set aside
    pub fn load(sim: &str, trial: bool, set_aside: bool) -> Units {
        match sim {
            "racing" => Units::Racing(data::laps(if trial { 2024 } else { 2025 }).into_iter().map(|l| l.2).collect()),
            "rivers" => Units::Rivers(data::rivers(if trial { "trial" } else { "main" })),
            "solar" => {
                let info: Vec<HashMap<String, String>> = data::solar_systems();
                let mut years: Vec<(String, i32)> = vec![];
                for s in data::solar_list().iter().filter(|s| s.group.starts_with("trial") == trial) {
                    years.extend(s.used.iter().map(|y| (s.system.clone(), *y)));
                    if set_aside {
                        years.extend(s.set_aside.iter().map(|y| (s.system.clone(), *y)));
                    }
                }
                years.sort();
                years.dedup(); // a system can serve both kinds of data
                Units::Solar(years.par_iter().map(|(s, y)| data::solar(&info, s, *y)).collect())
            }
            _ => panic!("no simulator {sim}"),
        }
    }
    pub fn settings(&self) -> &'static Settings {
        match self {
            Units::Racing(_) => &racing::SETTINGS,
            Units::Rivers(_) => &rivers::SETTINGS,
            Units::Solar(_) => &solar::SETTINGS,
        }
    }
    pub fn table(&self) -> &'static [(&'static str, &'static [&'static str])] {
        match self {
            Units::Racing(_) => &places::RACING,
            Units::Rivers(_) => &places::RIVERS,
            Units::Solar(_) => &places::SOLAR,
        }
    }
    /// number of units, a river with all its years counts as many
    pub fn len(&self) -> usize {
        match self {
            Units::Racing(l) => l.len(),
            Units::Rivers(r) => r.iter().map(|r| r.1.len()).sum(),
            Units::Solar(y) => y.len(),
        }
    }
    /// name, measured series and simulator of unit i with these bugs
    pub fn unit(&self, mut i: usize, bugs: Bugs) -> (String, Vec<f64>, Box<dyn Model + '_>) {
        match self {
            Units::Racing(l) => (l[i].name.clone(), l[i].measured.clone(), Box::new(racing::Racing::new(&l[i], bugs))),
            Units::Rivers(r) => {
                for (r, years) in r {
                    if i < years.len() {
                        return (format!("{} {}", r.name, years[i]), rivers::measured(r, years[i]), Box::new(rivers::Rivers::new(r, years[i], 4, bugs)));
                    }
                    i -= years.len();
                }
                panic!("no such unit")
            }
            Units::Solar(y) => (y[i].name.clone(), y[i].measured.clone(), Box::new(solar::Solar::new(&y[i], bugs))),
        }
    }
    /// Eight units for a test: from one place, or from eight. In racing no car is taken twice.
    pub fn eight(&self, one_place: bool, rng: &mut StdRng) -> Vec<usize> {
        let mut names: Vec<(usize, String)> = (0..self.len()).map(|i| (i, self.name(i))).collect();
        names.shuffle(rng);
        let part = |n: &str, k: usize| n.split(['_', ' ']).nth(k).unwrap().to_string();
        let racing = matches!(self, Units::Racing(_));
        loop {
            let first = part(&names[rng.gen_range(0..names.len())].1, 0);
            let (mut chosen, mut seen) = (vec![], vec![]);
            for (i, n) in &names {
                let (place, unit) = (part(n, 0), part(n, 1));
                let mark = if one_place { unit } else { place.clone() };
                if chosen.len() < 8 && (!one_place || place == first) && !((racing || !one_place) && seen.contains(&mark)) {
                    chosen.push(*i);
                    seen.push(mark);
                }
            }
            if chosen.len() == 8 {
                return chosen;
            }
        }
    }
    pub fn name(&self, i: usize) -> String {
        match self {
            Units::Racing(l) => l[i].name.clone(),
            Units::Solar(y) => y[i].name.clone(),
            Units::Rivers(r) => r.iter().flat_map(|(r, years)| years.iter().map(|y| format!("{} {y}", r.name))).nth(i).unwrap(),
        }
    }
    /// where to find each unit by the name it has in the plans
    pub fn index(&self, sim: &str) -> HashMap<String, usize> {
        let name = |i: usize| if sim == "racing" { format!("{}_{i}", self.name(i).split('_').next().unwrap()) } else { self.name(i).replace(' ', "_") };
        (0..self.len()).map(|i| (name(i), i)).collect()
    }
    /// n different places, then a type, then a bug of that type
    pub fn draw(&self, n: usize, rng: &mut StdRng) -> Vec<&'static str> {
        self.table()
            .choose_multiple(rng, n)
            .map(|(_, bugs)| {
                let kind = |b: &&str| b.split('-').nth(1).unwrap().chars().next().unwrap();
                let mut kinds: Vec<char> = bugs.iter().map(kind).collect();
                kinds.dedup();
                let t = kinds[rng.gen_range(0..kinds.len())];
                let of: Vec<&&str> = bugs.iter().filter(|b| kind(b) == t).collect();
                **of.choose(rng).unwrap()
            })
            .collect()
    }
}

pub fn variance(y: &[f64]) -> f64 {
    let m = y.iter().sum::<f64>() / y.len() as f64;
    y.iter().map(|v| (v - m).powi(2)).sum::<f64>() / y.len() as f64
}
