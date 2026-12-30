//! What the reruns of section 9 of the design change: the score, the flow, or the number of tuned settings.
use crate::{cases::Units, once, Bugs, Model, Settings, K, V, X};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Change {
    Nothing,
    /// mean absolute error instead of the root mean square
    Absolute,
    /// rivers without the square root
    Flow,
    /// racing with three tuned settings, as in the pilot
    Three,
}

impl Change {
    /// The change a rerun is named after. "long" changes the search and nothing here.
    pub fn named(name: &str) -> Change {
        match name {
            "absolute" => Change::Absolute,
            "flow" => Change::Flow,
            "three" => Change::Three,
            _ => Change::Nothing,
        }
    }
    pub fn settings(self, units: &Units) -> Settings {
        let s = units.settings();
        // the search leaves every setting beyond the named ones at its untuned value
        let n = if self == Change::Three { 3 } else { s.names.len() };
        Settings { names: &s.names[..n], untuned: s.untuned, low: s.low, high: s.high, scale: s.scale }
    }
    /// measured series and simulator of a unit
    pub fn unit<'a>(self, units: &'a Units, i: usize, bugs: Bugs) -> (Vec<f64>, Box<dyn Model + 'a>) {
        let (_, y, m) = units.unit(i, bugs);
        match self {
            Change::Absolute => (y, Box::new(Absolute(m))),
            Change::Flow => (y.iter().map(|y| y * y).collect(), Box::new(Flow(m))),
            _ => (y, m),
        }
    }
}

struct Absolute<'a>(Box<dyn Model + 'a>);
impl Model for Absolute<'_> {
    fn len(&self) -> usize {
        self.0.len()
    }
    fn run(&self, x: &[V; K], out: &mut Vec<V>, room: &mut Vec<V>) -> V {
        self.0.run(x, out, room)
    }
    fn absolute(&self) -> bool {
        true
    }
}

/// the river simulator gives the square root of the flow
struct Flow<'a>(Box<dyn Model + 'a>);
impl Model for Flow<'_> {
    fn len(&self) -> usize {
        self.0.len()
    }
    fn run(&self, x: &[V; K], out: &mut Vec<V>, room: &mut Vec<V>) -> V {
        let ok = self.0.run(x, out, room);
        out.iter_mut().for_each(|o| *o = *o * *o);
        ok
    }
}

/// the error of one version at given settings, infinite if it fails
pub fn error(m: &dyn Model, y: &[f64], x: &X) -> f64 {
    once(m, x).map_or(f64::INFINITY, |o| {
        let gaps = o.iter().zip(y).map(|(a, b)| a - b);
        if m.absolute() { gaps.map(f64::abs).sum::<f64>() / y.len() as f64 } else { (gaps.map(|g| g * g).sum::<f64>() / y.len() as f64).sqrt() }
    })
}
