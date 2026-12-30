//! The three simulators of the study with every bug of bugs.csv as a switch, and the search that tunes them.
//!
//! Everything that depends on the settings is worked out for eight groups of settings at once (`V`).
pub mod cases;
pub mod changes;
pub mod data;
pub mod lines;
pub mod places;
pub mod racing;
pub mod rivers;
pub mod search;
pub mod solar;
pub mod table;

pub type V = wide::f64x8;
/// groups of settings in one call
pub const L: usize = 8;
/// most settings any simulator has
pub const K: usize = 5;
/// one group of settings
pub type X = [f64; K];

pub trait Num: Copy + std::ops::Mul<Output = Self> {
    /// whole powers by plain multiplying, the same on every machine
    #[inline(always)]
    fn pw(self, n: i32) -> Self {
        let two = self * self;
        match n {
            2 => two,
            4 => two * two,
            5 => two * two * self,
            7 => two * two * two * self,
            8 => (two * two) * (two * two),
            _ => unreachable!(),
        }
    }
    fn th(self) -> Self;
}
impl Num for f64 {
    fn th(self) -> f64 {
        self.tanh()
    }
}
impl Num for V {
    /// tanh for x >= 0, good to a few parts in 1e16
    #[inline(always)]
    fn th(self) -> V {
        let y = (self + self).fast_min(V::splat(44.0));
        let magic = V::splat(6755399441055744.0 + 1023.0); // 1.5 * 2^52, plus the exponent offset
        let shifted = y * std::f64::consts::LOG2_E + magic;
        let k = shifted - magic;
        let r = y - k * 0.693147180369123816490 - k * 1.90821492927058770002e-10;
        let mut p = V::splat(1.0 / 6227020800.0);
        for c in [479001600.0, 39916800.0, 3628800.0, 362880.0, 40320.0, 5040.0, 720.0, 120.0, 24.0, 6.0, 2.0] {
            p = p * r + 1.0 / c;
        }
        let e = V::from_bits(shifted.to_bits() << 52u32); // 2^k
        let m = e * (r + r * r * p) + (e - 1.0); // exp(2x) - 1
        m / (m + 2.0)
    }
}

/// which bug sits in each place, 0 for none. Places are in the order of equations.txt
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Bugs(pub [u8; 21]);
impl Bugs {
    pub fn new(table: &[(&str, &[&str])], names: &[&str]) -> Bugs {
        let mut b = Bugs::default();
        for n in names {
            let p = table.iter().position(|(p, _)| n.starts_with(p)).unwrap_or_else(|| panic!("no place for {n}"));
            assert_eq!(b.0[p], 0, "two bugs in one place: {n}");
            b.0[p] = 1 + table[p].1.iter().position(|x| x == n).unwrap_or_else(|| panic!("no bug {n}")) as u8;
        }
        b
    }
}

/// what the search needs to know about a simulator's settings
pub struct Settings {
    pub names: &'static [&'static str],
    pub untuned: X,
    pub low: X,
    pub high: X,
    pub scale: [Scale; K],
}

/// the scale the search works on. One step is a factor of e, or a plain amount, or e to the fourth for `Both`
#[derive(Clone, Copy)]
pub enum Scale {
    Log,
    Plain(f64),
    /// logarithmic on both sides of zero, for a setting that can have either sign and any size
    Both,
}

/// one unit of data with one version of its simulator, ready to run
pub trait Model: Sync {
    /// how many points are scored
    fn len(&self) -> usize;
    /// Fills `out` with the scored series for eight groups of settings. The result is 0 for a run that worked and NaN for
    /// one in which any step gave a number that is not finite.
    fn run(&self, x: &[V; K], out: &mut Vec<V>, room: &mut Vec<V>) -> V;
    /// scored by the mean absolute error instead of the root mean square, for one of the reruns
    fn absolute(&self) -> bool {
        false
    }
}

/// one run with one group of settings, None if it failed
pub fn once(m: &dyn Model, x: &X) -> Option<Vec<f64>> {
    let (mut out, mut room) = (vec![], vec![]);
    let ok = m.run(&x.map(V::splat), &mut out, &mut room).to_array()[0];
    (ok == 0.0).then(|| out.iter().map(|v| v.to_array()[0]).collect())
}
