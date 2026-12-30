//! Tuning: random starting points, least squares from the best ones, then a direct search. See section 5 of 03-design.md.
//!
//! The simulators run eight groups of settings at once, so every step here asks for eight.
use crate::{Model, Scale, Settings, K, L, V, X};
use rand::{rngs::StdRng, Rng, SeedableRng};
use rand_distr::StandardNormal;

/// how long to search
#[derive(Clone, Copy, Debug)]
pub struct Effort {
    /// random starting points, in eights
    pub random: usize,
    /// size of the population bred from the best of them, in eights, and for how many rounds
    pub herd: usize,
    pub breed: usize,
    /// how many of them are followed with a few least-squares steps
    pub follow: usize,
    pub few: usize,
    /// how many of the flattest directions are walked to the limits, both ways, from the best end so far
    pub walk: usize,
    pub few_far: usize,
    /// how many of the ends get a direct search
    pub polish: usize,
    /// most rounds of eight in a direct search
    pub rounds: usize,
}

/// The search of the study: `ALONE` for each version by itself, then `AGAIN` from the settings of its neighbours.
/// `LONG` is about ten times as long as both together and only serves as a test.
pub const ALONE: Effort = Effort { random: 16, herd: 6, breed: 30, follow: 3, few: 20, walk: 3, few_far: 8, polish: 0, rounds: 0 };
pub const AGAIN: Effort = Effort { random: 0, herd: 0, breed: 0, follow: 6, few: 25, walk: 0, few_far: 0, polish: 1, rounds: 60 };
pub const ROUNDS: usize = 2;
pub const LONG: Effort = Effort { random: 160, herd: 32, breed: 160, follow: 16, few: 25, walk: 5, few_far: 12, polish: 4, rounds: 150 };

#[derive(Clone, Copy, Debug)]
pub struct Fit {
    pub x: X,
    /// RMS error, infinite if no settings gave a finite result
    pub error: f64,
    /// calls of the simulator, eight runs each
    pub calls: usize,
}

const NONE: f64 = f64::INFINITY;
/// step for the slopes, on the scale the search works on
const H: f64 = 1e-4;

/// Settings on the scale of the search, counted from the untuned value.
pub fn to_scale(s: &Settings, x: &X) -> X {
    std::array::from_fn(|i| match s.scale[i] {
        Scale::Log => (x[i] / s.untuned[i]).ln(),
        Scale::Plain(step) => (x[i] - s.untuned[i]) / step,
        Scale::Both => (x[i] / 0.001).asinh() / 4.0,
    })
}
pub fn from_scale(s: &Settings, q: &X) -> X {
    std::array::from_fn(|i| {
        let x = match s.scale[i] {
            Scale::Log => s.untuned[i] * q[i].exp(),
            Scale::Plain(step) => s.untuned[i] + step * q[i],
            Scale::Both => 0.001 * (4.0 * q[i]).sinh(),
        };
        x.clamp(s.low[i], s.high[i])
    })
}

/// random settings around the untuned ones, for making up data
pub fn random_near(s: &Settings, width: f64, rng: &mut StdRng) -> X {
    let q: X = std::array::from_fn(|i| {
        let r = rng.gen_range(-width..width);
        if i >= s.names.len() { 0.0 } else if let Scale::Both = s.scale[i] { (5.0 * r / 0.001).asinh() / 4.0 } else { r }
    });
    from_scale(s, &q)
}

struct Search<'a> {
    m: &'a dyn Model,
    s: &'a Settings,
    y: &'a [f64],
    k: usize,
    low: X,
    high: X,
    out: Vec<V>,
    room: Vec<V>,
    calls: usize,
}

impl Search<'_> {
    /// sum of squared (or absolute) errors of eight groups of settings. The series stay in `out`
    fn eight(&mut self, q: &[X; L]) -> [f64; L] {
        let x = q.map(|q| from_scale(self.s, &q));
        let v: [V; K] = std::array::from_fn(|i| V::from(std::array::from_fn::<f64, L, _>(|l| x[l][i])));
        let mut sum = self.m.run(&v, &mut self.out, &mut self.room);
        add_up(self.m, &self.out, self.y, &mut sum);
        self.calls += 1;
        sum.to_array().map(|s| if s.is_finite() { s } else { NONE })
    }

    fn inside(&self, q: X) -> X {
        std::array::from_fn(|i| if i < self.k { q[i].clamp(self.low[i], self.high[i]) } else { 0.0 })
    }

    fn errors(&self, lane: usize, r: &mut Vec<f64>) {
        r.clear();
        r.extend(self.out.iter().zip(self.y).map(|(o, y)| o.as_array()[lane] - y));
    }

    /// Slopes at q by small steps to both sides, or to one side with five settings. Fills J'J and -J'r.
    fn slopes(&mut self, q: &X, r: &[f64]) -> ([X; K], X) {
        let k = self.k;
        let both = 2 * k <= L;
        let mut points = [*q; L];
        for a in 0..k {
            let mut z = *q;
            z[a] += H;
            points[a] = self.inside(z);
            z[a] = q[a] - H;
            let down = self.inside(z);
            if both {
                points[k + a] = down;
            } else if points[a][a] == q[a] {
                points[a] = down;
            }
        }
        let worked = self.eight(&points);
        // which two runs give each slope: 8 stands for the point itself
        let pair: [(usize, usize, f64); K] = std::array::from_fn(|a| {
            if a >= k {
                return (0, 0, 0.0);
            }
            let from = if both && worked[k + a] < NONE { k + a } else { 8 };
            let to = if worked[a] < NONE { a } else { 8 };
            let at = |i: usize| if i == 8 { q[a] } else { points[i][a] };
            let width = at(to) - at(from);
            (to, from, if width == 0.0 { 0.0 } else { 1.0 / width })
        });
        // for absolute errors every point is divided by the size of its error, which makes the squares absolute values
        let least = if self.m.absolute() { 0.01 * r.iter().map(|r| r.abs()).sum::<f64>() / r.len() as f64 + 1e-300 } else { 0.0 };
        let (mut h, mut g) = ([[0.0; K]; K], [0.0; K]);
        for ((o, y), &r) in self.out.iter().zip(self.y).zip(r) {
            let o = o.as_array();
            let get = |i: usize| if i == 8 { r + y } else { o[i] };
            let j: X = std::array::from_fn(|a| if a < k && pair[a].2 != 0.0 { (get(pair[a].0) - get(pair[a].1)) * pair[a].2 } else { 0.0 });
            let weight = if least > 0.0 { 1.0 / r.abs().max(least) } else { 1.0 };
            for a in 0..k {
                g[a] -= j[a] * r * weight;
                for b in 0..=a {
                    h[a][b] += j[a] * j[b] * weight;
                }
            }
        }
        for a in 0..k {
            for b in 0..a {
                h[b][a] = h[a][b];
            }
        }
        (h, g)
    }

    /// least squares, trying eight step lengths at a time
    fn descend(&mut self, start: X, steps: usize) -> (f64, X, [X; K]) {
        let (mut q, mut r, mut damp) = (start, vec![], 1e-2f64);
        let mut best = self.eight(&[q; L])[0];
        self.errors(0, &mut r);
        let mut h = [[0.0; K]; K];
        for _ in 0..steps {
            if best == NONE || best == 0.0 {
                break;
            }
            let g;
            (h, g) = self.slopes(&q, &r);
            let damps: [f64; L] = std::array::from_fn(|l| (damp * 6f64.powi(l as i32 - 4)).clamp(1e-12, 1e8));
            let tries = damps.map(|d| {
                let step = solve(&h, &g, d, self.k);
                self.inside(std::array::from_fn(|i| q[i] + step[i].clamp(-1.0, 1.0)))
            });
            let sums = self.eight(&tries);
            let l = lowest(&sums);
            if !(sums[l] < best) {
                if damps[L - 1] >= 1e4 {
                    break;
                }
                damp *= 6f64.powi(6);
                continue;
            }
            let gain = (best - sums[l]) / best;
            (best, q, damp) = (sums[l], tries[l], damps[l]);
            self.errors(l, &mut r);
            if gain < 1e-5 {
                break;
            }
        }
        (best, q, h)
    }

    /// Direct search: rounds of eight random points whose spread learns the shape of the valley (CMA-ES, Hansen 2016).
    fn polish(&mut self, start: (f64, X), h: &[X; K], rounds: usize, rng: &mut StdRng) -> (f64, X) {
        let k = self.k;
        let n = k as f64;
        const W: [f64; 4] = [0.5285, 0.2821, 0.1358, 0.0536];
        let eff = 1.0 / W.iter().map(|w| w * w).sum::<f64>();
        let (cs, cc) = ((eff + 2.0) / (n + eff + 5.0), (4.0 + eff / n) / (n + 4.0 + 2.0 * eff / n));
        let c1 = 2.0 / ((n + 1.3).powi(2) + eff);
        let cm = (1.0 - c1).min(2.0 * (eff - 2.0 + 1.0 / eff) / ((n + 2.0).powi(2) + eff));
        let ds = 1.0 + cs;
        let expected = n.sqrt() * (1.0 - 1.0 / (4.0 * n) + 1.0 / (21.0 * n * n));
        // first spread: as far as the least-squares slopes say the sum of squares rises by one percent
        let mut c = spread(h, start.0 * 0.01, k);
        let (mut best, mut mean, mut size) = (start, start.1, 1.0f64);
        let (mut ps, mut pc) = ([0.0; K], [0.0; K]);
        let mut mark = best.0;
        for round in 1..=rounds {
            let a = lower(&c, k);
            let mut steps = [[0.0; K]; L];
            let points: [X; L] = std::array::from_fn(|l| {
                let z: X = std::array::from_fn(|i| if i < k { rng.sample(StandardNormal) } else { 0.0 });
                let q = self.inside(std::array::from_fn(|i| mean[i] + size * (0..=i).map(|j| a[i][j] * z[j]).sum::<f64>()));
                steps[l] = std::array::from_fn(|i| (q[i] - mean[i]) / size);
                q
            });
            let sums = self.eight(&points);
            let mut order: [usize; L] = std::array::from_fn(|l| l);
            order.sort_by(|&a, &b| sums[a].total_cmp(&sums[b]));
            if sums[order[0]] < best.0 {
                best = (sums[order[0]], points[order[0]]);
            }
            let step: X = std::array::from_fn(|i| (0..4).map(|w| W[w] * steps[order[w]][i]).sum());
            (0..k).for_each(|i| mean[i] += size * step[i]);
            // step length
            let mut u = [0.0; K];
            for i in 0..k {
                u[i] = (step[i] - (0..i).map(|j| a[i][j] * u[j]).sum::<f64>()) / a[i][i];
            }
            (0..k).for_each(|i| ps[i] = (1.0 - cs) * ps[i] + (cs * (2.0 - cs) * eff).sqrt() * u[i]);
            let long = ps.iter().map(|p| p * p).sum::<f64>().sqrt();
            let go = long / (1.0 - (1.0 - cs).powi(2 * round as i32)).sqrt() < (1.4 + 2.0 / (n + 1.0)) * expected;
            size *= ((cs / ds) * (long / expected - 1.0)).clamp(-1.0, 1.0).exp();
            // shape
            (0..k).for_each(|i| pc[i] = (1.0 - cc) * pc[i] + if go { (cc * (2.0 - cc) * eff).sqrt() * step[i] } else { 0.0 });
            for i in 0..k {
                for j in 0..k {
                    let four: f64 = (0..4).map(|w| W[w] * steps[order[w]][i] * steps[order[w]][j]).sum();
                    c[i][j] = (1.0 - c1 - cm) * c[i][j] + c1 * pc[i] * pc[j] + cm * four;
                }
            }
            if round % 12 == 0 {
                if best.0 > mark * (1.0 - 1e-5) {
                    break;
                }
                mark = best.0;
            }
        }
        best
    }
}

fn add_up(m: &dyn Model, out: &[V], y: &[f64], sum: &mut V) {
    if m.absolute() {
        out.iter().zip(y).for_each(|(o, &y)| *sum += (*o - y).abs());
    } else {
        for (o, &y) in out.iter().zip(y) {
            let d = *o - y;
            *sum += d * d;
        }
    }
}
/// the error of one point, from the sum over all of them
fn typical(m: &dyn Model, sum: f64) -> f64 {
    let mean = sum / m.len() as f64;
    if m.absolute() { mean } else { mean.sqrt() }
}

fn lowest(v: &[f64; L]) -> usize {
    (0..L).min_by(|&a, &b| v[a].total_cmp(&v[b])).unwrap()
}

/// directions of the settings, flattest first (Jacobi's method)
fn flattest(h: &[X; K], k: usize) -> Vec<X> {
    let mut a = *h;
    let mut v: [X; K] = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 }));
    for _ in 0..30 {
        for p in 0..k {
            for q in p + 1..k {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let t = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
                let (s, c) = t.sin_cos();
                for i in 0..k {
                    (a[i][p], a[i][q]) = (c * a[i][p] - s * a[i][q], s * a[i][p] + c * a[i][q]);
                }
                for i in 0..k {
                    (a[p][i], a[q][i]) = (c * a[p][i] - s * a[q][i], s * a[p][i] + c * a[q][i]);
                }
                for i in 0..k {
                    (v[i][p], v[i][q]) = (c * v[i][p] - s * v[i][q], s * v[i][p] + c * v[i][q]);
                }
            }
        }
    }
    let mut order: Vec<usize> = (0..k).collect();
    order.sort_by(|&p, &q| a[p][p].total_cmp(&a[q][q]));
    order.into_iter().map(|p| std::array::from_fn(|i| v[i][p])).collect()
}

/// (H + damp * diag(H)) x = g
fn solve(h: &[X; K], g: &X, damp: f64, k: usize) -> X {
    let mut a = *h;
    let top = (0..k).map(|i| h[i][i]).fold(0.0, f64::max);
    (0..k).for_each(|i| a[i][i] += damp * h[i][i] + 1e-12 * top + 1e-300);
    let l = lower(&a, k);
    let mut x = [0.0; K];
    for i in 0..k {
        x[i] = (g[i] - (0..i).map(|j| l[i][j] * x[j]).sum::<f64>()) / l[i][i];
    }
    for i in (0..k).rev() {
        x[i] = (x[i] - (i + 1..k).map(|j| l[j][i] * x[j]).sum::<f64>()) / l[i][i];
    }
    x.map(|v| if v.is_finite() { v } else { 0.0 })
}

/// Cholesky factor, with a small floor so that it always exists
fn lower(c: &[X; K], k: usize) -> [X; K] {
    let mut l = [[0.0; K]; K];
    for i in 0..k {
        for j in 0..=i {
            let s = c[i][j] - (0..j).map(|m| l[i][m] * l[j][m]).sum::<f64>();
            l[i][j] = if i == j { s.max(1e-14 * c[i][i]).max(1e-30).sqrt() } else { s / l[j][j] };
        }
    }
    l
}

/// covariance inverse(H) * rise, with no direction wider than about 0.3 or narrower than 0.0001
fn spread(h: &[X; K], rise: f64, k: usize) -> [X; K] {
    let mut a = [[0.0; K]; K];
    let rise = rise.max(1e-300);
    for i in 0..k {
        for j in 0..k {
            a[i][j] = h[i][j] / rise + if i == j { 1.0 / 0.09 } else { 0.0 };
        }
    }
    let mut c = [[0.0; K]; K];
    for e in 0..k {
        let unit = std::array::from_fn(|i| if i == e { 1.0 } else { 0.0 });
        let x = solve(&a, &unit, 0.0, k);
        (0..k).for_each(|i| c[i][e] = x[i]);
    }
    for i in 0..k {
        for j in 0..i {
            (c[i][j], c[j][i]) = (0.5 * (c[i][j] + c[j][i]), 0.5 * (c[i][j] + c[j][i]));
        }
        c[i][i] = c[i][i].max(1e-8);
    }
    c
}

/// Which of these settings fits `y` best, its error and the calls it took. None if all of them fail.
pub fn best_of(m: &dyn Model, y: &[f64], x: &[X]) -> Option<(usize, f64, usize)> {
    let (mut out, mut room, mut best) = (vec![], vec![], None);
    for (part, eight) in x.chunks(L).enumerate() {
        let v: [V; K] = std::array::from_fn(|i| V::from(std::array::from_fn::<f64, L, _>(|l| eight[l.min(eight.len() - 1)][i])));
        let mut sum = m.run(&v, &mut out, &mut room);
        add_up(m, &out, y, &mut sum);
        for (l, e) in sum.to_array()[..eight.len()].iter().enumerate() {
            if e.is_finite() && best.map_or(true, |(_, b)| *e < b) {
                best = Some((part * L + l, *e));
            }
        }
    }
    best.map(|(i, e)| (i, typical(m, e), x.len().div_ceil(L)))
}

/// Best settings for the series `y`. `starts` are tried first, next to the untuned settings.
pub fn tune(m: &dyn Model, s: &Settings, y: &[f64], starts: &[X], e: &Effort, seed: u64) -> Fit {
    assert_eq!(m.len(), y.len());
    let k = s.names.len();
    let mut f = Search { m, s, y, k, low: to_scale(s, &s.low), high: to_scale(s, &s.high), out: vec![], room: vec![], calls: 0 };
    let mut rng = StdRng::seed_from_u64(seed);

    // given and random points. Half of the random ones are near the untuned settings, half anywhere within the limits
    let mut points: Vec<X> = vec![[0.0; K]];
    points.extend(starts.iter().map(|x| to_scale(s, x)));
    let given = points.len();
    while points.len() < given + e.random * L || points.len() % L != 0 {
        let near = points.len() % 2 == 0;
        points.push(std::array::from_fn(|i| {
            let (a, b) = if near { (f.low[i].max(-1.5), f.high[i].min(1.5)) } else { (f.low[i], f.high[i]) };
            if i < k && b > a { rng.gen_range(a..b) } else { 0.0 }
        }));
    }
    let mut tried: Vec<(f64, X)> = vec![];
    for eight in points.chunks(L) {
        let q: [X; L] = std::array::from_fn(|l| f.inside(eight[l]));
        tried.extend(f.eight(&q).into_iter().zip(q));
    }

    // breeding (differential evolution, current to one of the best)
    tried.sort_by(|a, b| a.0.total_cmp(&b.0));
    if e.breed > 0 {
        tried.truncate(e.herd * L);
        let n = tried.len();
        for _ in 0..e.breed {
            let mut rank: Vec<usize> = (0..n).collect();
            rank.sort_by(|&a, &b| tried[a].0.total_cmp(&tried[b].0));
            for g in 0..n / L {
                let new: [X; L] = std::array::from_fn(|l| {
                    let i = g * L + l;
                    let (top, a, b) = (rank[rng.gen_range(0..(n / 6).max(2))], rng.gen_range(0..n), rng.gen_range(0..n));
                    let (f1, always) = (rng.gen_range(0.3..1.0), rng.gen_range(0..k));
                    let x = tried[i].1;
                    f.inside(std::array::from_fn(|d| if d == always || rng.gen_bool(0.9) { x[d] + f1 * (tried[top].1[d] - x[d]) + f1 * (tried[a].1[d] - tried[b].1[d]) } else { x[d] }))
                });
                for (l, sum) in f.eight(&new).into_iter().enumerate() {
                    if sum <= tried[g * L + l].0 {
                        tried[g * L + l] = (sum, new[l]);
                    }
                }
            }
        }
    }

    // follow the best ones, but not two from the same spot
    tried.sort_by(|a, b| a.0.total_cmp(&b.0));
    let apart = |a: &X, b: &X| a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
    let mut chosen: Vec<X> = vec![];
    for (sum, q) in &tried {
        if chosen.len() < e.follow && *sum < NONE && chosen.iter().all(|c| apart(c, q) > 0.2) {
            chosen.push(*q);
        }
    }
    let mut ends: Vec<(f64, X, [X; K])> = chosen.into_iter().map(|q| f.descend(q, e.few)).collect();
    ends.sort_by(|a, b| a.0.total_cmp(&b.0));
    let Some(first) = ends.first() else {
        return Fit { x: s.untuned, error: NONE, calls: f.calls };
    };
    // walk along the valley: settings far away can fit just as well if they change together
    if e.walk > 0 && first.0 > 0.0 {
        let (home, h) = (first.1, first.2);
        let mut far = vec![];
        for d in flattest(&h, k).into_iter().take(e.walk) {
            for side in [1.0, -1.0] {
                let room = (0..k)
                    .map(|i| {
                        let v = side * d[i];
                        if v.abs() < 1e-3 { 1e9 } else if v > 0.0 { (f.high[i] - home[i]) / v } else { (f.low[i] - home[i]) / v }
                    })
                    .fold(1e9, f64::min);
                // with too little room, slide along the limit
                let room = if room < 0.3 { 3.0 } else { room.min(6.0) };
                far.extend([0.5, 1.0].map(|t| f.inside(std::array::from_fn(|i| home[i] + side * room * t * d[i]))));
            }
        }
        let mut more: Vec<(f64, X, [X; K])> = far.into_iter().map(|q| f.descend(q, e.few_far)).collect();
        more.sort_by(|a, b| a.0.total_cmp(&b.0));
        let go: Vec<X> = more.iter().filter(|m| m.0 < NONE && apart(&m.1, &home) > 0.05).take(2).map(|m| m.1).collect();
        ends.extend(go.into_iter().map(|q| f.descend(q, 25)));
        ends.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    let mut best = (ends[0].0, ends[0].1);
    let mut done: Vec<X> = vec![];
    for (sum, q, h) in &ends {
        if done.len() < e.polish && done.iter().all(|c| apart(c, q) > 0.05) {
            done.push(*q);
            let b = f.polish((*sum, *q), h, e.rounds, &mut rng);
            if b.0 < best.0 {
                best = b;
            }
        }
    }
    Fit { x: from_scale(s, &best.1), error: typical(m, best.0), calls: f.calls }
}
