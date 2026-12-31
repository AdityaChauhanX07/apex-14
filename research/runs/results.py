"""Turn the raw tables of the program `experiment` into the numbers of the paper: python results.py trial|main

Reads raw/<run>_<simulator>.jsonl.xz or the parts in raw/parts/, and stops if a simulator does not have all its sets yet.
Writes <run>_numbers.csv (every number with its range) and <run>_results.txt.
The rules are those of section 7 of ../03-design.md. Needs numpy.

How a range is made. Each of 10 000 resamples draws the bug sets again. In racing, and in solar for one place, it draws the
places again too, and a unit counts as often as its place came up: it gets that weight in the error of its data set, and
the bug set gets the summed weight of its units.

If no bug set shows an effect, that gives a range of 0 to 0, which looks too certain. The upper limit is then the exact 95%
limit for the number of sets, 1.8% for 200, and the other way round for a share of 100%.
"""
import csv, json, lzma, sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RUN = sys.argv[1]
SETS, DRAWN = (12, 12) if RUN == "trial" else (200, 100)
RESAMPLES = 10_000
SIMS, KINDS = ("racing", "rivers", "solar"), ("one", "varied")
FAILED = 1e200  # stands for the error of a failed run while averaging
CERTAIN = "clean: looks worse, re-tuned, 1 left"  # 0 by construction: with the last bug out the simulator is the one that made the data

FIX = [(v, i) for v in range(1, 32) for i in range(5) if v >> i & 1]
ANY = [(v, w) for v in range(1, 32) for w in range(v) if w & v == w]
FROM, TO = np.array([v for v, _ in FIX]), np.array([v ^ 1 << i for v, i in FIX])
WHICH, LEFT = np.array([i for _, i in FIX]), np.array([v.bit_count() for v, _ in FIX])
FROM_ANY, TO_ANY = np.array(ANY).T
GONE = np.array([(v ^ w).bit_count() for v, w in ANY])
# where the 80 single fixes are in ANY
ONE_AT_A_TIME = np.array([ANY.index((v, w)) for v, w in zip(FROM, TO)])

marks = {r["bug"]: r for r in csv.DictReader(open(HERE.parent / "bugs/one_bug.csv"))}


class Table:
    """all bug sets of one simulator on one kind of data"""

    def __init__(self, lines):
        self.lines = lines
        self.units = [l["units"].split() for l in lines]
        self.places = sorted({u.split("_")[0] for l in self.units for u in l})
        self.place = np.array([[self.places.index(u.split("_")[0]) for u in l] for l in self.units])
        self.bugs = [l["bugs"].split() for l in lines]

    def __getattr__(self, name):
        rows = [l[name] for l in self.lines]
        if name == "tuned" and not all(l["counts"] for l in self.lines):
            rows = [[u[:32] for u in r] for r in rows]  # sets that do not count have no wrong changes
        a = np.array(rows, dtype=float)
        a[~np.isfinite(a)] = FAILED
        setattr(self, name, a)
        return a


def average(a, weight):
    """over the 8 units: a[set, unit, ...] with weight[resample, set, unit] or none"""
    if weight is None:
        m = a.mean(1)
    else:
        total = weight.sum(-1)
        m = np.einsum("rsu,su...->rs...", weight, a) / np.maximum(total, 1e-9).reshape(total.shape + (1,) * (a.ndim - 2))
    return np.where(m > FAILED / 1e6, np.inf, m)


def rises(a, b, floor, cut=0.01):
    with np.errstate(invalid="ignore"):
        return (b > a * (1 + cut)) & (b - a > floor)


def falls(a, b, floor, cut=0.01):
    with np.errstate(invalid="ignore"):
        return (b < a * (1 - cut)) & (a - b > floor)


def loop(e, floor, block=0.001):
    """The keep-if-better loop, worked out over all orders: the next fix kept is any of those that help, with equal chances.
    Returns the chance to end in each of the 32 versions and whether a blocked fix is left there, one that raises the error by more than block."""
    here, end, blocked = np.zeros(e.shape), np.zeros(e.shape), np.zeros(e.shape, bool)
    here[..., 31] = 1
    for v in sorted(range(32), key=lambda v: -v.bit_count()):
        to = [v ^ 1 << i for i in range(5) if v >> i & 1]
        if not to:
            end[..., v] = here[..., v]
            continue
        now, then = e[..., [v]], e[..., to]
        good = falls(now, then, floor, 0.001)
        n = good.sum(-1)
        end[..., v] = np.where(n == 0, here[..., v], 0)
        blocked[..., v] = rises(now, then, floor, block).any(-1)
        for j, w in enumerate(to):
            here[..., w] += np.where(good[..., j], here[..., v] / np.maximum(n, 1), 0)
    return end, blocked


def numbers(t, sim, weight=None, full=True):
    """For each number a pair (top, bottom) with one value for each bug set. The number is the sum of the tops over the sum
    of the bottoms. A plain mean over bug sets has 1 at the bottom."""
    out = {}
    floor = 1e-4 * average(t.mean, weight)[..., None]
    tuned = average(t.tuned, weight)
    e = tuned[..., :32]
    straight = average(t.straight, weight)
    ones = np.ones(e.shape[:-1])
    put = lambda name, hits, of=None: out.__setitem__(name, (hits.mean(-1), ones) if of is None else (hits.sum(-1), of.sum(-1)))

    def share(name, hits, keep):
        """each bug set's share among some of its fixes, sets without any are left out"""
        n = (hits | True) & keep
        out[name] = ((hits & keep).sum(-1) / np.maximum(n.sum(-1), 1), (n.sum(-1) > 0) * 1.0)

    before, first, after = e[..., FROM], straight[..., ONE_AT_A_TIME], e[..., TO]
    ways = {"straight away": (before, first), "re-tuned": (before, after)}
    for way, (a, b) in ways.items():
        worse, better = rises(a, b, floor), falls(a, b, floor)
        put(f"looks worse, {way}", worse)
        if not full:
            continue
        put(f"looks better, {way}", better)
        put(f"looks worse among visible fixes, {way}", worse, worse | better)
        for n in range(1, 6):
            put(f"looks worse, {way}, {n} left", worse[..., LEFT == n])
        kind = np.array([[b[i].split("-")[1][0] for i in WHICH] for b in t.bugs])
        for k, name in zip("SMNU", ("wrong sign", "missing term", "wrong number", "unit mix-up")):
            put(f"looks worse, {way}, {name}", worse & (kind == k), np.broadcast_to(kind == k, worse.shape))
        flag = lambda column: np.array([[marks[b[i]][column] == "yes" for i in WHICH] for b in t.bugs])
        cancelled, never = flag("cancelled"), flag("never_worse")
        share(f"looks worse, {way}, without cancelled bugs", worse, ~cancelled)
        share(f"looks worse, {way}, without never-worse fixes", worse, ~never)
        share(f"looks worse, {way}, without both", worse, ~cancelled & ~never)
        alone = np.median(t.tuned[:, :, [1 << i for i in range(5)]] / t.tuned[:, :, [0]], axis=1)
        share(f"looks worse, {way}, without obvious bugs", worse, ~(alone > 2)[:, WHICH])
    if not full:
        return out

    for n in range(1, 6):
        some = GONE == n
        put(f"looks worse, {n} fixed at once, straight away", rises(e[..., FROM_ANY[some]], straight[..., some], floor))
        put(f"looks worse, {n} fixed at once, re-tuned", rises(e[..., FROM_ANY[some]], e[..., TO_ANY[some]], floor))
    put("looks worse, re-tuned, 2 or more left", rises(before, after, floor)[..., LEFT > 1])

    # why a fix looks worse: does it also do so on the clean control, and does it with no other bug in?
    clean = average(t.clean, weight)
    worse, others = rises(before, after, floor), rises(clean[..., FROM], clean[..., TO], floor)
    own = rises(e[..., [1 << i for i in range(5)]], e[..., [0]], floor)[..., WHICH]
    for reason, hits in (("the other bugs are enough", others), ("own flaws are enough", own), ("both reasons", others & own), ("neither reason", ~others & ~own)):
        put(f"of those that look worse, re-tuned, {reason}", worse & hits, worse)

    # every unit's error as a multiple of its own bug-free tuned error, so that all 8 count the same
    own = t.tuned[:, :, [0]]
    level, same = 1e-4 * average(t.mean / own[..., 0], weight)[..., None], average(t.tuned[..., :32] / own, weight)
    put("looks worse, straight away, all units count the same", rises(same[..., FROM], average(t.straight / own, weight)[..., ONE_AT_A_TIME], level))
    put("looks worse, re-tuned, all units count the same", rises(same[..., FROM], same[..., TO], level))

    rough = average(t.untuned, weight)
    put("looks worse, never tuned", rises(rough[..., FROM], rough[..., TO], floor))

    end, blocked = loop(e, floor)
    size = np.array([v.bit_count() for v in range(32)])
    out["loop ends with a blocked fix"] = ((end * blocked).sum(-1), ones)
    out["loop ends with a fix that looks worse"] = ((end * loop(e, floor, 0.01)[1]).sum(-1), ones)
    out["loop, bugs left"] = ((end * size).sum(-1), ones)
    aside = {"unseen data": slice(None)} if sim != "racing" else {"unseen data": slice(2, 4), "other laps": slice(0, 2)}
    for name, which in aside.items():
        u = average(t.unseen[:, :, which].mean(2), weight)
        put(f"looks worse, re-tuned, {name}", rises(u[..., FROM], u[..., TO], floor))
        with np.errstate(invalid="ignore"):
            out[f"loop ends over 5% worse, {name}"] = ((end * (u > u[..., [0]] * 1.05)).sum(-1), ones)

    wrong = average(t.wrong, weight)
    was = np.tile(np.arange(32), 2)
    put("wrong change looks better, straight away", falls(e[..., was], wrong, floor))
    put("wrong change looks better, re-tuned", falls(e[..., was], tuned[..., 32:], floor))
    # added after the main results were opened, see the log in ../03-design.md
    put("wrong change looks worse, straight away", rises(e[..., was], wrong, floor))
    put("wrong change looks worse, re-tuned", rises(e[..., was], tuned[..., 32:], floor))

    for control in ("clean", "noisy") + (("shared",) if "shared" in t.lines[0] else ()):
        c = average(getattr(t, control), weight) if control != "shared" else np.sqrt(average(t.shared**2, weight))
        s = getattr(t, control + "_straight")
        s = average(s, weight) if control != "shared" else np.sqrt(average(np.minimum(s, 1e100) ** 2, weight))
        for way, b in (("straight away", s), ("re-tuned", c[..., TO])):
            worse = rises(c[..., FROM], b, floor)
            put(f"{control}: looks worse, {way}", worse)
            if control != "shared":
                put(f"{control}: looks worse, {way}, 2 or more left", worse[..., LEFT > 1])
                for n in range(1, 6):
                    put(f"{control}: looks worse, {way}, {n} left", worse[..., LEFT == n])
    return out


def resampled(t, sim, kind, draws, pool, places, full=True):
    """The number itself and its value in every resample. `pool` names the places and `places` says how often each came up."""
    plain = numbers(t, sim, None, full)
    point = {k: a.sum() / max(b.sum(), 1e-300) for k, (a, b) in plain.items()}
    for k, (a, b) in plain.items():
        if k not in ("loop, bugs left", CERTAIN) and b.any() and point[k] in (0, 1):
            exact = 0.025 ** (1 / (b > 0).sum())
            limits[sim, kind, k, len(b)] = (0, 1 - exact) if point[k] == 0 else (exact, 1)
    boot = {k: np.empty(RESAMPLES) for k in point}
    ratio = lambda top, bottom: top / np.where(bottom > 0, bottom, np.nan)
    if places is None or kind == "one":
        w = draws.astype(float)
        if places is not None:
            w = w * places[:, [pool.index(t.places[p]) for p in t.place[:, 0]]]
        for k, (a, b) in plain.items():
            boot[k] = ratio(w @ a, w @ b)
        return point, boot
    column = np.array([pool.index(p) for p in t.places])
    for start in range(0, RESAMPLES, 50):
        r = slice(start, start + 50)
        weight = places[r][:, column[t.place]].astype(float)
        w = draws[r] * weight.sum(-1) / 8
        for k, (a, b) in numbers(t, sim, weight, full).items():
            boot[k][r] = ratio((w * a).sum(-1), (w * b).sum(-1))
    return point, boot


def read(sim):
    lines = {}
    whole = HERE / f"raw/{RUN}_{sim}.jsonl.xz"
    for p in [whole] if whole.exists() else sorted((HERE / "raw/parts").glob(f"{RUN}_{sim}.*.jsonl.xz")):
        for l in lzma.open(p, "rt"):
            d = json.loads(l)
            if "set" in d:
                lines[d["set"], d.get("kind", "one")] = d
    done = sum(d["counts"] for (_, kind), d in lines.items() if kind == "one")
    if done < SETS:
        sys.exit(f"{sim} has {done} of {SETS} sets, the results stay closed until all three simulators are done")
    return lines


points, boots, limits, text, rows = {}, {}, {}, [], []
say = lambda s="": (text.append(s), print(s))
pct = lambda v: f"{100 * v:.1f}"


def span(sim, kind, name, boot, sets):
    """the 95% range, never narrower than the exact limits of a share of 0 or 100%"""
    low, high = np.nanpercentile(boot, [2.5, 97.5])
    least, most = limits.get((sim, kind, name.split(", first ")[0], sets), (low, high))
    return min(low, least), max(high, most)


def note(sim, kind, name, value, boot, sets):
    low, high = span(sim, kind, name, boot, sets)
    rows.append([sim, kind, name, f"{value:.6g}", f"{low:.6g}", f"{high:.6g}", sets])
    return low, high


tables = {sim: read(sim) for sim in SIMS}
for sim in SIMS:
    lines = tables[sim]
    order = sorted({s for s, _ in lines})
    counting = [s for s in order if lines[s, "one"]["counts"]][:SETS]
    tried = order.index(counting[-1]) + 1
    say(f"== {sim}: {len(counting)} bug sets that count, from {tried} drawn")
    rng = np.random.default_rng(20261230)
    draws = rng.multinomial(len(counting), np.ones(len(counting)) / len(counting), RESAMPLES)
    early = [s for s in order if s < DRAWN]
    some = rng.multinomial(len(early), np.ones(len(early)) / len(early), RESAMPLES)
    places = None
    for kind in KINDS:
        if kind == "one" and sim != "rivers":
            pool = sorted({u.split("_")[0] for s in {*counting, *early} for k in (KINDS if sim == "racing" else ["one"]) for u in lines[s, k]["units"].split()})
            places = rng.multinomial(len(pool), np.ones(len(pool)) / len(pool), RESAMPLES)
        elif sim != "racing":
            pool = places = None
        t, n = Table([lines[s, kind] for s in counting]), len(early)
        points[sim, kind], boots[sim, kind] = resampled(t, sim, kind, draws, pool, places)
        p, b = resampled(Table([lines[s, kind] for s in early]), sim, kind, some, pool, places, False)
        for k in p:
            points[sim, kind][f"{k}, first {n} as drawn"], boots[sim, kind][f"{k}, first {n} as drawn"] = p[k], b[k]

        P, B = points[sim, kind], boots[sim, kind]
        straight, re = "looks worse, straight away", "looks worse, re-tuned"
        for d in (P, B):
            d["re-tuned over straight away"] = d[re] / d[straight]
            d["one bug left, real minus noisy"] = d[f"{re}, 1 left"] - d[f"noisy: {re}, 1 left"]
            for part, words in (("", "all fixes"), (", 1 left", "one bug left"), (", 2 or more left", "2 or more bugs left")):
                d[f"{words}, real minus clean"] = d[re + part] - d[f"clean: {re}{part}"]
            wrong = d["wrong change looks better, re-tuned"] - d["wrong change looks better, straight away"]
            right = d["looks better, re-tuned"] - d["looks better, straight away"]
            d["rise in wrong changes minus rise in fixes"] = wrong - right
            # added after the opening as well
            of = "of those that look worse, re-tuned, "
            d[of + "the other bugs minus own flaws"] = d[of + "the other bugs are enough"] - d[of + "own flaws are enough"]
        ranges = {k: note(sim, kind, k, P[k], B[k], n if "as drawn" in k else len(counting)) for k in P}
        say(f"\n-- {sim}, {'one place' if kind == 'one' else 'varied data'}")
        for k in P:
            low, high = ranges[k]
            plain = k in ("loop, bugs left", "re-tuned over straight away")
            show = (lambda v: f"{v:.2f}") if plain else pct
            say(f"  {k:62s} {show(P[k]):>6s}  [{show(low)}, {show(high)}]")

        # which pairs of places hide each other: two bugs in, fixing one of them looks worse after re-tuning. On the clean
        # control the second bug is the only possible reason
        e, clean, floor = average(t.tuned, None), average(t.clean, None), 1e-4 * average(t.mean, None)
        pairs = {}
        for s, bugs in enumerate(t.bugs):
            for i in range(5):
                for j in range(5):
                    if i != j:
                        key = " ".join(sorted((bugs[i][:3], bugs[j][:3])))
                        pairs.setdefault(key, []).append([bool(rises(x[s, 1 << i | 1 << j], x[s, 1 << i], floor[s])) for x in (clean, e)])
        pairs = {k: (*np.sum(v, 0), len(v)) for k, v in pairs.items()}
        top = sorted(pairs.items(), key=lambda x: (-x[1][0], x[0]))[:8]
        say("  pairs of places, how often fixing one of two bugs looks worse on the clean control (on real data): "
            + ", ".join(f"{k} {c} ({r}) of {n}" for k, (c, r, n) in top))
    for k in ("looks worse, straight away", "looks worse, re-tuned"):
        d, b = points[sim, "one"][k] - points[sim, "varied"][k], boots[sim, "one"][k] - boots[sim, "varied"][k]
        points[sim, "one"][f"one minus varied, {k}"], boots[sim, "one"][f"one minus varied, {k}"] = d, b
        low, high = note(sim, "both", f"one minus varied, {k}", d, b, len(counting))
        say(f"  one place minus varied, {k:40s} {pct(d):>6s}  [{pct(low)}, {pct(high)}]")
    say()

say("== Predictions")
UP = lambda line: lambda low, high: (low > line, high < line)
DOWN = lambda line: lambda low, high: (high < line, low > line)
for name, number, kinds, test in (
    ("P1 re-tuned share above 5%", "looks worse, re-tuned", KINDS, UP(0.05)),
    ("P2 re-tuned over straight away below one half", "re-tuned over straight away", KINDS, DOWN(0.5)),
    ("P3 one place minus varied between -5 and 5 points", "one minus varied, looks worse, re-tuned", ("one",), lambda lo, hi: (lo > -0.05 and hi < 0.05, lo > 0.05 or hi < -0.05)),
    ("P4 one place: loops that end with a blocked fix above 25%", "loop ends with a blocked fix", ("one",), UP(0.25)),
    ("P5 one bug left: real minus noisy control above zero", "one bug left, real minus noisy", KINDS, UP(0)),
    ("P6 loops over 5% worse on unseen data below one third", "loop ends over 5% worse, unseen data", KINDS, DOWN(1 / 3)),
    ("P7 rise in wrong changes minus rise in fixes below zero", "rise in wrong changes minus rise in fixes", KINDS, DOWN(0)),
):
    result, parts = [], []
    for sim in SIMS:
        for kind in kinds:
            low, high = span(sim, kind, number, boots[sim, kind][number], SETS)
            holds, fails = test(low, high)
            result.append("holds" if holds else "fails" if fails else "unsettled")
            parts.append(f"{sim}{' ' + kind if len(kinds) > 1 else ''} {result[-1]}")
    whole = "holds" if set(result) == {"holds"} else "fails" if "fails" in result else "unsettled"
    say(f"{name}: {whole} ({', '.join(parts)})")

(HERE / f"{RUN}_results.txt").write_text("\n".join(text) + "\n")
with open(HERE / f"{RUN}_numbers.csv", "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["simulator", "data", "number", "value", "low", "high", "sets"])
    w.writerows(rows)
