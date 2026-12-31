"""Try to break the main numbers (section 9 of ../03-design.md): python robust.py trial|main

Other cutoffs, one bug, mistake type, circuit or region left out at a time, and the reruns with another score, plain flow,
three settings or a longer search. Reads the tables like results.py and writes <run>_robust.csv and <run>_robust.txt.
Ranges are made the same way, with the same draws, so the line "as in the main results" has to repeat results.py. Needs
numpy.
"""
import csv, json, lzma, sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RUN = sys.argv[1]
SETS, DRAWN, LONG = (12, 12, 3) if RUN == "trial" else (200, 100, 20)
RESAMPLES, FAILED = 10_000, 1e200
FIX = [(v, i) for v in range(1, 32) for i in range(5) if v >> i & 1]
FROM, TO, WHICH = np.array([v for v, _ in FIX]), np.array([v ^ 1 << i for v, i in FIX]), np.array([i for _, i in FIX])
ANY = [(v, w) for v in range(1, 32) for w in range(v) if w & v == w]
SINGLE = [ANY.index((v, w)) for v, w in zip(FROM, TO)]
TYPES = {"S": "wrong sign", "M": "missing term", "N": "wrong number", "U": "unit mix-up"}
WAYS = ("straight away", "re-tuned")
region = {r["system"]: r["region"] for r in csv.DictReader(open(HERE.parent / "get_data/lists/solar_regions.csv"))}


def read(name):
    lines = {}
    whole = HERE / f"raw/{RUN}_{name}.jsonl.xz"
    for p in [whole] if whole.exists() else sorted((HERE / "raw/parts").glob(f"{RUN}_{name}.*.jsonl.xz")):
        for l in lzma.open(p, "rt"):
            d = json.loads(l)
            if "set" in d:
                lines[d["set"], d.get("kind", "one")] = d
    return lines


class Table:
    def __init__(self, lines, sim):
        def grid(rows):
            a = np.array(rows, dtype=float)
            a[~np.isfinite(a)] = FAILED
            return a

        self.tuned, self.mean = grid([[u[:32] for u in l["tuned"]] for l in lines]), grid([l["mean"] for l in lines])
        # the main tables hold all fixes of one or more bugs, the reruns only the 80 single ones
        single = lambda u: [u[p] for p in SINGLE] if len(u) == len(ANY) else u
        self.straight = grid([[single(u) for u in l["straight"]] for l in lines])
        self.bugs = [l["bugs"].split() for l in lines]
        self.place = np.array([[u.split("_")[0] for u in l["units"].split()] for l in lines])
        self.region = self.place if sim == "racing" else np.array([[p[:2] if sim == "rivers" else region[p] for p in l] for l in self.place])


def shares(t, weight, units, views):
    """share of fixes that look worse in each set, for each view (cutoff, which fixes) and both ways of judging"""
    w = units * 1.0 if weight is None else weight * units
    total = np.maximum(w.sum(-1), 1e-9)[..., None]

    def average(a):
        m = np.einsum("su,su...->s..." if weight is None else "rsu,su...->rs...", w, a) / total
        return np.where(m > FAILED / 1e6, np.inf, m)

    e, floor = average(t.tuned), 1e-4 * average(t.mean[..., None])
    before = e[..., FROM]
    out = {}
    with np.errstate(invalid="ignore"):
        for way, after in zip(WAYS, (average(t.straight), e[..., TO])):
            enough = after - before > floor
            for name, (cut, fixes) in views.items():
                hits = (after > before * (1 + cut)) & enough
                out[way, name] = (hits & fixes).sum(-1) / np.maximum(fixes.sum(-1), 1)
    return out


class Numbers:
    """per-set shares of one table, with a value for every resample where places are drawn again too"""

    def __init__(self, t, kind, draws, pool, places, units=None, views=None):
        units = np.ones(t.place.shape, bool) if units is None else units
        views = views or {"": (0.01, np.ones((len(t.bugs), 80), bool))}
        self.point = shares(t, None, units, views)
        self.some = units.any(-1)
        left = np.maximum(units.sum(-1), 1)
        self.weight = draws.astype(float)
        self.boot = {k: p[None] for k, p in self.point.items()}
        if places is None:
            return
        column = np.array([[pool.index(p) for p in l] for l in t.place])
        if kind == "one":
            self.weight = self.weight * places[:, column[:, 0]]
            return
        self.boot = {k: np.empty(draws.shape, np.float32) for k in self.point}
        for start in range(0, RESAMPLES, 50):
            r = slice(start, start + 50)
            weight = places[r][:, column]
            self.weight[r] *= (weight * units).sum(-1) / left
            for k, v in shares(t, weight, units, views).items():
                self.boot[k][r] = v

    def number(self, key, sets=None, minus=None):
        """mean over the sets with its range. `minus` is taken off set by set"""
        keep = self.some & (True if sets is None else sets)
        if not keep.any():
            return None
        p, b, w = self.point[key], self.boot[key], self.weight * keep
        if minus is not None:
            p, b = p - minus.point[key], b - minus.boot[key]
        n = w.sum(-1)
        values = (w * b).sum(-1) / np.where(n > 0, n, np.nan)
        low, high = np.nanpercentile(values, [2.5, 97.5])
        exact = 0.025 ** (1 / keep.sum())  # for shares of 0 and 100%, as in results.py
        if minus is None and (p[keep] == 0).all():
            high = max(high, 1 - exact)
        if minus is None and (p[keep] == 1).all():
            low = min(low, exact)
        return p[keep].mean(), low, high, int(keep.sum())


rows, text = [], []
say = lambda s="": (text.append(s), print(s))
tables = {sim: read(sim) for sim in ("racing", "rivers", "solar")}
for sim, lines in tables.items():
    if sum(d["counts"] for (_, kind), d in lines.items() if kind == "one") < SETS:
        sys.exit(f"{sim} does not have its {SETS} sets yet")
for sim, lines in tables.items():
    order = sorted({s for s, _ in lines})
    counting = [s for s in order if lines[s, "one"]["counts"]][:SETS]
    rng = np.random.default_rng(20261230)
    draws = rng.multinomial(SETS, np.ones(SETS) / SETS, RESAMPLES)
    early = [s for s in order if s < DRAWN]
    rng.multinomial(len(early), np.ones(len(early)) / len(early), RESAMPLES)
    for kind in ("one", "varied"):
        pool = places = None
        if sim == "racing" or (sim, kind) == ("solar", "one"):
            pool = sorted({u.split("_")[0] for s in {*counting, *early} for k in (("one", "varied") if sim == "racing" else ["one"]) for u in lines[s, k]["units"].split()})
            if (sim, kind) != ("racing", "varied"):
                saved = rng.multinomial(len(pool), np.ones(len(pool)) / len(pool), RESAMPLES)
            places = saved
        t = Table([lines[s, kind] for s in counting], sim)
        say(f"\n== {sim}, {'one place' if kind == 'one' else 'varied data'}: share of fixes that look worse, %")

        def note(what, way, v, show=True):
            rows.append([sim, kind, what, way, *(f"{x:.6g}" for x in v)])
            if show:
                say(f"  {what:50s} {way:13s} {100 * v[0]:6.1f}  [{100 * v[1]:.1f}, {100 * v[2]:.1f}]  {v[3]} sets")

        every = np.ones((SETS, 80), bool)
        kinds = np.array([[b[i][4] for i in WHICH] for b in t.bugs])
        views = {"as in the main results": (0.01, every)}
        views |= {f"cutoff {100 * c:g}%": (c, every) for c in (0.001, 0.005, 0.02, 0.05)}
        views |= {f"without {name}": (0.01, kinds != k) for k, name in TYPES.items()}
        main = Numbers(t, kind, draws, pool, places, views=views)
        for name in views:
            for way in WAYS:
                # a set in which every fix is of the type left out has nothing to give
                note(name, way, main.number((way, name), views[name][1].any(-1)))

        def extremes(title, found):
            for way in WAYS:
                f = [(v[0], name) for name, w, v in found if w == way]
                if f:
                    say(f"  {title + ', ' + str(len(f)) + ' in turn':50s} {way:13s} from {100 * min(f)[0]:.1f} ({min(f)[1]}) to {100 * max(f)[0]:.1f} ({max(f)[1]})")

        found = []
        for bug in sorted({b for l in t.bugs for b in l}):
            for way in WAYS:
                v = main.number((way, "as in the main results"), np.array([bug not in l for l in t.bugs]))
                if v:
                    found.append((bug, way, v))
                    note(f"without {bug}", way, v, False)
        extremes("one bug left out", found)
        found, word = [], "circuit" if sim == "racing" else "region"
        for r in sorted(set(t.region.ravel())):
            n = Numbers(t, kind, draws, pool, places, units=t.region != r)
            for way in WAYS:
                v = n.number((way, ""))
                if v:
                    found.append((r, way, v))
                    note(f"without {word} {r}", way, v, False)
        extremes(f"one {word} left out", found)

        for what, title in (("absolute", "mean absolute error"), ("flow", "plain flow"), ("three", "three tuned settings"), ("long", "search ten times as long")):
            again = read(f"{what}_{sim}")
            some = counting[: LONG if what == "long" else SETS]
            if not all((s, k) in again for s in some for k in ("one", "varied")):
                if again or not (what == "flow" and sim != "rivers" or what == "three" and sim != "racing"):
                    say(f"  {title}: {sum(k == kind for _, k in again)} of {len(some)} sets are there, left out")
                continue
            n = len(some)
            for s in some:
                assert all(again[s, kind][k] == lines[s, kind][k] for k in ("bugs", "units"))
            # sets that the rerun does not have are filled with the main ones and never counted
            u = Table([(again if i < n else lines)[s, kind] for i, s in enumerate(counting)], sim)
            r = Numbers(u, kind, draws, pool, places, views={"as in the main results": (0.01, every)})
            only = np.arange(SETS) < n
            for way in WAYS:
                note(title, way, r.number((way, "as in the main results"), only))
                note(f"{title}, minus the main results", way, r.number((way, "as in the main results"), only, main))

(HERE / f"{RUN}_robust.txt").write_text("\n".join(text).strip() + "\n")
with open(HERE / f"{RUN}_robust.csv", "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["simulator", "data", "change", "judged", "value", "low", "high", "sets"])
    w.writerows(rows)
