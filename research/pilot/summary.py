"""Every pilot number, straight from the tables in results/. Needs numpy and pandas only."""
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).parent / "results"
rng = np.random.default_rng(1)


def ci(v, unit="%"):
    """mean with a 95% bootstrap range over bug sets"""
    v = np.asarray(v, float)
    b = rng.choice(v, (4000, len(v))).mean(1)
    return f"{v.mean():5.1f}{unit} [{np.percentile(b, 2.5):.1f}, {np.percentile(b, 97.5):.1f}]"


def read(name, keys, unit=None, units=8):
    """one row per fix: error before, straight after and after re-tuning, averaged over the units of the data set"""
    d = pd.read_csv(HERE / name)
    if unit:
        assert (d.groupby([k for k in keys if k in ("set", "bench")]).unit.nunique() == units).all(), name
        d = d.groupby(keys)[["before", "straight", "retuned"]].mean().reset_index()
    return d


def worse(d, col, cut=0.01):
    """share of fixes per bug set that raise the error by more than the cutoff, in %"""
    return ((d[col] / d.before - 1 > cut).groupby(d.set).mean() * 100)


def judged(label, d):
    print(f"\n{label}, {d.set.nunique()} bug sets")
    for cut in (0.0001, 0.01, 0.05):
        print(f"  error up more than {cut:6.2%}:  straight away {ci(worse(d, 'straight', cut))}   re-tuned {ci(worse(d, 'retuned', cut))}")
    ch = d.retuned / d.before - 1
    print(f"  after re-tuning: worse {np.mean(ch > .01):.0%}, no clear change {np.mean(ch.abs() <= .01):.0%}, better {np.mean(ch < -.01):.0%}")


def loops(name, keys):
    """from a table of errors for all 32 states: share of fixes that look worse, and how the keep-if-better loop ends"""
    d = pd.read_csv(HERE / name)
    e = d.pivot_table(index=keys, columns="sub", values="rmse", aggfunc="mean")
    unseen = d.pivot_table(index=keys, columns="sub", values="test", aggfunc="mean").values if "test" in d else None
    steps = [(x, i) for x in range(1, 32) for i in range(5) if x >> i & 1]
    share = pd.Series(np.mean([e[x ^ (1 << i)] / e[x] - 1 > 0.01 for x, i in steps], axis=0) * 100, e.index)
    stuck = []
    for k, row in enumerate(e.values):
        ends = []
        for _ in range(200):
            x, moved = 31, True
            while moved and x:
                moved = False
                for i in rng.permutation([i for i in range(5) if x >> i & 1]):
                    if row[x ^ (1 << i)] < row[x] * 0.999:
                        x, moved = x ^ (1 << i), True
                        break
            left = [i for i in range(5) if x >> i & 1]
            harm = unseen is not None and unseen[k, x] > unseen[k, 0] * 1.05
            ends.append((len(left), any(row[x ^ (1 << i)] > row[x] * 1.001 for i in left), harm))
        stuck.append(np.mean(ends, axis=0))
    return share, pd.DataFrame(stuck, e.index, ["left", "blocked", "harm"])


print("1. HOW A FIX IS JUDGED (each lap or river-year tuned on its own)")
r = read("judge_racing.csv", ["set", "unit", "x", "bit"])
r = r[~r.unit.str.startswith("Spa")]  # Spa qualifying was wet
assert (r.groupby("set").unit.nunique() == 8).all()
r = r.groupby(["set", "x", "bit"])[["before", "straight", "retuned"]].mean().reset_index()
judged("racing, 8 dry laps on 4 circuits", r)
riv = read("judge_rivers.csv", ["set", "bench", "x", "bit"], unit=True)
one, many = riv[riv.bench == "same"], riv[riv.bench == "varied"]
judged("rivers, 8 years of one river", one)
judged("rivers, 1 year of each of 8 rivers", many)

print("\nby number of planted bugs still in the code (1 to 5), re-tuned, share that looks worse")
for label, d in (("racing", r), ("one river", one), ("eight rivers", many)):
    w = (d.retuned / d.before > 1.01).groupby(d.x.map(int.bit_count)).mean()
    print(f"  {label:13s}" + "  ".join(f"{100 * v:4.0f}%" for v in w))

print("\n2. ONE PLACE AGAINST SEVERAL, after re-tuning, paired by bug set (points = one place minus several)")
diff = [(worse(one, "retuned") - worse(many, "retuned")).values]
stop = []
for f in ("loop_rivers_a.csv", "loop_rivers_b.csv"):
    s, l = loops(f, ["bench", "set"])
    diff.append((s["same"] - s["varied"]).values)
    stop.append(l)
print(f"  rivers, judging run alone, {len(diff[0])} bug sets: {ci(diff[0], ' points')}")
print(f"  rivers, all runs, {sum(map(len, diff))} bug sets: {ci(np.concatenate(diff), ' points')}")
sv, lv = loops("loop_racing_varied.csv", ["set"])
single = [loops(f"loop_racing_{c}.csv", ["set"]) for c in ("Catalunya", "Monza", "Silverstone", "Spielberg")]
print(f"  racing, {len(sv)} bug sets: {ci(np.mean([s for s, _ in single], axis=0) - sv.values, ' points')}")

print("\n3. KEEP-IF-BETTER LOOP, starts with 5 bugs and is offered only correct fixes")
stop = pd.concat([stop[0], stop[1].rename(lambda s: s + 100, level="set")])
for label, l in (("racing, 4 circuits", lv), ("racing, 1 circuit", sum(x for _, x in single) / 4), ("one river", stop.loc["same"]), ("eight rivers", stop.loc["varied"])):
    print(f"  {label:18s} bugs left {ci(l.left, '')}   loops stopped with a fix that raises the error {ci(l.blocked * 100)}")

for label, k in (("one river", "same"), ("eight rivers", "varied")):
    print(f"  {label:18s} error on unseen years over 5% above the bug-free version {ci(stop.loc[k].harm * 100)}")

print("\n4. CONTROL: simulated laps, the planted bugs are the only flaws")
c1 = pd.read_csv(HERE / "control_1_bug.csv").pivot_table(index=["set", "unit"], columns="sub", values="rmse")
print(f"  1 bug planted: fixing it raises the error in {(c1[0] > c1[1] * 1.01).sum()} of {len(c1)} cases")
e = pd.read_csv(HERE / "control_5_bugs.csv").pivot_table(index="set", columns="sub", values="rmse", aggfunc="mean")
for n in range(1, 6):
    s = [(e[x ^ (1 << i)] > e[x] * 1.01).mean() for x in range(1, 32) if x.bit_count() == n for i in range(5) if x >> i & 1]
    print(f"  {n} of the 5 bugs still in: {np.mean(s):.0%} of correct fixes look worse")

print("\n5. ONE GROUP OF SETTINGS SHARED BY THE WHOLE DATA SET")
sr, sh = read("shared_rivers.csv", None), read("shared_racing.csv", None)
print("  bug sets:", sr.set.nunique(), "rivers,", sh.set.nunique(), "racing")
print(f"  one river, 8 years:      straight away {ci(worse(sr, 'straight'))}   re-tuned {ci(worse(sr, 'retuned'))}")
v = sh[sh.bench == "varied"]
print(f"  racing, 4 circuits:      straight away {ci(worse(v, 'straight'))}   re-tuned {ci(worse(v, 'retuned'))}")
by = {c: sh[sh.bench == c] for c in ("Catalunya", "Monza", "Silverstone", "Spielberg")}
m1 = np.mean([worse(d, "straight") for d in by.values()], axis=0), np.mean([worse(d, "retuned") for d in by.values()], axis=0)
print(f"  racing, 1 circuit:       straight away {ci(m1[0])}   re-tuned {ci(m1[1])}")
for c, d in by.items():
    print(f"    {c:12s} re-tuned {ci(worse(d, 'retuned'))}")
print(f"  racing, one circuit minus four, re-tuned: {ci(m1[1] - worse(v, 'retuned').values, ' points')}")

print("\n6. RIVERS, RE-TUNED FIXES SCORED ON YEARS THAT WERE NOT USED FOR TUNING")
u = pd.concat([pd.read_csv(HERE / f"loop_rivers_{k}.csv").assign(run=k) for k in "ab"])
steps = [(x, i) for x in range(1, 32) for i in range(5) if x >> i & 1]
for label, k in (("one river", "same"), ("eight rivers", "varied")):
    t = u[u.bench == k].pivot_table(index=["run", "set"], columns="sub", values="test", aggfunc="mean")
    print(f"  {label:18s} {ci(np.mean([t[x ^ (1 << i)] > t[x] * 1.01 for x, i in steps], axis=0) * 100)} look worse, {len(t)} bug sets")


def at_once(label, d):
    """share of cases that look worse after re-tuning when k bugs are fixed together"""
    out = []
    for _, g in d.groupby("set"):
        e = dict(zip(g.x, g.before)) | dict(zip([x ^ (1 << b) for x, b in zip(g.x, g.bit)], g.retuned))
        pairs = [(x, y) for x in range(1, 32) for y in range(x) if x & y == y]
        out.append([100 * np.mean([e[y] / e[x] - 1 > 0.01 for x, y in pairs if (x ^ y).bit_count() == k]) for k in (1, 2, 3, 4, 5)])
    print(f"  {label:18s} " + "   ".join(f"{k}: {ci(v)}" for k, v in enumerate(np.transpose(out), 1)))


print("\n\n7. FIXING SEVERAL BUGS AT ONCE (after re-tuning, by number of bugs fixed together)\n")
at_once("racing", r.groupby(["set", "x", "bit"])[["before", "retuned"]].mean().reset_index())
at_once("one river", riv[riv.bench == "same"])
at_once("eight rivers", riv[riv.bench == "varied"])
