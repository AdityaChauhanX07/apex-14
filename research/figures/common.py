"""What the figures and the tables both need: the raw tables, the names of the places, and which pairs of places hide each other."""
import csv, json, lzma, re
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SIMS, KINDS = ("racing", "rivers", "solar"), {"one": "one place", "varied": "varied data"}
wanted = lambda run: 12 if run == "trial" else 200
fewest = lambda run: 1 if run == "trial" else 5  # a pair of places is only named if it was drawn in this many sets


def lines(run, sim):
    whole = HERE.parent / f"runs/raw/{run}_{sim}.jsonl.xz"
    for p in [whole] if whole.exists() else sorted((HERE.parent / "runs/raw/parts").glob(f"{run}_{sim}.*.jsonl.xz")):
        for l in lzma.open(p, "rt"):
            d = json.loads(l)
            if "set" in d:
                yield d


def tables(run, sim):
    """the bug sets that count, by kind of data"""
    out = {k: {} for k in KINDS}
    for d in lines(run, sim):
        if d["counts"]:
            out[d["kind"]][d["set"]] = d
    if len(out["one"]) < wanted(run):
        raise SystemExit(f"{sim} has {len(out['one'])} of {wanted(run)} sets")
    return {k: [v[s] for s in sorted(v)[: wanted(run)]] for k, v in out.items()}


def errors(d, on="tuned"):
    """tuned error of the 32 versions over all 8 units, on real data or on="clean", and the smallest rise that can be seen"""
    e = np.array(d[on], dtype=float)[:, :32]
    return np.where(np.isfinite(e), e, np.inf).mean(0), 1e-4 * np.mean(d["mean"])


def verdict(a, b, floor, cut=0.01):
    """1 if b looks worse than a, -1 if better, 0 if there is nothing to see"""
    return int(b > a * (1 + cut) and b - a > floor) - int(b < a * (1 - cut) and a - b > floor)


def share_worse(d):
    """share of the 80 correct single fixes of one bug set that look worse when tuned again"""
    e, floor = errors(d)
    return np.mean([verdict(e[v], e[v ^ 1 << i], floor) > 0 for v in range(1, 32) for i in range(5) if v >> i & 1])


SHOWN = ("racing", "varied")  # the bug set shown in full comes from here


def typical(sets):
    """the first bug set whose share of fixes that look worse is closest to the average, and how many are equally close"""
    shares = [share_worse(d) for d in sets]
    away = [abs(s - np.mean(shares)) for s in shares]
    return sets[int(np.argmin(away))], sum(a - min(away) < 1e-9 for a in away)


def loop_ends(d):
    """chance that the keep-if-better loop ends with 0 to 5 bugs, every fix that helps being tried first equally often"""
    e, floor = errors(d)
    chance, ends = np.zeros(32), np.zeros(6)
    chance[31] = 1
    for v in sorted(range(32), key=lambda v: -v.bit_count()):
        kept = [v ^ 1 << i for i in range(5) if v >> i & 1 and verdict(e[v], e[v ^ 1 << i], floor, 0.001) < 0]
        for w in kept:
            chance[w] += chance[v] / len(kept)
        if not kept:
            ends[v.bit_count()] += chance[v]
    return ends


def places(sim):
    """number of each place and what it works out"""
    found = re.findall(r"^### (\w\d\d) (.+)$", (HERE.parent / "bugs/list.md").read_text(), re.M)
    return {code: name for code, name in found if code[0] == {"racing": "R", "rivers": "W", "solar": "P"}[sim]}


def pairs(data):
    """Two bugs in, one is fixed, tuned again. For each pair of places: how often that looks worse on synthetic data, where the
    second bug is the only possible reason, how often on measured data, of how many, in how many sets."""
    out = {}
    for kind in KINDS:
        for d in data[kind]:
            (clean, floor), (real, _) = errors(d, "clean"), errors(d)
            at = [b.split("-")[0] for b in d["bugs"].split()]
            for i in range(5):
                for j in range(5):
                    if i != j:
                        found = out.setdefault(tuple(sorted((at[i], at[j]))), [0, 0, 0, set()])
                        for n, e in enumerate((clean, real)):
                            found[n] += verdict(e[1 << i | 1 << j], e[1 << i], floor) > 0
                        found[2] += 1
                        found[3].add(d["set"])
    return {k: (hide, worse, of, len(sets)) for k, (hide, worse, of, sets) in out.items()}
