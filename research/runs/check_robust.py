"""Work out the shares of <run>_robust.csv a second time: python check_robust.py trial|main

Written apart from robust.py, fix by fix, in plain Python without numpy. Covers all shares judged after tuning again, not
the ranges. Stops with an error if one differs.
"""
import csv, json, lzma, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUN = sys.argv[1]
SETS, LONG = (12, 3) if RUN == "trial" else (200, 20)
RERUNS = {"mean absolute error": "absolute", "plain flow": "flow", "three tuned settings": "three", "search ten times as long": "long"}
TYPES = {"wrong sign": "S", "missing term": "M", "wrong number": "N", "unit mix-up": "U"}
square = {r["system"]: r["region"] for r in csv.DictReader(open(HERE.parent / "get_data/lists/solar_regions.csv"))}


def sets_of(name):
    whole = HERE / f"raw/{RUN}_{name}.jsonl.xz"
    files = [whole] if whole.exists() else sorted((HERE / "raw/parts").glob(f"{RUN}_{name}.*.jsonl.xz"))
    found = [json.loads(l) for f in files for l in lzma.open(f, "rt")]
    return {(d["set"], d.get("kind", "one")): d for d in found if "set" in d}


def region(sim, unit):
    place = unit.split("_")[0]
    return place if sim == "racing" else place[:2] if sim == "rivers" else square[place]


def share(sim, d, cut=0.01, no_type=None, no_region=None):
    """share of the correct single fixes of one set that raise the error, None if nothing is left to count"""
    bugs = d["bugs"].split()
    units = [n for n, u in enumerate(d["units"].split()) if region(sim, u) != no_region]
    if not units:
        return None
    error = []
    for version in range(32):
        per_unit = [d["tuned"][n][version] for n in units]
        # a version that cannot run on one unit is worse than any that can
        error.append(float("inf") if any(e is None or e != e or e > 1e190 for e in per_unit) else sum(per_unit) / len(units))
    smallest = 0.0001 * sum(d["mean"][n] for n in units) / len(units)
    worse = fixes = 0
    for version in range(1, 32):
        for n, bug in enumerate(bugs):
            if version & (1 << n) and bug[4] != no_type:
                before, after = error[version], error[version - (1 << n)]
                fixes += 1
                worse += after > before * (1 + cut) and (after == float("inf") > before or after - before > smallest)
    return worse / fixes if fixes else None


tables, checked, wrong = {}, 0, 0
rows = [r for r in csv.DictReader(open(HERE / f"{RUN}_robust.csv")) if r["judged"] == "re-tuned"]
for r in rows:
    sim, kind, change = r["simulator"], r["data"], r["change"]
    if sim not in tables:
        tables[sim] = sets_of(sim)
    main = tables[sim]
    counting = [s for s in sorted({s for s, _ in main}) if main[s, "one"]["counts"]][:SETS]
    sets, more, minus = [main[s, kind] for s in counting], {}, None
    name = change.replace(", minus the main results", "")
    if name in RERUNS:
        key = f"{RERUNS[name]}_{sim}"
        if key not in tables:
            tables[key] = sets_of(key)
        some = counting[:LONG] if name == "search ten times as long" else counting
        sets = [tables[key][s, kind] for s in some]
        minus = [main[s, kind] for s in some] if name != change else None
    elif change.startswith("cutoff "):
        more = {"cut": float(change[7:-1]) / 100}
    elif change.startswith(("without circuit ", "without region ")):
        more = {"no_region": change.split(" ", 2)[2]}
    elif change.startswith("without ") and change[8:] in TYPES:
        more = {"no_type": TYPES[change[8:]]}
    elif change.startswith("without "):
        sets = [d for d in sets if change[8:] not in d["bugs"].split()]
    else:
        assert change == "as in the main results", change
    found = [v for v in (share(sim, d, **more) for d in sets) if v is not None]
    value = sum(found) / len(found) - (sum(share(sim, d) for d in minus) / len(minus) if minus else 0)
    checked += 1
    if abs(value - float(r["value"])) > 1e-5:
        wrong += 1
        print("differs:", sim, kind, change, value, r["value"])
print(f"{checked} shares, {wrong} differ")
sys.exit(wrong > 0)
