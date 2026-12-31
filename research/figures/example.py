"""Pack the example of the opening picture: ../sims/target/release/trace trial rivers 39 one 6:6 6:4 4:4 0:0 | python example.py

River 02215100, bug set 39 of the trial. Version 6 has two bugs: the tilt of the Earth entered twice as large (W01-N1) and
one part of the sunlight equation left out (W04-M1). Version 4 has only the second one.

The example is picked because it shows the problem clearly. How often this happens is what the study counts.
The errors are the means over the 8 years of the set, the series are those of one of them. For the slides there is also how
much water can evaporate in these years with and without the two bugs, worked out from the equations in ../bugs/bugs.csv.
"""
import csv, json, math, sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
YEAR = "02215100_2006"
rows = [json.loads(l) for l in sys.stdin]
errors, series = {}, {}
for r in rows:
    if "error" in r:
        errors.setdefault(r["pair"], []).append(r["error"])
    if r["unit"] == YEAR:
        series[r["pair"]] = r["series"]


def evaporation(units, bugs):
    """what the equations W01 to W05 ask for, in mm a year, with these bugs in"""
    gauge = YEAR.split("_")[0]
    equations = {}
    for r in csv.DictReader(open(ROOT / "bugs/bugs.csv")):
        if r["place"] in ("W01", "W02", "W03", "W04", "W05"):
            equations.setdefault(r["place"], r["right"])
            if r["bug"] in bugs:
                equations[r["place"]] = r["wrong"]
    lat = next(float(r["lat"]) for r in csv.DictReader(open(ROOT / "get_data/lists/rivers.csv")) if r["gauge"] == gauge)
    days = [r for r in csv.DictReader(open(ROOT / f"data/rivers/{gauge}.csv")) if f"{gauge}_{r['year']}" in units]
    names = {"J": np.array([float(r["J"]) for r in days]), "T": np.array([float(r["T"]) for r in days]), "lat": math.radians(lat), "pi": math.pi,
             "sin": np.sin, "cos": np.cos, "tan": np.tan, "arccos": np.arccos, "max": np.maximum}
    for _, e in sorted(equations.items()):
        name, right = e.split(" = ", 1)
        names[name] = eval(right, {}, names)
    return round(float(names["E"].sum()) / len(units))


units = {r["unit"] for r in rows}
water = {k: evaporation(units, b) for k, b in (("no bug", ()), ("both", ("W01-N1", "W04-M1")), ("tilt fixed", ("W04-M1",)), ("only the tilt", ("W01-N1",)))}
out = {"unit": YEAR, "series": "square root of the daily flow in mm, from 1 October", "errors": {k: round(sum(v) / len(v), 4) for k, v in errors.items()}, "evaporation": water, **series}
Path(__file__).with_name("example.json").write_text(json.dumps(out, separators=(",", ":")) + "\n")
print(out["errors"], water)
