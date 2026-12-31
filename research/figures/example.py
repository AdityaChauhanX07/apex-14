"""Pack the example of the opening picture: ../sims/target/release/trace trial rivers 39 one 6:6 6:4 4:4 0:0 | python example.py

River 02215100, bug set 39 of the trial. Version 6 has two bugs: the tilt of the Earth entered twice as large (W01-N1) and
one part of the sunlight equation left out (W04-M1). Version 4 has only the second one.

The example is picked because it shows the problem clearly. How often this happens is what the study counts.
The errors are the means over the 8 years of the set, the series are those of one of them.
"""
import json, sys
from pathlib import Path

YEAR = "02215100_2006"
rows = [json.loads(l) for l in sys.stdin]
errors, series = {}, {}
for r in rows:
    if "error" in r:
        errors.setdefault(r["pair"], []).append(r["error"])
    if r["unit"] == YEAR:
        series[r["pair"]] = r["series"]
out = {"unit": YEAR, "series": "square root of the daily flow in mm, from 1 October", "errors": {k: round(sum(v) / len(v), 4) for k, v in errors.items()}, **series}
Path(__file__).with_name("example.json").write_text(json.dumps(out, separators=(",", ":")) + "\n")
print(out["errors"])
