"""Pick the best clean dry lap of each car per circuit, and lay out the folders the loop runs read."""
import glob
import os
import re
import shutil

import pandas as pd

rows = []
for f in glob.glob("aligned/*.log"):
    with open(f) as g:
        rows.append(dict(lap=os.path.basename(f)[:-4], offset=float(re.search(r"s_offset:\s+(-?[\d.]+)", g.read()).group(1))))
index = pd.concat([pd.read_csv(f) for f in sorted(glob.glob("index_*.csv"))])
d = pd.DataFrame(rows).merge(index, on="lap")
d["shift"] = d.offset - d.groupby("track").offset.transform("median")
ok = d[(d["compound"] == "SOFT") & (d["shift"].abs() < 10) & (d.gap < 1.35) & (d.close < 8)]
best = ok.sort_values("T").groupby(["track", "driver"]).head(1).sort_values("lap")
for f in ("best", "sets"):
    shutil.rmtree(f, ignore_errors=True)
for track, laps in best.groupby("track"):
    names = sorted(f"{l}.al.csv" for l in laps.lap)
    for folder, chosen in (("best", names), (f"sets/{track}", names), ("sets/varied", names[:2])):
        os.makedirs(folder, exist_ok=True)
        for n in chosen:
            shutil.copy(f"aligned/{n}", folder)
print(best.groupby("track").size().to_dict())
