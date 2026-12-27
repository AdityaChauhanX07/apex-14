"""Last step of run.sh, makes the tables fit to publish.

Car and lap numbers become 1, 2, 3... so no driver can be read from them. The names of the planted bugs, which the
loop tables repeat on every row, move to bug_sets.csv.
"""
import glob
import os
import sys

import pandas as pd

folder = sys.argv[1]
bug_sets = []
for f in sorted(glob.glob(f"{folder}/*.csv")):
    d = pd.read_csv(f)
    if "set" not in d:
        continue
    if "_racing" in f and "unit" in d and d.unit.str.count("_").eq(2).all():
        names = {}
        for u in sorted(d.unit.unique()):
            c = u.split("_")[0]
            names[u] = f"{c}_{sum(n.startswith(c + '_') for n in names.values()) + 1}"
        d.unit = d.unit.map(names)
    if "bugs" in d:
        b = d[["set", "bugs"]].drop_duplicates().sort_values("set")
        b.insert(0, "table", os.path.basename(f)[:-4])
        bug_sets.append(b)
    d = d.drop(columns=["bugs", "wi_mean", "wi_drag", "rain20"], errors="ignore")
    d.sort_values([c for c in ("set", "bench", "unit") if c in d], kind="stable").to_csv(f, index=False)
if bug_sets:
    pd.concat(bug_sets).to_csv(f"{folder}/bug_sets.csv", index=False)
