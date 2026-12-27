"""How many bug sets does the main study need? Worked out from the spread between bug sets in the pilot.

The question is what it takes to see that one place and varied data give a different share after re-tuning.
Rivers drew one river for each set, as the main study will. The racing pilot ran every set on four circuits, so its
spread is taken per circuit. Needs numpy and pandas.
"""
from pathlib import Path

import numpy as np
import pandas as pd

R = Path(__file__).parent / "results"
rng = np.random.default_rng(0)
STEPS = [(x, i) for x in range(1, 32) for i in range(5) if x >> i & 1]


def share(d):
    e = d.pivot_table(index="set", columns="sub", values="rmse", aggfunc="mean")
    return pd.Series(np.mean([e[x ^ (1 << i)] / e[x] - 1 > 0.01 for x, i in STEPS], axis=0) * 100, e.index)


a, b = pd.read_csv(R / "loop_rivers_a.csv"), pd.read_csv(R / "loop_rivers_b.csv")
b["set"] += 1000
r = pd.concat([a, b])
rivers = share(r[r.bench == "same"]) - share(r[r.bench == "varied"])
varied = share(pd.read_csv(R / "loop_racing_varied.csv"))
racing = pd.DataFrame({c: share(pd.read_csv(R / f"loop_racing_{c}.csv")) - varied
                       for c in ("Catalunya", "Monza", "Silverstone", "Spielberg")})
for name, d, sd in (("rivers", rivers.values, rivers.std()), ("racing", racing.values.ravel(), racing.var().mean() ** 0.5)):
    print(f"{name}: spread between bug sets {sd:.1f} points")
    for sets in (100, 200):
        seen = []
        for true in (2, 3):
            # 2000 made-up studies with this true difference: how often is the whole 95% range above zero?
            s = rng.choice(d - d.mean(), (2000, sets)) + true
            low = [np.percentile(rng.choice(v, (400, sets)).mean(1), 2.5) for v in s]
            seen.append(f"{true} points seen {np.mean(np.array(low) > 0):.0%} of the time")
        print(f"  {sets} sets: range of about +-{1.96 * sd / sets ** 0.5:.1f} points, " + ", ".join(seen))
