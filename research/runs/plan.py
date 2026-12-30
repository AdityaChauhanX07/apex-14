"""Fix every bug set and every unit of data before anything runs: python plan.py trial|main

Writes plan_<trial|main>_<simulator>.csv, one row for each bug set in the order they are used. The program `experiment`
goes down the list until enough sets count. The bugs come from ../bugs/draw_sets.py, the units from the lists of phase 4
without those in bad_fit.csv.

  one, varied              the 8 units of each kind of data
  one_aside, varied_aside  for each of them the units set aside, split by a comma. In racing the first two are other laps
                           of the same car, the last two its fastest lap on circuits this bug set does not use

Units are named place_year. A lap is circuit_row, its row in data/racing/<season>/index.csv, counted from 0.
"""
import csv, random, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "bugs"))
from draw_sets import SEED, draw

read = lambda p: list(csv.DictReader(open(ROOT / p)))
trial = sys.argv[1] == "trial"
# about three times as many as should be needed, and more never changes the ones before
SETS = {"racing": 100, "rivers": 400, "solar": 100} if trial else {"racing": 1000, "rivers": 5000, "solar": 1200}
BUG_SEED = {s: v + 100 if trial else v for s, v in SEED.items()}
DATA_SEED = {"racing": 2401, "rivers": 2402, "solar": 2403}
bad = {(r["simulator"], r["unit"].replace(" ", "_")) for r in read("get_data/lists/bad_fit.csv")}


def racing(rnd):
    laps = {}
    for i, r in enumerate(read(f"data/racing/{2024 if trial else 2025}/index.csv")):
        assert ("racing", r["name"]) not in bad
        laps.setdefault((r["circuit"], r["car"]), {})[int(r["rank"])] = f"{r['circuit']}_{i}"
    circuits = sorted({c for c, _ in laps})
    three = {c: sorted(car for (d, car), l in laps.items() if d == c and len(l) == 3) for c in circuits}

    def car_lap(c, car, others):
        """the car's fastest lap, its two others, and its fastest on two of the other circuits"""
        l = laps[c, car]
        away = rnd.sample([laps[d, car][1] for d in others if (d, car) in laps], 2)
        return l[1], ",".join([l[2], l[3], *away])

    def can(c, others):
        return [car for car in three[c] if sum((d, car) in laps for d in others) >= 2]

    while True:
        c = rnd.choice(circuits)
        others = [d for d in circuits if d != c]
        one = [car_lap(c, car, others) for car in rnd.sample(can(c, others), 8)]
        while True:
            eight = rnd.sample(circuits, 8)
            # the trial has only 8 circuits, so a lap is tested on two of the other seven
            free = {c: [d for d in circuits if (d != c if trial else d not in eight)] for c in eight}
            if all(can(c, free[c]) for c in eight):
                break
        yield one, [car_lap(c, rnd.choice(can(c, free[c])), free[c]) for c in eight]


def rivers(rnd):
    years = {}
    for r in read("get_data/lists/rivers.csv"):
        if (r["group"] == "trial") == trial:
            g = r["gauge"]
            years[g] = [f"{g}_{y}" for y in r["years"].split() if ("rivers", f"{g}_{y}") not in bad]
    gauges = sorted(g for g in years if len(years[g]) >= 10)
    while True:
        ten = rnd.sample(years[rnd.choice(gauges)], 10)
        three = [rnd.sample(years[g], 3) for g in rnd.sample(gauges, 8)]
        yield [(y, ",".join(ten[8:])) for y in ten[:8]], [(t[0], ",".join(t[1:])) for t in three]


def solar(rnd):
    groups = {"one place": {}, "varied": {}}
    for r in read("get_data/lists/solar.csv"):
        if r["group"].startswith("trial") == trial:
            used, aside = ([f"{r['system']}_{y}" for y in r[k].split()] for k in ("used", "set_aside"))
            if not any(("solar", u) in bad for u in used + aside):
                groups[r["group"].replace("trial, ", "")][r["system"]] = [(u, ",".join(aside)) for u in used]
    one, varied = groups["one place"], groups["varied"]
    while True:
        yield one[rnd.choice(sorted(one))], [varied[s][0] for s in rnd.sample(sorted(varied), 8)]


for sim, units in (("racing", racing), ("rivers", rivers), ("solar", solar)):
    data = units(random.Random(DATA_SEED[sim] + (100 if trial else 0)))
    with open(HERE / f"plan_{sys.argv[1]}_{sim}.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["set", "bugs", "outside", "one", "one_aside", "varied", "varied_aside"])
        for (k, bugs, outside), (one, varied) in zip(draw(sim, SETS[sim], BUG_SEED[sim]), data):
            w.writerow([k, " ".join(bugs), " ".join(outside)] + [" ".join(x[i] for x in d) for d in (one, varied) for i in (0, 1)])
