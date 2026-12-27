"""Draw the bug sets for the main runs: python3 draw_sets.py racing

A set is 5 places drawn without repeats, then for each place one of its mistake types, then one bug of that type,
all with equal chances. Two more bugs, from places outside the set, are the wrong changes offered to every state.
Bugs named in dropped.csv (written in the trial run, with the reason) are left out. The seeds are fixed here.
"""
import csv
import random
import sys
from pathlib import Path

HERE = Path(__file__).parent
SEED = {"racing": 1401, "rivers": 1402, "solar": 1403}
SETS, BUGS, OUTSIDE = 200, 5, 2


def draw(sim, seed=None, sets=SETS):
    gone = HERE / "dropped.csv"
    gone = {r["bug"] for r in csv.DictReader(gone.open())} if gone.exists() else set()
    pool = {}
    for r in csv.DictReader((HERE / "bugs.csv").open()):
        if r["simulator"] == sim and r["bug"] not in gone:
            pool.setdefault(r["place"], {}).setdefault(r["type"], []).append(r["bug"])
    rnd = random.Random(SEED[sim] if seed is None else seed)
    for k in range(sets):
        bugs = [rnd.choice(pool[p][rnd.choice(sorted(pool[p]))]) for p in rnd.sample(sorted(pool), BUGS + OUTSIDE)]
        yield k, bugs[:BUGS], bugs[BUGS:]


if __name__ == "__main__":
    w = csv.writer(sys.stdout, lineterminator="\n")
    w.writerow(["set", "bugs", "outside"])
    for k, inside, outside in draw(sys.argv[1]):
        w.writerow([k, " ".join(inside), " ".join(outside)])
