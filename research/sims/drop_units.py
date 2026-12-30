"""The last data rule: a unit drops out if the bug-free tuned simulator explains less than half of its variance.

Reads data/fits/<simulator>.csv (from the program fit_units), writes get_data/lists/bad_fit.csv and prints what is left.
A river needs ten good years. A solar system has its years drawn once, so it drops out if one of them does.
"""
import collections, csv, pathlib

here = pathlib.Path(__file__).resolve().parent.parent
read = lambda p: list(csv.DictReader(open(here / p)))
out = []
for sim in ("racing", "rivers", "solar"):
    fits = read(f"data/fits/{sim}.csv")
    bad = [f for f in fits if float(f["explained"]) < 0.5]
    out += [(sim, f["group"], f["unit"], f"{float(f['explained']):.3f}") for f in bad]
    for group in ("trial", "main"):
        n = sum(f["group"] == group for f in fits)
        b = sum(f["group"] == group for f in bad)
        print(f"{sim}, {group}: {b} of {n} units explain less than half of the variance", end="")
        if sim == "rivers":
            left = collections.Counter(f["unit"].split()[0] for f in fits if f["group"] == group and float(f["explained"]) >= 0.5)
            print(f". Rivers with ten good years left: {sum(v >= 10 for v in left.values())}, fewest good years {min(left.values())}", end="")
        print()
gone = {u.split("_")[0] for sim, _, u, _ in out if sim == "solar"}
systems = collections.defaultdict(set)
for r in read("get_data/lists/solar.csv"):
    systems[r["group"]].add(r["system"])
for group, s in systems.items():
    print(f"solar, {group}: {len(s)} systems, {len(s & gone)} drop out {sorted(s & gone)}, {len(s - gone)} left")
with open(here / "get_data/lists/bad_fit.csv", "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["simulator", "group", "unit", "explained"])
    w.writerows(sorted(out))
print(len(out), "units in get_data/lists/bad_fit.csv")
