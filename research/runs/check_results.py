"""Work out the main numbers a second time, straight from their definitions and with plain loops: check_results.py trial|main

Shares no code with results.py. The keep-if-better loop is played out in random orders here, results.py works it out exactly.
"""
import csv, json, lzma, math, random, sys
from pathlib import Path

HERE, RUN = Path(__file__).resolve().parent, sys.argv[1]
SETS = 12 if RUN == "trial" else 200
want = {(r["simulator"], r["data"], r["number"]): float(r["value"]) for r in csv.DictReader(open(HERE / f"{RUN}_numbers.csv"))}
bad = lambda x: math.inf if x is None else x
mean = lambda v: sum(v) / len(v)
worst = 0
for sim in ("racing", "rivers", "solar"):
    for kind in ("one", "varied"):
        sets = {}
        whole = HERE / f"raw/{RUN}_{sim}.jsonl.xz"
        for p in [whole] if whole.exists() else (HERE / "raw/parts").glob(f"{RUN}_{sim}.*.jsonl.xz"):
            for l in lzma.open(p, "rt"):
                d = json.loads(l)
                if d.get("kind") == kind and d["counts"]:
                    sets[d["set"]] = d
        assert len(sets) >= SETS
        got, rnd = {}, random.Random(5)
        add = lambda name, value: got.setdefault(name, []).append(value)
        for k in sorted(sets)[:SETS]:
            d = sets[k]
            floor = 1e-4 * mean(d["mean"])
            up = lambda a, b, c=0.01: b > a * (1 + c) and b - a > floor
            down = lambda a, b, c=0.01: b < a * (1 - c) and a - b > floor
            data = lambda name, i: mean([bad(u[i]) for u in d[name]])
            tuned = [data("tuned", v) for v in range(96)]
            clean, noisy = ([data(c, v) for v in range(32)] for c in ("clean", "noisy"))
            aside = [2, 3] if sim == "racing" else [0, 1]
            unseen = [mean([mean([bad(u[a][v]) for a in aside]) for u in d["unseen"]]) for v in range(32)]
            own = [u[0] for u in d["tuned"]]
            even = lambda name, i: mean([bad(u[i]) / o for u, o in zip(d[name], own)])
            level = 1e-4 * mean([m / o for m, o in zip(d["mean"], own)])
            steps = lambda a, b: b > a * 1.01 and b - a > level
            pairs = [(v, w) for v in range(32) for w in range(v) if (v | w) == v]
            hits = {n: [] for n in ("straight", "re", "un", "one", "noisy", "clean", "fix1", "fix2", "wrong1", "wrong2", "wrong3", "wrong4", "clean all", "more", "clean more", "even1", "even2", "other", "own", "both", "neither")}
            for v in range(32):
                for i in range(5):
                    if v & 2**i:
                        w = v - 2**i
                        first = data("straight", pairs.index((v, w)))
                        hits["straight"].append(up(tuned[v], first))
                        hits["re"].append(up(tuned[v], tuned[w]))
                        hits["un"].append(up(unseen[v], unseen[w]))
                        hits["fix1"].append(down(tuned[v], first))
                        hits["fix2"].append(down(tuned[v], tuned[w]))
                        hits["clean all"].append(up(clean[v], clean[w]))
                        if up(tuned[v], tuned[w]):
                            reasons = up(clean[v], clean[w]), up(tuned[2**i], tuned[0])
                            for n, yes in zip(("other", "own", "both", "neither"), (*reasons, all(reasons), not any(reasons))):
                                hits[n].append(yes)
                        hits["even1"].append(steps(even("tuned", v), even("straight", pairs.index((v, w)))))
                        hits["even2"].append(steps(even("tuned", v), even("tuned", w)))
                        if w != 0:
                            hits["more"].append(up(tuned[v], tuned[w]))
                            hits["clean more"].append(up(clean[v], clean[w]))
                        else:
                            hits["one"].append(up(tuned[v], tuned[w]))
                            hits["noisy"].append(up(noisy[v], noisy[w]))
                            hits["clean"].append(up(clean[v], clean[w]))
                for o in (0, 1):
                    hits["wrong1"].append(down(tuned[v], data("wrong", 32 * o + v)))
                    hits["wrong2"].append(down(tuned[v], tuned[32 * (o + 1) + v]))
                    hits["wrong3"].append(up(tuned[v], data("wrong", 32 * o + v)))
                    hits["wrong4"].append(up(tuned[v], tuned[32 * (o + 1) + v]))
            for n, words in (("other", "the other bugs are enough"), ("own", "own flaws are enough"), ("both", "both reasons"), ("neither", "neither reason")):
                got.setdefault(f"of those that look worse, re-tuned, {words}", []).extend(hits.pop(n))
            h = {n: mean(x) for n, x in hits.items()}
            add("looks worse, straight away", h["straight"])
            add("looks worse, re-tuned", h["re"])
            add("looks worse, re-tuned, unseen data", h["un"])
            add("one bug left, real minus noisy", h["one"] - h["noisy"])
            add("one bug left, real minus clean", h["one"] - h["clean"])
            add("all fixes, real minus clean", h["re"] - h["clean all"])
            add("2 or more bugs left, real minus clean", h["more"] - h["clean more"])
            add("looks worse, straight away, all units count the same", h["even1"])
            add("looks worse, re-tuned, all units count the same", h["even2"])
            add("wrong change looks worse, straight away", h["wrong3"])
            add("wrong change looks worse, re-tuned", h["wrong4"])
            add("rise in wrong changes minus rise in fixes", h["wrong2"] - h["wrong1"] - (h["fix2"] - h["fix1"]))
            for _ in range(4000 if RUN == "trial" else 400):
                v = 31
                while True:
                    offers = [v - 2**i for i in range(5) if v & 2**i]
                    rnd.shuffle(offers)
                    keep = next((w for w in offers if down(tuned[v], tuned[w], 0.001)), None)
                    if keep is None:
                        break
                    v = keep
                add("loop ends with a blocked fix", any(up(tuned[v], tuned[w], 0.001) for w in offers))
                add("loop ends with a fix that looks worse", any(up(tuned[v], tuned[w]) for w in offers))
                add("loop, bugs left", bin(v).count("1"))
                add("loop ends over 5% worse, unseen data", unseen[v] > 1.05 * unseen[0])
        of = "of those that look worse, re-tuned, "
        got[of + "the other bugs minus own flaws"] = [mean(got[of + "the other bugs are enough"]) - mean(got[of + "own flaws are enough"])]
        for name, v in got.items():
            gap, played = abs(mean(v) - want[sim, kind, name]), name.startswith("loop")
            allowed = (0.05 if name.endswith("left") else 0.015) if played else 1e-5
            print(f"{sim} {kind:6s} {name:53s} {want[sim, kind, name]:8.4f} {mean(v):8.4f} {'ok' if gap < allowed else 'DIFFERENT'}")
            worst += gap >= allowed
print("all agree" if not worst else f"{worst} numbers differ")
