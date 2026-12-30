"""Does the plan keep the rules of the design? python check_plan.py trial|main"""
import collections, csv, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RUN = sys.argv[1]
read = lambda p: list(csv.DictReader(open(ROOT / p)))
bugs = {r["bug"]: r for r in read("bugs/bugs.csv")}
gone = {r["bug"] for r in read("bugs/dropped.csv")}
bad = {r["unit"].replace(" ", "_") for r in read("get_data/lists/bad_fit.csv")}
index = read(f"data/racing/{2024 if RUN == 'trial' else 2025}/index.csv")
rivers = {r["gauge"]: r for r in read("get_data/lists/rivers.csv")}
solar = {(r["group"], r["system"]): r for r in read("get_data/lists/solar.csv")}
place = lambda u: u.split("_")[0]
for sim in ("racing", "rivers", "solar"):
    plan, used = read(f"runs/plan_{RUN}_{sim}.csv"), collections.Counter()
    for r in plan:
        seven = r["bugs"].split() + r["outside"].split()
        assert len(seven) == 7 and len({bugs[b]["place"] for b in seven}) == 7 and not gone & set(seven) and all(bugs[b]["simulator"] == sim for b in seven)
        for kind in ("one", "varied"):
            units, aside = r[kind].split(), [a.split(",") for a in r[kind + "_aside"].split()]
            assert len(set(units)) == 8 == len(aside) and len({place(u) for u in units}) == (1 if kind == "one" else 8)
            assert not {a for x in aside for a in x} & set(units) or (RUN == "trial" and sim == "racing")
            used.update((kind, place(u)) for u in units[: 1 if kind == "one" else 8])
            for u, a in zip(units, aside):
                assert u not in bad and not bad & set(a) and len(set(a)) == len(a) == (4 if sim == "racing" else 2) and u not in a
                if sim == "racing":
                    me, rest = index[int(u.split("_")[1])], [index[int(x.split("_")[1])] for x in a]
                    assert me["circuit"] == place(u) and me["rank"] == "1" and {x["car"] for x in rest} == {me["car"]}
                    assert [x["circuit"] for x in rest[:2]] == [place(u)] * 2 and rest[2]["circuit"] != rest[3]["circuit"] and rest[2]["rank"] == rest[3]["rank"] == "1"
                    out = {place(u)} if RUN == "trial" else {place(v) for v in units}
                    assert not {x["circuit"] for x in rest[2:]} & out
                else:
                    assert {place(x) for x in a} == {place(u)}
                    if sim == "rivers":
                        good = rivers[place(u)]
                        assert (good["group"] == "trial") == (RUN == "trial") and {x.split("_")[1] for x in [u, *a]} <= set(good["years"].split())
                    else:
                        g = solar[("trial, " if RUN == "trial" else "") + ("one place" if kind == "one" else "varied"), place(u)]
                        assert u.split("_")[1] in g["used"].split() and [x.split("_")[1] for x in a] == g["set_aside"].split()
            if sim == "racing":
                assert len({index[int(u.split("_")[1])]["car"] for u in units}) == 8 or kind == "varied"
    for kind in ("one", "varied"):
        n = [v for (k, _), v in used.items() if k == kind]
        print(f"{RUN} {sim} {kind}: {len(plan)} sets keep every rule, {len(n)} places, each used {min(n)} to {max(n)} times")
