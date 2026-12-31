"""Write every number of the text as LaTeX: python write_numbers.py facts | trial|main [folder]

facts: how many bugs, places and entries there are, from the lists in this repo. They were fixed before the main runs.
trial, main: the results, from ../runs/<run>_numbers.csv, <run>_results.txt, <run>_robust.csv and the raw tables, with one of the
sentences below for each prediction. The outcome picks the sentence. All three were written before the results were opened.

In the paper \\n{key} prints the number. A key without a number prints ?? in red.
"""
import csv, json, lzma, re, sys
from collections import Counter
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SIMS = ("racing", "rivers", "solar")
KINDS = {"one": "one place", "varied": "varied data"}
WORDS = "zero one two three four five six seven eight nine ten".split()
found = {}
rows = lambda path: list(csv.DictReader(open(ROOT / path)))

RERUNS = {"absolute": ("mean absolute error", 6), "flow": ("plain flow", 2), "three": ("three tuned settings", 2), "long": ("search ten times as long", 6)}  # change: name, cases

def write(folder, name):
    folder.mkdir(parents=True, exist_ok=True)
    text = [f"% written by write_numbers.py {' '.join(sys.argv[1:2])}"]
    text += [f"\\expandafter\\def\\csname n@{k}\\endcsname{{{v}}}" for k, v in found.items()]
    (folder / f"{name}.tex").write_text("\n".join(text) + "\n")
    print(len(found), "numbers in", folder / f"{name}.tex")


def facts():
    bugs, dropped = rows("bugs/bugs.csv"), rows("bugs/dropped.csv")
    gone = {r["bug"] for r in dropped}
    why = Counter(r["reason"].split(":")[0] for r in dropped)
    found["bugs listed"], found["bugs"] = len(bugs), len(bugs) - len(gone)
    found["bugs cannot run"], found["bugs do nothing"] = WORDS[why["cannot run"]], WORDS[why["does nothing"]]
    for s in SIMS:
        mine = [b for b in bugs if b["simulator"] == s]
        found[f"places {s}"], found[f"bugs {s}"] = len({b["place"] for b in mine}), sum(b["bug"] not in gone for b in mine)

    found["equations"] = sum(found[f"places {s}"] for s in SIMS)
    found["circuits"] = len({r["circuit"] for r in rows("get_data/lists/racing_2025.csv")})
    found["rivers"] = sum(r["group"] == "main" for r in rows("get_data/lists/rivers.csv"))
    bad = {r["unit"].split("_")[0] for r in rows("get_data/lists/bad_fit.csv") if (r["simulator"], r["group"]) == ("solar", "main")}
    for group, key in (("one place", "systems one"), ("varied", "systems varied")):
        found[key] = sum(r["group"] == group and r["system"] not in bad for r in rows("get_data/lists/solar.csv"))

    # the search against one ten times as long
    test = None
    for l in (ROOT / "sims/checks/search.txt").read_text().splitlines():
        if l.startswith("check_search"):
            test = l.split()[1:-1]
        m = re.search(r"known answer found to within 0.1% of the average value: (\d+) of (\d+)", l)
        if m:
            found[" ".join(["known", test[0], *test[2:]])], found["known of"] = m[1], m[2]
        m = re.search(r"lowers the error by more than 0.5% in (\d+) of (\d+)", l)
        if m:
            found[" ".join(["long", test[0], *test[2:]])] = m[1]
            found[" ".join(["long", test[0], *test[2:], "of"])] = m[2]
    # the same test for the reruns, in the order of the file
    tests = ("racing absolute", "solar absolute", "rivers absolute", "racing three", "rivers flow", "rivers flow again")
    blocks = re.findall(r"^(\w+): \d+ sets from.*?by more than 0.5% in (\d+) of (\d+)", (ROOT / "sims/checks/search_reruns.txt").read_text(), re.M | re.S)
    for name, (sim, some, of) in zip(tests, blocks):
        assert name.startswith(sim), (name, sim)
        found[f"long {name}"], found[f"long {name} of"] = some, of

    found["exact limit"] = f"{100 * (1 - 0.025 ** (1 / 200)):.1f}"

    # the real bug fixes
    text = (ROOT / "real_bugs/report.txt").read_text()
    parts = dict(re.findall(r"== (\w+), (\d+) entries", text))
    found["real entries"] = sum(map(int, parts.values()))
    named, counted, of = [], [], {}
    for block in text.split("\n== ")[1:]:
        name = block.split(",")[0].lower()
        m = re.findall(r"four types: (\d+) of (\d+) that name the mistake \((\d+)%\), of (\d+) that count \((\d+)%\)", block)
        if m:
            found[f"real {name} entries"] = parts[block.split(",")[0]]
            for key, i in (("counted", 3), ("named", 1), ("four", 0), ("share named", 2), ("share counted", 4)):
                a, b = m[0][i], m[1][i]
                found[f"real {name} {key}"] = a if a == b else f"{a} and {b}"
            named += [int(x[2]) for x in m]
            counted += [int(x[4]) for x in m]
            of |= {int(x[i]): f"{x[0]} of {x[n]} in {block.split(',')[0]}" for x in m for n, i in ((1, 2), (3, 4))}
    found["real low"], found["real high"] = min(named + counted), max(named + counted)
    found["real low, of"], found["real high, of"] = of[found["real low"]], of[found["real high"]]
    assert found["real low"] in counted and found["real high"] in named, "the slides say which of the two each one is"
    whole = text.split("how often they agree")[1]
    for key, line in (("rounds", "both rounds, counts or not"), ("rounds kind", "both rounds, kind of mistake where both count it"),
                      ("author", "author and round 1, counts or not"), ("author kind", "author and round 1, kind of mistake where both count it"),
                      ("author less", "without the rows the author knew an AI answer to, counts or not")):
        same = {m for m in re.findall(re.escape(line) + r": (\d+) of (\d+) \((\d+)%\), kappa ([\d.]+)", whole)}
        assert len(same) == 1, (line, same)  # the author agrees equally often with both rounds
        a, n, share, kappa = same.pop()
        found[f"real {key}"], found[f"real {key} share"], found[f"real {key} kappa"] = f"{a} of {n}", share, kappa
    found["real sorted by author"] = len((ROOT / "real_bugs/author_50_answers.csv").read_text().splitlines())
    write(HERE / "made", "facts")


# {low} and {high}: the smallest and the largest of the numbers. {where}: the simulators and kinds of data that decide the outcome
SENTENCES = {
    "P1": ("When tuned again, {low} to {high}\\% of correct fixes look worse", "every range lies above 5\\%", "in {where} the whole range lies below 5\\%", "in {where} the range includes 5\\%"),
    "P2": ("Tuning again brings the share down to {low} to {high} of its size with the same settings", "every range lies below one half", "in {where} the whole range lies above one half", "in {where} the range includes one half"),
    "P3": ("The share for one place minus the share for varied data is {low} to {high} points", "every range lies between $-$5 and 5", "in {where} the whole range lies outside $-$5 to 5", "in {where} the range reaches beyond 5 points"),
    "P4": ("On data from one place, {low} to {high}\\% of loops end with a blocked fix", "every range lies above 25\\%", "in {where} the whole range lies below 25\\%", "in {where} the range includes 25\\%"),
    "P5": ("With no other bug in, the share on measured data minus the share on synthetic data with noise is {low} to {high} points", "every range lies above zero", "in {where} the whole range lies below zero", "in {where} the range includes zero"),
    "P6": ("On unseen data, {low} to {high}\\% of loops end more than 5\\% worse than the bug-free version", "every range lies below one third", "in {where} the whole range lies above one third", "in {where} the range includes one third"),
    "P7": ("When tuned again, the share of fixes that look better rises by {low} to {high} points more than the share of wrong changes that look better", "every range lies above zero", "in {where} the whole range lies below zero", "in {where} the range includes zero"),
}
OUTCOMES = {"holds": ("holds", 1), "fails": ("does not hold", 2), "unsettled": ("is unsettled", 3)}
BACK = "rise in wrong changes minus rise in fixes"
NUMBER = {"P1": ("looks worse, re-tuned", 100), "P2": ("re-tuned over straight away", 1), "P3": ("one minus varied, looks worse, re-tuned", 100), "P4": ("loop ends with a blocked fix", 100),
          "P5": ("one bug left, real minus noisy", 100), "P6": ("loop ends over 5% worse, unseen data", 100), "P7": (BACK, -100)}


def show(v, scale=100, digits=None):
    """whole numbers from 1 up, one digit below, two for a ratio"""
    v *= scale
    digits = digits if digits is not None else 2 if scale == 1 else 0 if abs(v) >= 0.95 else 1
    s = f"{v:.{digits}f}" if v else "0"
    return s.replace("-", "$-$") if float(s) else s.replace("-", "")


def listed(names):
    names = list(names)
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]


def where(parts, outcome):
    """'racing varied fails, solar one fails, solar varied fails' becomes 'racing (varied data) and solar'"""
    some = {}
    for part, what in parts.items():
        sim, _, kind = part.partition(" ")
        if what == outcome:
            some.setdefault(sim, []).append(kind)
    return listed(s if len(k) == 2 or k == [""] else f"{s} ({KINDS[k[0]]})" for s, k in some.items())


def sentence(p, whole, parts, low, high):
    words, i = OUTCOMES[whole]
    first = SENTENCES[p][0].format(low=low, high=high)
    return f"{first}, and {SENTENCES[p][i].format(where=where(parts, whole))}, so {p} {words}."


def scaled(name):
    """scale and digits for the text"""
    if name == "loop, bugs left":
        return 1, 1
    if name == "re-tuned over straight away":
        return 1, 2
    return 100, 1 if "one minus varied" in name else None


def to(values, scale=100, digits=None):
    return f"{show(min(values), scale, digits)} to {show(max(values), scale, digits)}"


def in_words(values, form="one in {}"):
    """the smallest and the largest as words"""
    low, high = min(values), max(values)
    return " to ".join(form.format(WORDS[n]) for n in ([low] if low == high else [low, high]))


def results(run, folder):
    table = {(r["simulator"], r["data"], r["number"]): [float(r[c]) for c in ("value", "low", "high")] for r in rows(f"runs/{run}_numbers.csv")}
    for (sim, kind, name), (value, low, high) in table.items():
        scale, digits = scaled(name)
        key = f"{sim}/{kind}/{name}".replace("%", " percent")
        found[key] = show(value, scale, digits)
        found[key + "/range"] = f"[{show(low, scale, digits)}, {show(high, scale, digits)}]"
        found[key + "/low"] = show(low, scale, digits)
        if name.startswith("one minus varied"):  # the other way round as well, so that the text needs no minus signs
            key = key.replace("one minus varied", "varied minus one")
            found[key], found[key + "/range"] = show(-value, scale, digits), f"[{show(-high, scale, digits)}, {show(-low, scale, digits)}]"
    # the smallest and the largest of the three simulators, never their mean
    for name in dict.fromkeys(n for _, _, n in table):
        scale, digits = scaled(name)
        for label, kinds in (("one", ["one"]), ("varied", ["varied"]), ("all", ["one", "varied"]), ("both", ["both"])):
            some = [table[s, k, name][0] for s in SIMS for k in kinds if (s, k, name) in table]
            if len(some) == len(SIMS) * len(kinds):
                found[f"{label}/{name}".replace("%", " percent")] = to(some, scale, digits)

    text = (ROOT / f"runs/{run}_results.txt").read_text()
    outcomes = {}
    for p, whole, parts in re.findall(r"^(P\d) .*: (holds|fails|unsettled) \((.*)\)$", text, re.M):
        parts = dict(x.rsplit(" ", 1) for x in parts.split(", "))
        name, scale = NUMBER[p]
        kinds = ["both"] if p == "P3" else ["one"] if p == "P4" else ["one", "varied"]
        some = [table[s, k, name][0] * (1 if scale > 0 else -1) for s in SIMS for k in kinds]
        digits = scaled(name)[1]
        found[p] = sentence(p, whole, parts, show(min(some), abs(scale), digits), show(max(some), abs(scale), digits))
        outcomes[p] = whole
    assert set(outcomes) == set(SENTENCES), outcomes
    for whole, (words, _) in OUTCOMES.items():
        some = [p for p in outcomes if outcomes[p] == whole]
        found[f"predictions {whole}"] = listed(some) if some else "none"
        found[f"number of predictions {whole}"] = WORDS[len(some)]

    # how many sets were drawn, how well the simulators still fit with all five bugs in, and the computing time
    sets = 12 if run == "trial" else 200
    for sim in SIMS:
        whole = ROOT / f"runs/raw/{run}_{sim}.jsonl.xz"
        seen, seconds = {}, {}
        for path in [whole] if whole.exists() else sorted((ROOT / "runs/raw/parts").glob(f"{run}_{sim}.*.jsonl.xz")):
            for l in lzma.open(path, "rt"):
                d = json.loads(l)
                if "set" in d:
                    seen[d["set"]] = d
                    seconds[d["set"]] = d.get("seconds", 0)
        counting = [s for s in sorted(seen) if seen[s]["counts"]][:sets]
        found[f"{sim}/drawn"] = sum(s <= counting[-1] for s in seen)
        found[f"{sim}/counting"] = show(sets / found[f"{sim}/drawn"])
        for i, kind in enumerate(KINDS):
            found[f"{sim}/{kind}/explained"] = show(median(seen[s]["explained"][i] for s in counting))
        found[f"{sim}/hours"] = f"{sum(seconds.values()) / 3600:.0f}"
        found["hours"] = found.get("hours", 0) + sum(seconds.values()) / 3600
    found["hours"] = f"{found['hours']:.0f}"
    used = lambda paths: sum(json.loads(l).get("seconds", 0) for p in paths for l in lzma.open(p, "rt")) / 3600
    raw = ROOT / "runs/raw"
    # both lines of a set (one place, varied data) hold the time of the whole set, so each set counts once
    once = lambda paths: sum({(p, d.get("set")): d.get("seconds", 0) for p in paths for d in map(json.loads, lzma.open(p, "rt"))}.values()) / 3600
    found["trial hours"] = WORDS[round(once(p for p in sorted(raw.glob("trial_*.jsonl.xz")) if "settings" not in p.name))]
    found["rerun hours"] = f"{used(p for change in RERUNS for p in sorted((raw / 'parts').glob(f'{run}_{change}_*.jsonl.xz')) if 'settings' not in p.name):.0f}"

    # worked out from the raw tables: loops that fix all five bugs, sets in which no fix looks worse, pairs of equations
    sys.path.insert(0, str(ROOT / "figures"))
    import common
    fixed, none, pairs = [], [], []
    for sim in SIMS:
        data = common.tables(run, sim)
        for kind in KINDS:
            fixed.append(sum(common.loop_ends(d)[0] for d in data[kind]) / sets)
            none.append(sum(common.share_worse(d) == 0 for d in data[kind]))
        some = [(hide / of, n) for hide, _, of, n in common.pairs(data).values() if n >= common.fewest(run)]
        pairs.append((*max(some), len(some), sum(x for x, _ in some) / len(some)))
        if sim == common.SHOWN[0]:
            found["one set worse"], found["one set ties"] = (lambda d, n: (round(80 * common.share_worse(d)), WORDS[n]))(*common.typical(data[common.SHOWN[1]]))
    found["all/loop fixes all five"] = to(fixed)
    found["all/sets without a fix that looks worse"] = f"{min(none)} to {max(none)}"
    strongest, drawn, many, average = zip(*pairs)
    found["strongest pairs"], found["average pairs"] = to(strongest), to(average)
    found["strongest pairs drawn"] = in_words(drawn, "{}").replace(" to ", " or " if max(drawn) - min(drawn) == 1 else " to ")
    found["pairs compared"] = f"{min(many)} to {max(many)}"
    # the river bug whose result hangs on the last digits
    river = {d["set"]: d for d in common.lines(run, "rivers") if "W18-S3" in d.get("bugs", "").split()}
    found["W18-S3 counting"], found["W18-S3 early"] = (WORDS[n] if (n := sum(map(f, river.values()))) else "none" for f in (lambda d: d["counts"], lambda d: d["set"] < (sets if run == "trial" else 100)))

    six = [(s, k) for s in SIMS for k in KINDS]
    for s in SIMS:
        if (s, "varied", "shared: looks worse, re-tuned") in table:  # rivers cannot share settings
            found[f"{s}/both/shared: one minus varied, looks worse, re-tuned"] = show(table[s, "one", "shared: looks worse, re-tuned"][0] - table[s, "varied", "shared: looks worse, re-tuned"][0], 100, 1)
    of = lambda name: [table[s, k, name][0] for s, k in six]
    over = lambda a, b: [x / y for x, y in zip(of(a), of(b))]
    found["times rarer"] = in_words([round(x) for x in over("looks worse, straight away", "looks worse, re-tuned")], "{}")
    found["times never tuned"] = in_words([round(x) for x in over("looks worse, straight away", "looks worse, never tuned")], "{}")
    found["one in"] = " to ".join(f"one in {WORDS[round(1 / x)]}" for x in (min(of("looks worse, re-tuned")), max(of("looks worse, re-tuned"))))
    visible = of("looks worse among visible fixes, re-tuned")
    found["one in, visible"] = " to ".join(f"one in {WORDS[round(1 / x)]}" for x in (min(visible), max(visible)))
    found["noisy over measured"] = to(over("noisy: looks worse, re-tuned", "looks worse, re-tuned"))
    kinds = ("wrong sign", "missing term", "wrong number", "unit mix-up")
    by_kind = [table[s, k, f"looks worse, re-tuned, {t}"] for s, k in six for t in kinds]
    found["all/by mistake"] = to([v[0] for v in by_kind])
    if run == "main":  # what the text says in words
        assert min(v[1] for v in by_kind) > 0.05 and min(of("of those that look worse, re-tuned, the other bugs minus own flaws")) > 0
        assert min(of("looks worse, straight away")) > 0.5
        assert min(table[s, "one", "loop ends with a fix that looks worse"][1] for s in SIMS) > 0.25
    # the four mistakes weighted as often as they are among the real bugs, both rounds together
    real = Counter(r[c] for r in rows("real_bugs/answers.csv") for c in ("round 1", "round 2"))
    weighted = [sum(real[t] * table[s, k, f"looks worse, re-tuned, {t}"][0] for t in kinds) / sum(real[t] for t in kinds) for s, k in six]
    found["all/weighted like the real bugs"] = to(weighted)
    found["weighted like the real bugs, most"] = show(max(abs(a - b) for a, b in zip(weighted, of("looks worse, re-tuned"))))

    # the attempts to break the result
    robust = {}
    for r in rows(f"runs/{run}_robust.csv"):
        robust.setdefault((r["change"], r["judged"]), {})[r["simulator"], r["data"]] = [float(r[c]) for c in ("value", "low", "high")]
    again = {change: v for (change, judged), v in robust.items() if judged == "re-tuned"}
    for cut in ("0.1", "5"):
        found[f"cutoff {cut}"] = to([v[0] for v in again[f"cutoff {cut}%"].values()])
    if len(again.get("three tuned settings", ())) == 2:  # racing with nothing, three and all five settings tuned
        found["racing/never tuned"], found["racing/five"] = (to([table["racing", k, f"looks worse, {w}"][0] for k in KINDS]) for w in ("never tuned", "re-tuned"))
        found["racing/three"] = to([v[0] for v in again["three tuned settings"].values()])
    found["left out"] = to([v[0] for change, some in again.items() if change.startswith("without ") for v in some.values()])
    if all(len(again.get(change, ())) == n for change, n in RERUNS.values()):
        found["reruns"] = "yes"
        for key, (change, n) in RERUNS.items():
            some = [v[0] for v in again[change].values()]
            found[f"rerun {key}"] = to(some) if n == 6 else " and ".join(show(v) for v in some)
        most = max(abs(v[0]) for v in again["search ten times as long, minus the main results"].values())
        found["rerun long, change"], found["rerun long, short"] = ("gives the same shares", "same shares") if most < 1e-6 else (f"changes them by at most {show(most, 100, 1)} points", f"at most {show(most, 100, 1)} points apart")
    # everything but the 20 sets of the long search, whose ranges are wide because there are so few
    whole = [(v[1], change, *case) for change, some in again.items() if "minus" not in change and "ten times" not in change for case, v in some.items()]
    found["lowest limit of all attempts"] = show(min(whole)[0], 100, 1)
    print("lowest lower limit of all attempts:", min(whole))
    if run == "main":
        assert min(whole)[0] > 0.05, "the text says that every range lies above 5%"
    write(folder, "results")


if __name__ == "__main__":
    if sys.argv[1] == "facts":
        facts()
    else:
        results(sys.argv[1], Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / "made")
