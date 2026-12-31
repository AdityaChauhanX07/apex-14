"""Write the tables of the paper as LaTeX from the finished tables: python tables.py trial|main [folder]

Every share and range comes from ../runs/<run>_numbers.csv, every outcome of a prediction from ../runs/<run>_results.txt.
The pairs of places are counted here from the raw tables. No number is typed in apart from the few facts about the
simulators in SETUP. Needs numpy, and in LaTeX booktabs, longtable and array.
"""
import csv, re, sys
from pathlib import Path
from statistics import median

from common import SIMS, fewest, lines, pairs, places, tables, wanted

HERE = Path(__file__).resolve().parent
RUN = sys.argv[1]
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / RUN
OUT.mkdir(parents=True, exist_ok=True)
SETS = wanted(RUN)

rows = list(csv.DictReader(open(HERE.parent / f"runs/{RUN}_numbers.csv")))
numbers = {(r["simulator"], r["data"], r["number"]): [float(r[c]) for c in ("value", "low", "high")] for r in rows}
# P7 says "more fixes than wrong changes", so the tables show it that way round
BACK, P7 = "rise in wrong changes minus rise in fixes", "rise in fixes minus rise in wrong changes"
numbers |= {(s, k, P7): [-value, -high, -low] for (s, k, n), (value, low, high) in numbers.items() if n == BACK}
CERTAIN = "clean: looks worse, re-tuned, 1 left"  # 0 by construction, so it has no range

# from 05-simulators.md
SETUP = {
    "racing": ("point-mass lap", "car speed every 10\\,m", 5),
    "rivers": ("GR4J, daily", "square root of daily flow", 4),
    "solar": ("PVWatts, half-hourly", "daily energy", 4),
}
UNIT = {"racing": "one car's lap", "rivers": "one river year", "solar": "one system year"}
HEAD = " & Racing & Rivers & Solar \\\\"


def table(name, columns, head, body, gap=""):
    text = [f"% written by tables.py from the {RUN} run"] + ["% trial run, not a result"] * (RUN == "trial")
    first, rest = columns[0], columns[1:]
    text += [f"\\begin{{tabular*}}{{\\linewidth}}{{@{{}}{first}{gap}@{{\\extracolsep{{\\fill}}}}{rest}@{{}}}}", "\\toprule", head, "\\midrule", *body, "\\bottomrule", "\\end{tabular*}"]
    (OUT / f"{name}.tex").write_text("\n".join(text) + "\n")


def cell(sim, kind, name, scale=100, digits=1):
    value, low, high = (scale * v for v in numbers[sim, kind, name])
    show = lambda v: f"{v:.{digits}f}".replace("-", "$-$") if round(v, digits) else f"{0:.{digits}f}"
    return show(value) if name == CERTAIN else f"{show(value)} {{\\scriptsize [{show(low)}, {show(high)}]}}"


def drawn(sim):
    """how many bug sets were drawn to reach the wanted number, the share explained with all five bugs in, by kind of data"""
    seen = {d["set"]: d for d in lines(RUN, sim)}
    counting = [s for s in sorted(seen) if seen[s]["counts"]][:SETS]
    if len(counting) < SETS:
        sys.exit(f"{sim} has {len(counting)} of {SETS} sets")
    return sum(s <= counting[-1] for s in seen), [median(seen[s]["explained"][k] for s in counting) for k in (0, 1)]


gone = {r["bug"] for r in csv.DictReader(open(HERE.parent / "bugs/dropped.csv"))}
bugs = {s: [r for r in csv.DictReader(open(HERE.parent / "bugs/bugs.csv")) if r["simulator"] == s and r["bug"] not in gone] for s in SIMS}
sets = {s: drawn(s) for s in SIMS}
line = lambda name, f: f"{name} & " + " & ".join(str(f(s)) for s in SIMS) + " \\\\"
table("setup", "llll", HEAD, [
    line("Model", lambda s: SETUP[s][0]),
    line("Compared with data", lambda s: SETUP[s][1]),
    line("Tuned settings", lambda s: SETUP[s][2]),
    line("One of the 8 units", lambda s: UNIT[s]),
    line("Possible bugs (equations)", lambda s: f"{len(bugs[s])} ({len({b['place'] for b in bugs[s]})})"),
    line("Bug sets drawn, counted", lambda s: f"{sets[s][0]}, {SETS}"),
    line("Variance explained, 5 bugs in", lambda s: "{:.0f}\\%, {:.0f}\\%".format(*(100 * v for v in sets[s][1]))),
])

LATER = "$^{\\dagger}$"  # added after the main results were opened
WHAT = (
    ("Looks worse, same settings", "looks worse, straight away"),
    ("Looks worse, tuned again", "looks worse, re-tuned"),
    ("\\quad synthetic data, no other flaw", "clean: looks worse, re-tuned"),
    ("\\quad synthetic data with noise", "noisy: looks worse, re-tuned"),
    ("Loop ends with a blocked fix", "loop ends with a blocked fix"),
    ("Loop ends over 5\\% worse, unseen data", "loop ends over 5% worse, unseen data"),
    ("Wrong change looks better, same settings", "wrong change looks better, straight away"),
    ("Wrong change looks better, tuned again", "wrong change looks better, re-tuned"),
    ("Wrong change looks worse, same settings" + LATER, "wrong change looks worse, straight away"),
    ("Wrong change looks worse, tuned again" + LATER, "wrong change looks worse, re-tuned"),
)
body = []
for kind, title in (("one", "Data from one place"), ("varied", "Varied data")):
    body += ["\\addlinespace"] * bool(body) + [f"\\multicolumn{{4}}{{@{{}}l}}{{\\emph{{{title}}}}} \\\\"]
    # the rows on wrong changes with varied data are in the appendix only, they say the same
    body += [line(label, lambda s: cell(s, kind, name)) for label, name in WHAT if kind == "one" or "rong change" not in label]
table("main_numbers", "llll", "Share, \\%" + HEAD, body)

# the predictions: what each means, its number, its scale
MEANS = {
    "P1": ("Tuned again, over 5\\% of correct fixes look worse", "looks worse, re-tuned", 100),
    "P2": ("Tuning again cuts the share by half or more (ratio under 0.5)", "re-tuned over straight away", 1),
    "P3": ("One place and varied data differ by under 5 points", "one minus varied, looks worse, re-tuned", 100),
    "P4": ("Over 25\\% of loops end with a blocked fix, one place", "loop ends with a blocked fix", 100),
    "P5": ("No other bug in: worse more often on measured than on noisy synthetic data", "one bug left, real minus noisy", 100),
    "P6": ("Under a third of loops end over 5\\% worse on unseen data", "loop ends over 5% worse, unseen data", 100),
    "P7": ("Tuning again lets through more fixes than wrong changes", P7, 100),
}
MARK = {"holds": "", "fails": "$^{\\times}$", "unsettled": "$^{?}$"}
said = {}
for l in (HERE.parent / f"runs/{RUN}_results.txt").read_text().splitlines():
    m = re.match(r"(P\d) .*: (holds|fails|unsettled) \((.*)\)$", l)
    if m:
        said[m[1]] = (m[2], dict(p.rsplit(" ", 1) for p in m[3].split(", ")))
body = []
for p, (words, name, scale) in MEANS.items():
    whole, parts = said[p]
    body += ["\\addlinespace"] * bool(body) + [f"{p} & \\multicolumn{{4}}{{@{{}}l}}{{{words}}} & {whole} \\\\"]
    if "racing varied" in parts:
        where = [("one", "one place", " one"), ("varied", "varied", " varied")]
    else:
        where = [("both", "one minus varied", "")] if p == "P3" else [("one", "one place", "")]
    for kind, label, key in where:
        body.append(f" & {label} & " + " & ".join(cell(s, kind, name, scale, 2 if scale == 1 else 1) + MARK[parts[s + key]] for s in SIMS) + " & \\\\")
table("predictions", "lllll", " &" + HEAD.replace("Solar", "Solar & Outcome"), body, "@{\\hspace{1em}}l")

# the pairs of places that hide each other most, by the rule in the log of ../03-design.md
body = []
for sim in SIMS:
    names = places(sim)
    found = [(hide / of, worse / of, of, n, pair) for pair, (hide, worse, of, n) in pairs(tables(RUN, sim)).items() if hide and n >= fewest(RUN)]
    for i, (hide, worse, of, n, (a, b)) in enumerate(sorted(found, key=lambda x: (-x[0], -x[2], x[4]))[:5]):
        body.append(f"{sim.capitalize() if i == 0 else ''} & {names[a]} & {names[b]} & {100 * hide:.0f} & {100 * worse:.0f} & {n} \\\\")
    body.append("\\addlinespace")
table("pairs", "lllrrr", " & & & \\multicolumn{2}{r}{Looks worse, \\%} & \\\\ \\cmidrule(lr){4-5} Simulator & Bug in & and in & synthetic & measured & Sets \\\\", body[:-1])

# the attempts to break the result: the share that looks worse when tuned again, under other choices
robust = {}
for r in csv.DictReader(open(HERE.parent / f"runs/{RUN}_robust.csv")):
    if r["judged"] == "re-tuned":
        robust.setdefault((r["simulator"], r["data"]), {})[r["change"]] = [100 * float(r[c]) for c in ("value", "low", "high")]
one = lambda v: f"{v:.1f}".replace("-", "$-$")
def changed(sim, kind, name):
    v = robust[sim, kind].get(name)
    return f"{one(v[0])} {{\\scriptsize [{one(v[1])}, {one(v[2])}]}}" if v else "--"
def turns(sim, kind, bug):
    """the smallest and the largest share with one bug, or one circuit or region, left out"""
    some = [v[0] for name, v in robust[sim, kind].items() if name.startswith("without ") and ("-" in name.split(" ", 1)[1] and name[8] in "RWP" and name[9:11].isdigit()) == bug
            and (bug or name.startswith(("without circuit", "without region")))]
    return f"{one(min(some))} to {one(max(some))}"
OTHER = [("As in the main results (cutoff 1\\%)", "as in the main results")] + [(f"Cutoff {c}\\%", f"cutoff {c}%") for c in ("0.1", "0.5", "2", "5")]
OTHER += [("Without wrong signs", "without wrong sign"), ("Without missing terms", "without missing term"), ("Without wrong numbers", "without wrong number"), ("Without unit mix-ups", "without unit mix-up")]
AGAIN = [("Mean absolute error", "mean absolute error"), ("Plain flow", "plain flow"), ("Three tuned settings", "three tuned settings"),
         ("Search ten times as long, 20 sets", "search ten times as long"), ("\\quad minus the usual search, same sets", "search ten times as long, minus the main results")]
body = []
for kind, title in (("one", "Data from one place"), ("varied", "Varied data")):
    body += ["\\addlinespace"] * bool(body) + [f"\\multicolumn{{4}}{{@{{}}l}}{{\\emph{{{title}}}}} \\\\"]
    body += [line(label, lambda s: changed(s, kind, name)) for label, name in OTHER]
    body += [line("One circuit or region left out", lambda s: turns(s, kind, False)), line("One bug left out", lambda s: turns(s, kind, True))]
    body += [line(label, lambda s: changed(s, kind, name)) for label, name in AGAIN if any(name in robust[s, kind] for s in SIMS)]
table("attempts", "llll", "Looks worse, tuned again, \\%" + HEAD, body)

# every number, for the appendix, in the words of the paper
SAY = (
    ("re-tuned over straight away", "tuned again over same settings, ratio"), ("one bug left, ", "no other bug in, "), ("2 or more bugs left", "other bugs in"),
    ("own flaws", "the simulator's own flaws"), ("real minus", "measured minus"), ("minus noisy", "minus noisy synthetic"), ("minus clean", "minus synthetic"),
    (", 2 or more left", ", other bugs in"), (", 1 left", ", no other bug in"), (", 2 left", ", 1 other bug in"),
    (", 3 left", ", 2 other bugs in"), (", 4 left", ", 3 other bugs in"), (", 5 left", ", 4 other bugs in"),
    ("straight away", "same settings"), ("re-tuned", "tuned again"), ("clean: ", "synthetic: "), ("noisy: ", "noisy synthetic: "),
    ("shared: ", "one group of settings for all 8 units: "), ("%", "\\%"),
)


def words(name):
    for a, b in SAY:
        name = name.replace(a, b)
    return name[0].upper() + name[1:]


names = [P7 if n == BACK else n for n in dict.fromkeys(r["number"] for r in rows if r["data"] != "both") if "1 fixed at once" not in n]
for kind, title in (("one", "Data from one place"), ("varied", "Varied data")):
    top = ["\\toprule", f"\\emph{{{title}}}" + HEAD, "\\midrule"]
    text = [f"% written by tables.py from the {RUN} run", "\\setlength{\\LTcapwidth}{\\linewidth}", "\\setlength{\\LTleft}{0pt}\\setlength{\\LTright}{0pt}", "\\begin{longtable}{@{\\extracolsep{\\fill}}>{\\raggedright}p{0.483\\textwidth}lll@{}}",
            f"\\caption{{\\captaball{kind}}}\\label{{tab:{kind}}} \\\\", *top, "\\endfirsthead", *top, "\\endhead", "\\bottomrule", "\\endfoot"]
    for n in names:
        plain = n in ("loop, bugs left", "re-tuned over straight away")
        cells = [cell(s, kind, n, 1 if plain else 100, 2 if plain else 1) if (s, kind, n) in numbers else "--" for s in SIMS]
        late = LATER if n == "loop ends with a fix that looks worse" or n.startswith("wrong change looks worse") or n.endswith("minus own flaws") else ""
        text.append(f"{words(n)}{late} & " + " & ".join(cells) + " \\\\")
    (OUT / f"all_numbers_{kind}.tex").write_text("\n".join(text + ["\\end{longtable}"]) + "\n")
print("tables written to", OUT)
