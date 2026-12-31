"""Write the tables of the paper as LaTeX from the finished tables: python tables.py trial|main [folder]

Every share and range comes from ../runs/<run>_numbers.csv, every outcome of a prediction from ../runs/<run>_results.txt.
No number is typed in here apart from the few facts about the simulators in SETUP. Needs booktabs, longtable and array.
"""
import csv, json, lzma, re, sys
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
RUN = sys.argv[1]
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / RUN
OUT.mkdir(parents=True, exist_ok=True)
SETS = 12 if RUN == "trial" else 200
SIMS, KINDS = ("racing", "rivers", "solar"), {"one": "one place", "varied": "varied"}

rows = list(csv.DictReader(open(HERE.parent / f"runs/{RUN}_numbers.csv")))
numbers = {(r["simulator"], r["data"], r["number"]): [float(r[c]) for c in ("value", "low", "high")] for r in rows}

# from 05-simulators.md
SETUP = {
    "racing": ("point-mass lap", "car speed every 10\\,m", 5),
    "rivers": ("GR4J, daily", "root of daily flow", 4),
    "solar": ("PVWatts chain, half-hourly", "daily energy", 4),
}
UNIT = {"racing": "one car's lap", "rivers": "one river year", "solar": "one system year"}


def table(name, columns, head, body):
    text = [f"% written by tables.py from the {RUN} run"] + ["% trial run, not a result"] * (RUN == "trial")
    first, rest = columns[0], columns[1:]
    text += [f"\\begin{{tabular*}}{{\\linewidth}}{{@{{}}{first}@{{\\extracolsep{{\\fill}}}}{rest}@{{}}}}", "\\toprule", *head, "\\midrule", *body, "\\bottomrule", "\\end{tabular*}"]
    (OUT / f"{name}.tex").write_text("\n".join(text) + "\n")


def cell(sim, kind, name, scale=100, digits=1):
    value, low, high = (scale * v for v in numbers[sim, kind, name])
    show = lambda v: f"{v:.{digits}f}".replace("-", "$-$") if round(v, digits) else f"{0:.{digits}f}"
    return f"{show(value)} {{\\scriptsize [{show(low)}, {show(high)}]}}"


def drawn(sim):
    """how many bug sets were drawn to reach the wanted number, the share explained with all five bugs in, by kind of data"""
    seen, whole = {}, HERE.parent / f"runs/raw/{RUN}_{sim}.jsonl.xz"
    for p in [whole] if whole.exists() else sorted((HERE.parent / "runs/raw/parts").glob(f"{RUN}_{sim}.*.jsonl.xz")):
        for l in lzma.open(p, "rt"):
            d = json.loads(l)
            if "set" in d:
                seen[d["set"]] = d
    counting = [s for s in sorted(seen) if seen[s]["counts"]][:SETS]
    if len(counting) < SETS:
        sys.exit(f"{sim} has {len(counting)} of {SETS} sets")
    tried = sum(s <= counting[-1] for s in seen)
    return tried, [median(seen[s]["explained"][k] for s in counting) for k in (0, 1)]


gone = {r["bug"] for r in csv.DictReader(open(HERE.parent / "bugs/dropped.csv"))}
bugs = {s: [r for r in csv.DictReader(open(HERE.parent / "bugs/bugs.csv")) if r["simulator"] == s and r["bug"] not in gone] for s in SIMS}
sets = {s: drawn(s) for s in SIMS}
line = lambda name, f: f"{name} & " + " & ".join(str(f(s)) for s in SIMS) + " \\\\"
table("setup", "llll", [" & Racing & Rivers & Solar \\\\"], [
    line("Model", lambda s: SETUP[s][0]),
    line("Compared with data", lambda s: SETUP[s][1]),
    line("Tuned settings", lambda s: SETUP[s][2]),
    line("One of the 8 units", lambda s: UNIT[s]),
    line("Possible bugs (equation places)", lambda s: f"{len(bugs[s])} ({len({b['place'] for b in bugs[s]})})"),
    line("Bug sets drawn, counted", lambda s: f"{sets[s][0]}, {SETS}"),
    line("Variance explained with five bugs", lambda s: "{:.0f}\\%, {:.0f}\\%".format(*(100 * v for v in sets[s][1]))),
])

WHAT = (
    ("Looks worse, same settings", "looks worse, straight away"),
    ("Looks worse, tuned again", "looks worse, re-tuned"),
    ("\\quad on made-up data, no other flaw", "clean: looks worse, re-tuned"),
    ("\\quad on made-up data with noise", "noisy: looks worse, re-tuned"),
    ("Loop ends with a blocked fix", "loop ends with a blocked fix"),
    ("Loop ends over 5\\% worse, unseen data", "loop ends over 5% worse, unseen data"),
    ("Wrong change looks better, same settings", "wrong change looks better, straight away"),
    ("Wrong change looks better, tuned again", "wrong change looks better, re-tuned"),
)
body = []
for kind, title in (("one", "Data from one place"), ("varied", "Varied data")):
    body += ["\\addlinespace"] * bool(body) + [f"\\multicolumn{{4}}{{@{{}}l}}{{\\emph{{{title}}}}} \\\\"]
    body += [line(label, lambda s: cell(s, kind, name)) for label, name in WHAT]
table("main_numbers", "llll", ["Share, \\% & Racing & Rivers & Solar \\\\"], body)

# the predictions: number, what it means, the kinds of data it is about
MEANS = (
    ("P1", "Tuned again, over 5\\% of correct fixes look worse", "looks worse, re-tuned", 100),
    ("P2", "Tuning again cuts the share by half or more (ratio under 0.5)", "re-tuned over straight away", 1),
    ("P3", "One place and varied data differ by under 5 points", "one minus varied, looks worse, re-tuned", 100),
    ("P4", "Over 25\\% of loops end with a blocked fix, one place", "loop ends with a blocked fix", 100),
    ("P5", "One bug left: more often on real than on noisy made-up data", "one bug left, real minus noisy", 100),
    ("P6", "Under a third of loops end over 5\\% worse on unseen data", "loop ends over 5% worse, unseen data", 100),
    ("P7", "Tuning again lets through more fixes than wrong changes", "rise in wrong changes minus rise in fixes", 100),
)
said = {}
for l in (HERE.parent / f"runs/{RUN}_results.txt").read_text().splitlines():
    m = re.match(r"(P\d) .*: (holds|fails|unsettled) \((.*)\)$", l)
    if m:
        said[m[1]] = (m[2], dict(p.rsplit(" ", 1) for p in m[3].split(", ")))
body = []
for p, words, name, scale in MEANS:
    whole, parts = said[p]
    digits = 2 if scale == 1 else 1
    for i, kind in enumerate(("one", "varied") if "racing varied" in parts else ("one",)):
        key = (lambda s: f"{s} {kind}") if "racing varied" in parts else (lambda s: s)
        data = "both" if p == "P3" else kind
        mark = lambda s: {"holds": "", "fails": "$^{\\times}$", "unsettled": "$^{?}$"}[parts[key(s)]]
        first = f"{p} & \\multicolumn{{4}}{{l}}{{{words}}} & {whole} \\\\" if i == 0 else None
        where = {"both": "one minus varied"}.get(data, KINDS[kind])
        body += [first] * (first is not None) + [f" & {where} & " + " & ".join(cell(s, data, name, scale, digits) + mark(s) for s in SIMS) + " & \\\\"]
    body.append("\\addlinespace")
table("predictions", "llllll", [" & & Racing & Rivers & Solar & Outcome \\\\"], body[:-1])

# everything, for the appendix
names = []
for r in rows:
    if r["number"] not in names and r["data"] != "both":
        names.append(r["number"])
tex = lambda s: s.replace("%", "\\%")
for kind in KINDS:
    text = [f"% written by tables.py from the {RUN} run", "\\begin{longtable}{@{}>{\\raggedright}p{0.40\\textwidth}lll@{}}", "\\toprule", " & Racing & Rivers & Solar \\\\",
            "\\midrule", "\\endhead", "\\bottomrule", "\\endfoot"]
    for n in names:
        plain = n in ("loop, bugs left", "re-tuned over straight away")
        cells = [cell(s, kind, n, 1 if plain else 100, 2 if plain else 1) if (s, kind, n) in numbers else "--" for s in SIMS]
        text.append(f"{tex(n[0].upper() + n[1:])} & " + " & ".join(cells) + " \\\\")
    (OUT / f"all_numbers_{kind}.tex").write_text("\n".join(text + ["\\end{longtable}"]) + "\n")
print("tables written to", OUT)
