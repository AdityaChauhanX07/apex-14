"""The two blind rounds of sorting the real bug fixes by an AI language model, and the comparison with the author's sheet.

python rounds.py make <folder>     writes the rules and the entries for both rounds, each in its own random order
python rounds.py join <folder>     puts the answers of both rounds together into answers.csv and prints their fingerprint
python rounds.py report <sheet>    opens the author's sheet, checks its fingerprint, writes author_50_answers.csv and report.txt

Each round is a chat of its own that gets one folder with rules.txt and entries_1.txt to entries_4.txt, nothing else, and writes answers.csv with
"number,answer" on 344 lines. The order of the steps is in the log of ../03-design.md: the author's sheet is only opened
once the fingerprint of answers.csv is pushed. "report" needs openpyxl.
"""
import csv, hashlib, random, sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
rows = list(csv.DictReader(open(HERE / "entries.csv")))
NOT, FOUR, OTHER, SILENT = "does not count", ("wrong sign", "missing term", "wrong number", "unit mix-up"), "another kind of mistake", "the text does not say"
ANSWERS = (NOT, *FOUR, OTHER, SILENT)
AUTHOR = "0d726a192c087a24efb7957c2a3d82e533a6da13bd189eb0cc66858cb93fab13"
ROUNDS = {"a": 1, "b": 2}
KNOWN = (2, 19, 32, 45)  # see the log of ../03-design.md
order = {r: random.Random(f"sorting round {n}, 20261231").sample(range(len(rows)), len(rows)) for r, n in ROUNDS.items()}


def make(folder):
    for r in ROUNDS:
        out = Path(folder) / f"round_{r}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "rules.txt").write_text((HERE / "rules.txt").read_text())
        lines = [f"{n} | {rows[i]['source']} {rows[i]['version']} | {rows[i]['entry']}\n" for n, i in enumerate(order[r], 1)]
        for part in range(4):
            (out / f"entries_{part + 1}.txt").write_text("".join(lines[part * 86 : (part + 1) * 86]))


def join(folder):
    got = {}
    for r in ROUNDS:
        lines = [l.split(",", 1) for l in (Path(folder) / f"round_{r}/answers.csv").read_text().splitlines()]
        assert [int(n) for n, _ in lines] == list(range(1, len(rows) + 1)) and all(a in ANSWERS for _, a in lines)
        got[r] = {i: a for i, (_, a) in zip(order[r], lines)}
    with open(HERE / "answers.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["source", "version", "number", "round 1", "round 2"])
        w.writerows([e["source"], e["version"], e["number"], got["a"][i], got["b"][i]] for i, e in enumerate(rows))
    print("sha256 of answers.csv:", hashlib.sha256((HERE / "answers.csv").read_bytes()).hexdigest())


def agreement(pairs):
    """how often both sides give the same answer, and Cohen's kappa"""
    n = len(pairs)
    if not n:
        return "no entries"
    same = sum(a == b for a, b in pairs) / n
    first, second = Counter(a for a, _ in pairs), Counter(b for _, b in pairs)
    chance = sum(first[k] * second[k] for k in first) / n**2
    return f"{sum(a == b for a, b in pairs)} of {n} ({100 * same:.0f}%), kappa " + (f"{(same - chance) / (1 - chance):.2f}" if chance < 1 else "not defined")


def compare(pairs):
    both = [(a, b) for a, b in pairs if NOT not in (a, b)]
    return (f"counts or not: {agreement([(a == NOT, b == NOT) for a, b in pairs])}", f"kind of mistake where both count it: {agreement(both)}")


def report(sheet):
    from openpyxl import load_workbook
    cells = load_workbook(sheet, data_only=True)["Entries"]
    mine = [cells.cell(y, 5).value for y in range(6, 56)]
    mark = hashlib.sha256("".join(f"{n},{a}\n" for n, a in enumerate(mine, 1)).encode()).hexdigest()
    if mark != AUTHOR:
        sys.exit(f"the sheet has another fingerprint: {mark}")
    drawn = list(csv.DictReader(open(HERE / "author_50.csv")))
    assert all(cells.cell(y, 1).value == int(d["row"]) and cells.cell(y, 3).value == d["version"] for y, d in enumerate(drawn, 6))
    with open(HERE / "author_50_answers.csv", "w", newline="") as f:
        f.writelines(f"{n},{a}\n" for n, a in enumerate(mine, 1))
    found = {(a["source"], a["version"], a["number"]): a for a in csv.DictReader(open(HERE / "answers.csv"))}
    text = ["The author's sheet has the fingerprint given before it was opened.", ""]
    for source in ("pvlib", "airGR", "VIC"):
        part = [a for a in found.values() if a["source"] == source]
        text.append(f"== {source}, {len(part)} entries")
        for r in ("round 1", "round 2"):
            c = Counter(a[r] for a in part)
            four, count = sum(c[k] for k in FOUR), len(part) - c[NOT]
            text.append(f"{r}: " + ", ".join(f"{k} {c[k]}" for k in ANSWERS))
            text.append(f"  the four types: {four} of {count - c[SILENT]} that name the mistake ({100 * four / max(count - c[SILENT], 1):.0f}%), of {count} that count ({100 * four / max(count, 1):.0f}%)")
        text += [f"both rounds, {l}" for l in compare([(a["round 1"], a["round 2"]) for a in part])] + [""]
    text.append("== All sources, how often they agree")
    text += [f"both rounds, {l}" for l in compare([(a["round 1"], a["round 2"]) for a in found.values()])]
    one = lambda a: "something else" if a in (OTHER, SILENT) else a  # the author's sheet has six answers, not seven
    for r in ("round 1", "round 2"):
        pairs = [(a, one(found[d["source"], d["version"], d["number"]][r])) for a, d in zip(mine, drawn)]
        text += [f"author and {r}, {l}" for l in compare(pairs)]
        text += [f"  without the rows the author knew an AI answer to, {l}" for l in compare([p for n, p in enumerate(pairs, 1) if n not in KNOWN])]
    (HERE / "report.txt").write_text("\n".join(text) + "\n")
    print("\n".join(text))


{"make": make, "join": join, "report": report}[sys.argv[1]](sys.argv[2])
