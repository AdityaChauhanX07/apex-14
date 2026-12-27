"""Turn the marked equations into the bug list, by rule.

For every equation:
  sign      each plus or minus sign is flipped, one at a time
  missing   each added or subtracted term is left out, and each side of a limit, one at a time
  number    each fixed number, powers included, is doubled and halved
  unit      each quantity with a unit that is easy to mix up is used in the other unit

Two bugs in one equation that always give the same answer count once: the first is kept.
Writes bugs.csv (for the programs) and list.md (to read). Needs only python.
"""
import csv
import math
import random
import re
from collections import Counter
from pathlib import Path

HERE = Path(__file__).parent
OPEN, CLOSE = "[<{", "]>}"
UNITS = {  # kind: (what goes wrong, how)
    "speed": ("km/h taken for m/s", "(3.6*{})"),
    "length": ("feet taken for metres", "(3.281*{})"),
    "curvature": ("per foot taken for per metre", "({}/3.281)"),
    "mass": ("pounds taken for kilograms", "(2.205*{})"),
    "temperature": ("fahrenheit taken for celsius", "(1.8*{}+32)"),
    "angle": ("degrees taken for radians", "(57.3*{})"),
    "degrees": ("radians taken for degrees", "({}/57.3)"),
    "minutes": ("hours taken for minutes", "({}/60)"),
    "depth": ("inches taken for millimetres", "({}/25.4)"),
    "energy": ("kilowatt hours taken for megajoules", "({}/3.6)"),
    "sunlight": ("kJ an hour taken for watts", "(3.6*{})"),
}
# Bugs a tuned setting can cancel completely, worked out by hand from the equations. Checked again on simulated data.
ABSORBED = {
    "R02": ("drag", {"number:0.5*rho*A", "unit:v"}),
    "P12": ("running temperature", {"number:20", "missing:- 20", "number:9.5/800", "unit:G"}),
    "P13": ("panel power and heat loss", {"number:1000", "unit:G", "number:25", "missing:- 25", "sign:- 25", "unit:Tc"}),
    "P16": ("panel power and inverter limit", {"number:0.5"}),
}


def parse(text, i=0, stop=None):
    """marked text to a tree: plain strings and (mark, children) pairs"""
    out, plain = [], ""
    while i < len(text):
        c = text[i]
        if c == stop:
            break
        if c in OPEN and not (c == "<" and text[i + 1] in " ="):  # "<" can also mean "smaller than"
            if plain:
                out.append(plain)
                plain = ""
            kids, i = parse(text, i + 1, CLOSE[OPEN.index(c)])
            out.append((c, kids))
        else:
            plain += c
        i += 1
    if plain:
        out.append(plain)
    return out, i


def show(tree, change=None, at=()):
    """tree back to an ordinary equation, with one change made on the way"""
    s = ""
    for k, node in enumerate(tree):
        here = at + (k,)
        if isinstance(node, str):
            s += node
            continue
        mark, kids = node
        body = show(kids, change, here)
        what = change[1] if change and change[0] == here else None
        if mark == "[":
            sign, rest = body[0], body[1:]
            s += "" if what == "missing" or (what == "sign" and not rest) else ({"+": "-", "-": "+"}[sign] if what == "sign" else sign) + rest
        elif mark == "<":
            s += scaled(body, what)
        else:
            name, kind = body.split(":")
            s += UNITS[kind][1].format(name) if change and change[0] == ("unit", name, kind) else name
    return re.sub(r" +(?=[ );])", "", s).strip()


def scaled(number, how):
    """2 doubled is 4, but 0.5*rho*A doubled stays readable as (2*0.5*rho*A)"""
    if how not in ("double", "halve"):
        return number
    if re.fullmatch(r"[\d.]+", number):
        return f"{float(number) * (2 if how == 'double' else 0.5):.10g}"
    return f"(2*{number})" if how == "double" else f"({number}/2)"


def marks(tree, at=()):
    for k, node in enumerate(tree):
        if not isinstance(node, str):
            yield at + (k,), node
            yield from marks(node[1], at + (k,))


def limits(text):
    """min(a, b) without a and without b"""
    m = re.search(r"min\((\w+(?:\*\w+)?), (\w+)\)", text)
    return [(m[1], text.replace(m[0], m[2])), (m[2], text.replace(m[0], m[1]))] if m else []


def mutate(marked):
    """every bug of one equation: type, what was touched, words, buggy equation"""
    tree, _ = parse(marked)
    for at, (mark, kids) in marks(tree):
        body = show(kids)
        if mark == "[":
            yield "sign", body, f"{body[0]} becomes {'-' if body[0] == '+' else '+'} in front of {body[1:].strip() or 'the expression'}", show(tree, (at, "sign"))
    for at, (mark, kids) in marks(tree):
        body = show(kids)
        if mark == "[" and body[1:].strip():
            yield "missing", body, f"{body} left out", show(tree, (at, "missing"))
    for side, text in limits(show(tree)):
        yield "missing", side, f"limit {side} left out", text
    for at, (mark, kids) in marks(tree):
        body = show(kids)
        if mark == "<":
            for how in ("double", "halve"):
                plain = re.fullmatch(r"[\d.]+", body)
                words = f"{body} becomes {scaled(body, how)}" if plain else f"{body} {how}d"
                yield "number", body, words, show(tree, (at, how))
    for q in dict.fromkeys(kids[0] for _, (mark, kids) in marks(tree) if mark == "{"):
        name, kind = q.split(":")
        yield "unit", name, f"{name}: {UNITS[kind][0]}", show(tree, (("unit", name, kind), "unit"))


def answers(equation, seeds=range(40)):
    """the numbers an equation gives for random inputs, to spot bugs that are really the same"""
    out = []
    for s in seeds:
        env = {n: getattr(math, n) for n in ("sin", "cos", "tan", "tanh", "sqrt", "pi")}
        env.update(max=max, min=min, arccos=lambda x: math.acos(max(-1, min(1, x))))
        for n in sorted(set(re.findall(r"[A-Za-z]\w*", equation)) - set(env) - {"if", "else"}):
            env[n] = random.Random(f"{s} {n}").uniform(0.1, 1.5)  # by name, so every version gets the same inputs
        for part in equation.split(";"):
            name, right = part.split("=", 1)
            try:
                env[name.strip()] = eval(right.strip(), {"__builtins__": {}}, env)
            except (ValueError, OverflowError, ZeroDivisionError):
                env[name.strip()] = math.nan
            if isinstance(env[name.strip()], complex):
                env[name.strip()] = math.nan
            out.append(env[name.strip()])
    return out


def same(a, b):
    return all((math.isnan(x) and math.isnan(y)) or math.isclose(x, y, rel_tol=1e-9, abs_tol=1e-12) for x, y in zip(a, b))


def main():
    rows, text, twins = [], [], []
    for line in (HERE / "equations.txt").read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        sim, place, what, marked, source = [x.strip() for x in line.split(" | ")]
        right = show(parse(marked)[0])
        seen, count = [("", answers(right))], Counter()
        text.append((sim, place, what, right, source, []))
        for kind, touched, words, wrong in mutate(marked):
            a = answers(wrong)
            twin = next((n for n, b in seen if same(a, b)), None)
            if twin is not None:
                twins.append((place, words, twin or "the right equation"))
                continue
            count[kind] += 1
            name = f"{place}-{kind[0].upper()}{count[kind]}"
            seen.append((name, a))
            by = ABSORBED.get(place, ("", ()))
            hidden = by[0] if f"{kind}:{touched}" in by[1] else ""
            rows.append([name, sim, place, kind, words, right, wrong, hidden])
            text[-1][5].append((name, kind, words, wrong, hidden))
    with open(HERE / "bugs.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow("bug simulator place type change right wrong cancelled_by".split())
        w.writerows(rows)
    write_list(rows, text, twins)
    return rows, twins


def write_list(rows, text, twins):
    n = Counter((r[1], r[3]) for r in rows)
    kinds = ("sign", "missing", "number", "unit")
    out = ["# The planted bugs", "", "Written by `make_bugs.py` from `equations.txt`. Do not edit by hand.", "",
           "| Simulator | Places | " + " | ".join(k.capitalize() for k in kinds) + " | All | A setting can cancel it |", "|---" * 8 + "|"]
    for sim in dict.fromkeys(r[1] for r in rows):
        places = len({r[2] for r in rows if r[1] == sim})
        out.append(f"| {sim} | {places} | " + " | ".join(str(n[sim, k]) for k in kinds) + f" | {sum(r[1] == sim for r in rows)} | {sum(r[1] == sim and r[7] != '' for r in rows)} |")
    out.append(f"| **all** | {len({r[2] for r in rows})} | " + " | ".join(str(sum(r[3] == k for r in rows)) for k in kinds) + f" | {len(rows)} | {sum(r[7] != '' for r in rows)} |")
    last = ""
    for sim, place, what, right, source, bugs in text:
        if sim != last:
            out += ["", f"## {sim.capitalize()}"]
            last = sim
        out += ["", f"### {place} {what}", "", f"`{right}`", "", f"From {source}.", "", "| Bug | Type | What changes | Equation with the bug |", "|---|---|---|---|"]
        out += [f"| {b} | {k} | {w}{f' (cancelled by tuning {h})' if h else ''} | `{e}` |" for b, k, w, e, h in bugs]
    if twins:
        out += ["", "## Left out because they equal another bug", "", "| Place | Change | Same as |", "|---|---|---|"] + [f"| {p} | {w} | {t} |" for p, w, t in twins]
    (HERE / "list.md").write_text("\n".join(out) + "\n")


if __name__ == "__main__":
    rows, twins = main()
    print(len(rows), "bugs,", len(twins), "left out as copies")
