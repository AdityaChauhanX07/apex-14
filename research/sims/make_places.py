"""Turn bugs/bugs.csv into Rust: one function for each place, number 0 is the right equation, 1, 2, ... its bugs.

Writes src/places.rs. The equations are translated as they stand. Everything around them (loops, limits that stop a store
from going below zero, what counts as a failed run) is written by hand in src/racing.rs, src/rivers.rs and src/solar.rs.

Four kinds of place are cut a little, because the original code puts a guard in the middle of the equation:
  R05            top and bottom of the fraction are returned, a bottom of zero or less means "no speed limit here"
  R09, R13       what is under the square root is returned, it is kept above 0.1**2
  P02, P14       only the last of the two results is needed outside
"""
import ast
import csv
from collections import Counter
from pathlib import Path

# what depends on the settings is worked out for eight settings at once (type V), the rest is one plain number
EIGHT = {"racing": "Cl Cd Fe Fb mu v Fl Fg Fy Fx Fd a", "rivers": "x1 x2 x3 S Ps Es Pc Pr R Q9 Q1 F Qr Qd", "solar": "P0 gamma Tn Pa Tc Pd eta Pg z"}

HERE = Path(__file__).parent
ROOTS = {0.125: "{0}.sqrt().sqrt().sqrt()", 0.25: "{0}.sqrt().sqrt()", 0.5: "{0}.sqrt()", 1.25: "({0} * {0}.sqrt().sqrt())",
         1.75: "({0} * {0}.sqrt() * {0}.sqrt().sqrt())", 2.5: "({0} * {0} * {0}.sqrt())", 3.5: "({0} * {0} * {0} * {0}.sqrt())"}
CONSTANTS = {"pi", "rho", "A", "g", "Crr", "m"}


def number(node):
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return -number(node.operand)
    return float(node.value)


def rust(n, known, eight):
    """text of an expression, and whether it is eight numbers or one"""
    if ast.dump(n) in known:
        return known[ast.dump(n)]
    r = lambda x: rust(x, known, eight)
    if isinstance(n, ast.Constant):
        return f"{float(n.value)!r}f64", False
    if isinstance(n, ast.Name):
        return n.id, n.id in eight
    if isinstance(n, ast.UnaryOp):
        x, wide = r(n.operand)
        return f"(-{x})", wide
    if isinstance(n, ast.IfExp):
        t = n.test
        assert isinstance(t.ops[0], ast.LtE)
        parts = [r(x) for x in (t.left, t.comparators[0], n.body, n.orelse)]
        assert not any(w for _, w in parts)
        return "(if {} <= {} {{ {} }} else {{ {} }})".format(*(p for p, _ in parts)), False
    if isinstance(n, ast.Call):
        args = [r(a) for a in n.args]
        wide = any(w for _, w in args)
        text = [f"V::splat({a})" if wide and not w else a for a, w in args]
        f = {"arccos": "clamp(-1.0, 1.0).acos", "tanh": "th" if wide else "tanh"}.get(n.func.id, n.func.id)
        return f"({text[0]}).{f}({', '.join(text[1:])})", wide
    if isinstance(n.op, ast.Pow):
        p, (base, wide) = number(n.right), r(n.left)
        if p == int(p):
            assert p in (1, 2, 4, 5, 7, 8), f"power {p} is missing in Num::pw"
            return base if p == 1 else f"({base}).pw({int(p)})", wide
        root = f"{{ let b = {base}; {ROOTS[abs(p)].format('b')} }}"
        return f"(1.0 / {root})" if p < 0 else root, wide
    (a, aw), (b, bw) = r(n.left), r(n.right)
    # rivers and solar spend most of their time dividing by numbers that stay the same during a run: multiply instead
    fixed = not bw or (isinstance(n.right, ast.Name) and n.right.id in ("x1", "x3", "Pa"))
    if isinstance(n.op, ast.Div) and aw and fixed and "Cl" not in eight:
        return f"({a} * (1.0 / {b}))", True
    return f"({a} {dict(Add='+', Sub='-', Mult='*', Div='/')[type(n.op).__name__]} {b})", aw or bw


def body(place, equation, eight):
    """helper lines, then the results of one match arm"""
    lines, known, last = [], {}, []
    parts = [p.split("=", 1) for p in equation.replace("<=", "≤").split(";")]
    for name, right in parts:
        tree = ast.parse(right.strip().replace("≤", "<="), mode="eval").body
        seen = Counter(ast.dump(c) for c in ast.walk(tree) if isinstance(c, ast.Call) and c.func.id == "tanh")
        for c in ast.walk(tree):  # tanh is slow, work it out once
            if ast.dump(c) in seen and seen[ast.dump(c)] > 1 and ast.dump(c) not in known:
                x, wide = rust(c, {}, eight)
                lines.append(f"let h = {x};")
                known[ast.dump(c)] = "h", wide
        if place == "R05":
            last += [rust(tree.args[0].left, known, eight), rust(tree.args[0].right, known, eight)]
        elif place in ("R09", "R13"):
            last.append(rust(tree.args[0], known, eight))
        elif place in ("P02", "P14") and name.strip() in ("B", "z"):
            lines.append(f"let {name.strip()} = {rust(tree, known, eight)[0]};")
        else:
            last.append(rust(tree, known, eight))
    return lines, last


def main():
    places = {}
    for row in csv.DictReader(open(HERE.parent / "bugs" / "bugs.csv")):
        places.setdefault((row["simulator"], row["place"]), [("right", row["right"])]).append((row["bug"], row["wrong"]))
    out = ["//! Written by make_places.py from bugs/bugs.csv. Do not edit by hand.", "#![allow(non_snake_case, unused_variables, unused_parens, unused_braces, clippy::all)]",
           "use crate::racing::constants::*;", "use crate::{Num, V};", "use std::f64::consts::PI as pi;", ""]
    for sim in ("racing", "rivers", "solar"):
        names = [p for s, p in places if s == sim]
        out.append(f"pub const {sim.upper()}: [(&str, &[&str]); {len(names)}] = [")
        out += [f'    ("{p}", &[{", ".join(chr(34) + b + chr(34) for b, _ in places[sim, p][1:])}]),' for p in names] + ["];"]
    for (sim, place), bugs in places.items():
        inside = {t.split("=")[0].strip() for t in bugs[0][1].replace("<=", "").split(";")[:-1]} if place in ("P02", "P14") else set()
        args = []
        for part in bugs[0][1].replace("<=", "≤").split(";"):
            for n in ast.walk(ast.parse(part.split("=", 1)[1].strip().replace("≤", "<="), mode="eval")):
                if isinstance(n, ast.Name) and n.id not in CONSTANTS | inside | {"sin", "cos", "tan", "tanh", "sqrt", "min", "max", "arccos"} and n.id not in args:
                    args.append(n.id)
        eight = set(EIGHT[sim].split())
        arms = [body(place, e, eight) for _, e in bugs]
        # a bug can remove the only setting from an equation, its plain number is then copied eight times
        kinds = [any(last[i][1] for _, last in arms) for i in range(len(arms[0][1]))]
        texts = []
        for lines, last in arms:
            t = [x if wide or not k else f"V::splat({x})" for (x, wide), k in zip(last, kinds)]
            texts.append(" ".join(lines + [t[0] if len(t) == 1 else f"({', '.join(t)})"]))
        kind = ", ".join("V" if k else "f64" for k in kinds)
        kind = kind if len(kinds) == 1 else f"({kind})"
        out += ["", f"/// {bugs[0][1]}", "#[inline(always)]", f"pub fn {place}(bug: u8, {', '.join(f'{a}: ' + ('V' if a in eight else 'f64') for a in sorted(args))}) -> {kind} {{", "    match bug {"]
        out += [f"        {k} => {{ {text} }} // {name}" for k, ((name, _), text) in enumerate(zip(bugs, texts))]
        out += ['        _ => unreachable!(),', "    }", "}"]
    (HERE / "src" / "places.rs").write_text("\n".join(out) + "\n")
    print(sum(len(b) - 1 for b in places.values()), "bugs in", len(places), "places")


if __name__ == "__main__":
    main()
