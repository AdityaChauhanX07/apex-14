"""Keep the tables of the main runs safe while they are being made.

  python save.py main          pack the sets finished since the last time into raw/parts/, for each simulator and rerun
  python save.py main join     put data/runs/ together again from the parts, on a new machine

Parts hold the lines of the tables in the order they were made, so the program `experiment` can go on from there. The
settings of a set are saved with its tables. Prints how many sets there are and nothing about results.
"""
import json, lzma, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUN, JOIN = sys.argv[1], sys.argv[2:] == ["join"]
runs, parts = HERE.parent / "data/runs", HERE / "raw/parts"
parts.mkdir(parents=True, exist_ok=True)


def lines_of(path):
    """whole lines only, the last one can be cut off if the machine stopped"""
    out = []
    for l in path.read_text().splitlines(keepends=True) if path.exists() else []:
        try:
            json.loads(l)
        except ValueError:
            break
        if l.endswith("\n"):
            out.append(l)
    return out


def saved(name):
    return [l for p in sorted(parts.glob(f"{name}.*.jsonl.xz")) for l in lzma.open(p, "rt")]


def pack(name, lines):
    n = len(list(parts.glob(f"{name}.*.jsonl.xz")))
    with lzma.open(parts / f"{name}.{n:02d}.jsonl.xz", "wt", preset=9) as f:
        f.writelines(lines)


found = {p.name.split(".")[0] for p in (*runs.glob(f"{RUN}_*.jsonl"), *parts.glob(f"{RUN}_*.jsonl.xz"))}
for name in sorted(n for n in found if not n.endswith("_settings")):
    done = saved(name)
    if JOIN:
        if done:
            runs.mkdir(parents=True, exist_ok=True)
            for n in (name, name + "_settings"):
                assert not (runs / f"{n}.jsonl").exists(), f"{n}.jsonl is already there"
                (runs / f"{n}.jsonl").write_text("".join(saved(n)))
            print(name, "joined,", len(done), "lines")
        continue
    now = lines_of(runs / f"{name}.jsonl")
    assert now[: len(done)] == done, f"{name}: the saved parts are not the start of the table"
    new = now[len(done) :]
    if new:
        # a set that was cut off and made again is in the settings twice, the last one counts
        settings = {(d["set"], d["kind"]): l for l in lines_of(runs / f"{name}_settings.jsonl") for d in [json.loads(l)]}
        want = [(d["set"], d["kind"]) for d in map(json.loads, new) if "kind" in d]
        pack(name + "_settings", [settings[k] for k in want])
        pack(name, new)
        assert saved(name) == now
    sets = [d for d in map(json.loads, now) if d.get("kind", "one") == "one" and "set" in d]
    if sets:
        print(f"{name[len(RUN) + 1:].replace('_', ' ')}: {len(sets)} bug sets drawn, {sum(d['counts'] for d in sets)} count, {len(new)} new lines saved")
