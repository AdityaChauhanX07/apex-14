"""Collect the bug fixes that pvlib and airGR list in their public change logs: python collect.py <folder for downloads>

Every entry under "Bug fixes" goes into entries.csv, whatever it is about. Sorting them comes later (section 9 of
../03-design.md). pvlib's logs are in its source package on PyPI, airGR's on CRAN.
"""
import csv, html, json, re, sys, tarfile, urllib.request
from pathlib import Path

HERE, TO = Path(__file__).resolve().parent, Path(sys.argv[1])
rows = []


def fetch(url, name):
    if not (TO / name).exists():
        ask = urllib.request.Request(url, headers={"User-Agent": "research script"})
        (TO / name).write_bytes(urllib.request.urlopen(ask, timeout=60).read())
    return TO / name


def pvlib():
    info = json.loads(fetch("https://pypi.org/pypi/pvlib/json", "pvlib.json").read_text())
    url = next(u["url"] for u in info["urls"] if u["url"].endswith(".tar.gz"))
    pack = tarfile.open(fetch(url, url.rsplit("/", 1)[1]))
    logs = [m for m in pack.getmembers() if "/whatsnew/" in m.name and m.isfile()]
    number = lambda m: [int(x) for x in re.findall(r"\d+", m.name.rsplit("/", 1)[1])]
    for m in sorted(logs, key=number):
        lines = pack.extractfile(m).read().decode().splitlines()
        inside, entry = False, []
        for i, l in enumerate(lines + ["", "end", "~~~"]):
            title = i + 1 < len(lines) + 3 and re.fullmatch(r"[~\-=^]{3,}", (lines + ["", "end", "~~~"])[min(i + 1, len(lines) + 2)].strip()) and l.strip()
            if title or re.match(r" ?[*-] ", l):
                if inside and entry:
                    yield Path(m.name).stem, " ".join(entry)
                entry = []
            if title:
                inside = l.strip().lower() == "bug fixes"
            elif inside and l.strip() and not re.fullmatch(r"[~\-=^]{3,}", l.strip()):
                entry.append(re.sub(r"^ ?[*-] ", "", l).strip())


def airgr():
    page = fetch("https://cran.r-project.org/web/packages/airGR/news/news.html", "airgr.html").read_text()
    version, inside = "", False
    for tag, text in re.findall(r"<(h[2-5]|li)[^>]*>(.*?)(?=<h[2-5]|<li|</ul>|</h[2-5]>)", page, re.S):
        text = html.unescape(re.sub(r"<[^>]+>", "", text))
        text = " ".join(text.split())
        if tag == "li":
            if inside:
                yield version, text
        elif "release notes" in text.lower():
            version, inside = text.split()[0], False
        else:
            inside = text.lower() == "bug fixes"


for source, entries in (("pvlib", pvlib()), ("airGR", airgr())):
    n = 0
    for version, text in entries:
        text = re.sub(r"(?::[a-z]+)+:`[!~]?([^`<]*?)`", r"\1", text)  # links to functions and issues
        n += 1
        rows.append([source, version, n, text.replace("``", "").replace("`", "")])
    print(source, n, "entries in", len({r[1] for r in rows if r[0] == source}), "versions")
with open(HERE / "entries.csv", "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["source", "version", "number", "entry"])
    w.writerows(rows)
