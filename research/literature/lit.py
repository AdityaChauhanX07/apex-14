"""Literature search helper. Every query is written to searches.csv, so the review can be repeated.

  lit.py find "words" [n]            search OpenAlex titles and abstracts
  lit.py arxiv "query" [n]           search arXiv (its own query syntax)
  lit.py show ID...                  title, year, venue, abstract (DOI or OpenAlex id)
  lit.py cites ID [words]            papers that cite ID and mention any of the words, separated with | (first 200)
  lit.py refs ID [words]             papers that ID cites
"""
import csv
import datetime
import os
import re
import sys
import time
import xml.etree.ElementTree as ET

import requests

HERE = os.path.dirname(os.path.abspath(__file__))
API = "https://api.openalex.org/works"
FIELDS = "id,doi,title,publication_year,cited_by_count,authorships,primary_location,abstract_inverted_index,referenced_works"
http = requests.Session()
http.headers["User-Agent"] = "literature-search-script/1.0"


def get(url, **params):
    for k in range(5):
        r = http.get(url, params=params, timeout=60)
        if r.status_code == 200:
            return r
        time.sleep(2 * (k + 1))
    raise SystemExit(f"{r.status_code} {r.url}\n{r.text[:300]}")


def abstract(w):
    inv = w.get("abstract_inverted_index") or {}
    return " ".join(t for _, t in sorted((p, t) for t, ps in inv.items() for p in ps))


def log(kind, query, hits):
    fp = f"{HERE}/searches.csv"
    new = not os.path.exists(fp)
    with open(fp, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["date", "source", "query", "hits"])
        w.writerow([datetime.date.today(), kind, query, hits])


def line(w, n=0):
    who = [a["author"]["display_name"].split()[-1] for a in (w.get("authorships") or [])[:2] if a["author"].get("display_name")]
    where = ((w.get("primary_location") or {}).get("source") or {}).get("display_name") or ""
    print(f"- {w['publication_year']} {'/'.join(who)} | {w['title']} | {where[:40]} | cited {w['cited_by_count']} | {(w.get('doi') or w['id']).replace('https://doi.org/', '')}")
    if n:
        print("   ", abstract(w)[:n])


def work(i):
    i = i.replace("https://doi.org/", "")
    if re.match(r"^\d{4}\.\d{4,5}$", i):
        i = f"10.48550/arxiv.{i}"
    return get(f"{API}/{'https://doi.org/' + i if i.startswith('10.') else i}", select=FIELDS).json()


def first_page(**params):
    """OpenAlex wants a key for more than one page, so queries are kept narrow enough for one."""
    j = get(API, per_page=200, select=FIELDS, **params).json()
    return j["results"], j["meta"]["count"]


if __name__ == "__main__":
    cmd, args = sys.argv[1], sys.argv[2:]
    if cmd == "find":
        j = get(API, search=args[0], per_page=int(args[1]) if len(args) > 1 else 12, select=FIELDS).json()
        log("openalex", args[0], j["meta"]["count"])
        print(f"## {args[0]}  ({j['meta']['count']} hits)")
        for w in j["results"]:
            line(w)
    elif cmd == "arxiv":
        x = ET.fromstring(get("https://export.arxiv.org/api/query", search_query=args[0], max_results=int(args[1]) if len(args) > 1 else 12, sortBy="relevance").text)
        a = "{http://www.w3.org/2005/Atom}"
        total = x.find("{http://a9.com/-/spec/opensearch/1.1/}totalResults").text
        log("arxiv", args[0], total)
        print(f"## {args[0]}  ({total} hits)")
        for e in x.findall(a + "entry"):
            print(f"- {e.find(a + 'published').text[:10]} | {' '.join(e.find(a + 'title').text.split())} | {e.find(a + 'id').text.split('/')[-1]}")
    elif cmd == "show":
        for i in args:
            line(work(i), 2500)
    elif cmd in ("cites", "refs"):
        w = work(args[0])
        key = w["id"].split("/")[-1]
        words = args[1] if len(args) > 1 else ""
        if cmd == "cites":
            by_words = f",title_and_abstract.search:{words}" if words else ""
            ws, total = first_page(filter=f"cites:{key}{by_words}")
        else:
            ids = [r.split("/")[-1] for r in w["referenced_works"]]
            ws = [x for k in range(0, len(ids), 50) for x in first_page(filter="openalex:" + "|".join(ids[k:k + 50]))[0]]
            pat = re.compile(words or ".", re.I)
            ws = [x for x in ws if pat.search((x["title"] or "") + " " + abstract(x))]
            total = len(ws)
        log(cmd, f"{args[0]} {words}".strip(), total)
        print(f"## {cmd} {w['title']}: {total} match, {len(ws)} shown")
        for x in sorted(ws, key=lambda x: -x["cited_by_count"]):
            line(x)
