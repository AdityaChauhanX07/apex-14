"""Cached OpenF1 downloads. The free tier allows 30 requests a minute, so there is one request every 2.1 seconds."""
import gzip
import json
import time
from pathlib import Path

import requests

RAW = Path(__file__).parent.parent / "data" / "racing" / "raw"
PAUSE = 2.1
http = requests.Session()
http.headers["User-Agent"] = "telemetry-research-script/1.0"
last = 0.0


def get(name, path, **params):
    """One OpenF1 table as a list of rows. An empty answer is cached too."""
    global last
    f = RAW / f"{name}.json.gz"
    if f.exists():
        return json.loads(gzip.decompress(f.read_bytes()))
    for _ in range(8):
        time.sleep(max(0.0, PAUSE - (time.time() - last)))
        last = time.time()
        try:
            r = http.get(f"https://api.openf1.org/v1/{path}", params=params, timeout=90)
        except requests.RequestException:
            time.sleep(5)
            continue
        if r.status_code == 200 or (r.status_code == 404 and "No results" in r.text):
            rows = r.json() if r.status_code == 200 else []
            RAW.mkdir(parents=True, exist_ok=True)
            f.write_bytes(gzip.compress(json.dumps(rows).encode(), 5))
            return rows
        time.sleep(10)
    raise SystemExit(f"could not download {name}, status {r.status_code}")
