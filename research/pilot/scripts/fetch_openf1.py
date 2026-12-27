"""Download 2024 qualifying telemetry and tyre stints for the five pilot circuits from OpenF1.

Everything is cached under raw/ and nothing in there is committed.
"""
import json
import os
import time

import requests

SESSIONS = {"Silverstone": 9554, "Monza": 9586, "Spa": 9570, "Spielberg": 9541, "Catalunya": 9535}
CARS = [1, 4, 16, 55, 63, 44, 81, 11]
PAUSE = 2.1  # seconds between requests, the free tier allows 30 a minute

http = requests.Session()
http.headers["User-Agent"] = "telemetry-research-script/1.0"
last = 0.0


def get(path, name, **params):
    global last
    fp = f"raw/{name}.json"
    if os.path.exists(fp) and os.path.getsize(fp) > 50:
        return
    for _ in range(6):
        time.sleep(max(0.0, PAUSE - (time.time() - last)))
        last = time.time()
        try:
            r = http.get(f"https://api.openf1.org/v1/{path}", params=params, timeout=90)
        except requests.RequestException as e:
            print("retry", name, type(e).__name__, flush=True)
            time.sleep(5)
            continue
        if r.status_code == 200:
            with open(fp, "w") as f:
                json.dump(r.json(), f)
            return
        print("status", r.status_code, name, flush=True)
        time.sleep(8)
    raise SystemExit(f"could not download {name}")


os.makedirs("raw", exist_ok=True)
for circuit, key in SESSIONS.items():
    for path in ("laps", "stints"):
        get(path, f"{circuit}_{path}", session_key=key)
    for car in CARS:
        get("car_data", f"{circuit}_{car}_car", session_key=key, driver_number=car)
        get("location", f"{circuit}_{car}_loc", session_key=key, driver_number=car)
    print(circuit, "ok", flush=True)
