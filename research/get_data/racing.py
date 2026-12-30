"""Qualifying laps for the main study (2025 season) and the trial run (2024): python3 racing.py 2025

Downloads circuit maps (TUMFTM) and telemetry (OpenF1), applies the rules in 03-design.md, puts every lap on its map with
apex-14's telemetry-align, and writes data/racing/<season>/laps/<circuit>_<car>_<lap>.csv and index.csv. None of that is
committed. lists/racing_<season>.csv and lists/racing_<season>_drops.csv have circuits and lap numbers only.

Every car on every circuit that passes is kept with its fastest clean laps, up to three. Cars with three can be drawn for a
bug set: the fastest lap is used and the other two are unseen laps from the same circuit. Unseen laps from another circuit
are the car's fastest one on a circuit the bug set does not use.
"""
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import requests

from openf1 import get

HERE = Path(__file__).parent
APEX = HERE.parents[1] / "target" / "release" / "apex-14"
LISTS = HERE / "lists"
YEAR = int(sys.argv[1])
TRIAL = YEAR == 2024  # the trial run also takes sessions with some rain, if every car stayed on dry tyres
OUT = HERE.parent / "data" / "racing" / str(YEAR)
TRACKS = HERE.parent / "data" / "racing" / "tracks"
MAPS = "https://raw.githubusercontent.com/TUMFTM/racetrack-database/e59595d1f3573b30d1ded6a08984935b957688e0/tracks/{}.csv"
# circuits whose map is within 0.6% of today's lap length, by their name in OpenF1
CIRCUITS = {"Austin": "Austin", "Hungaroring": "Budapest", "Catalunya": "Catalunya", "Interlagos": "SaoPaulo", "Melbourne": "Melbourne",
            "Mexico City": "MexicoCity", "Montreal": "Montreal", "Monza": "Monza", "Sakhir": "Sakhir", "Shanghai": "Shanghai",
            "Silverstone": "Silverstone", "Spa-Francorchamps": "Spa", "Spielberg": "Spielberg", "Suzuka": "Suzuka"}
CARS, LAPS = 8, 3
SLOWEST = 1.03     # times the car's best lap
GAP = 1.35         # s, longest hole in the telemetry
CLOSE = 8          # m, between the first and the last position of a lap
START = 10         # m, start line against the circuit's median
OFF_MAP = 15       # m, farthest a typical lap gets from the map's centre line
LAG = 0.06         # s, how far the speed stream runs behind the position stream, see check_data.py
COLUMNS = ["t", "s", "speed", "throttle", "brake", "gear", "rpm", "x", "y"]


def times(d, column="date"):
    return pd.to_datetime(d[column], format="ISO8601", utc=True)


def track(circuit):
    f = TRACKS / f"{circuit}.json"
    if not f.exists():
        TRACKS.mkdir(parents=True, exist_ok=True)
        r = requests.get(MAPS.format(circuit), timeout=60)
        r.raise_for_status()
        f.with_suffix(".csv").write_bytes(r.content)
        subprocess.run([APEX, "import-track", "-i", f.with_suffix(".csv"), "-o", f, "-n", circuit], check=True, capture_output=True)
    return f


def session(key):
    """Soft-tyre laps near each car's best, and whether the session was dry."""
    laps, stints, weather = (pd.DataFrame(get(f"{key}_{p}", p, session_key=key)) for p in ("laps", "stints", "weather"))
    laps = laps[laps.date_start.notna()]
    first, last = times(laps, "date_start").min(), times(laps, "date_start").max() + pd.Timedelta("2min")
    during = weather[times(weather).between(first, last)]
    wet = bool(stints["compound"].isin(["INTERMEDIATE", "WET"]).any() or (not TRIAL and (during.rainfall > 0).any()))
    laps = laps[laps.lap_duration.notna()].copy()
    tyre = []
    for r in laps.itertuples():
        s = stints[(stints.driver_number == r.driver_number) & (stints.lap_start <= r.lap_number) & (stints.lap_end >= r.lap_number)]
        tyre.append(s["compound"].iloc[-1] if len(s) else None)
    best = laps.groupby("driver_number").lap_duration.transform("min")
    return laps[(np.array(tyre) == "SOFT") & (laps.lap_duration <= SLOWEST * best)], wet


def align(circuit, key, car, laps):
    """Cut one car's streams into laps and put each on the map."""
    rows, streams = [], []
    for path in ("car_data", "location"):
        d = pd.DataFrame(get(f"{key}_{car}_{path}", path, session_key=key, driver_number=int(car)))
        if d.empty:
            return rows
        d["ts"] = times(d)
        streams.append(d.sort_values("ts").drop_duplicates("ts"))
    fast, place = streams
    for r in laps.itertuples():
        name, T, t0 = f"{circuit}_{int(car)}_{int(r.lap_number)}", float(r.lap_duration), pd.to_datetime(r.date_start, utc=True)
        ct, lt = (fast.ts - t0).dt.total_seconds().values - LAG, (place.ts - t0).dt.total_seconds().values
        mc, ml = (ct >= -1) & (ct <= T + 1), (lt >= -1) & (lt <= T + 1)
        c, l, ct, lt = fast[mc], place[ml], ct[mc], lt[ml]
        row = dict(circuit=circuit, car=int(car), lap=int(r.lap_number), T=T, name=name, gap=np.inf)
        rows.append(row)
        if len(c) < 100 or len(l) < 100:
            continue
        t = np.unique(np.concatenate([[0.0], ct, lt, [T]]))
        t = t[(t >= 0) & (t <= T)]
        t = t[np.concatenate([[True], np.diff(t) > 0.02])]
        v = np.interp(t, ct, c.speed.values / 3.6)
        near = np.clip(np.searchsorted(ct, t), 0, len(ct) - 1)
        x, y = (np.interp(t, lt, l[k].values / 10.0) for k in "xy")
        s = np.concatenate([[0], np.cumsum(np.diff(t) * 0.5 * (v[1:] + v[:-1]))])
        raw, done = OUT / "raw_laps" / f"{name}.csv", OUT / "laps" / f"{name}.csv"
        with open(raw, "w") as f:
            f.write(f"# source: openf1\n# event: {circuit}\n# driver: {int(car)}\n# lap: {int(r.lap_number)}\n# lap_time_s: {T}\n# grid: s\n"
                    "# columns: t[s], s[m], speed[m/s], throttle[], brake[], gear[], rpm[rpm], x[m], y[m]\n#\n")
            pd.DataFrame(dict(t=t, s=s, speed=v, throttle=c.throttle.values[near] / 100, brake=c.brake.values[near] / 100,
                              gear=c.n_gear.values[near], rpm=c.rpm.values[near], x=x, y=y))[COLUMNS].to_csv(f, index=False)
        p = subprocess.run([APEX, "telemetry-align", "--telemetry", raw, "--track", track(circuit), "--out", done], capture_output=True, text=True)
        if p.returncode:
            continue
        found = lambda pattern: float(re.search(pattern, p.stdout).group(1))
        row.update(gap=float(max(np.diff(ct).max(), np.diff(lt).max())), close=float(np.hypot(x[-1] - x[0], y[-1] - y[0])),
                   offset=found(r"s_offset:\s+(-?[\d.]+)"), off_map=found(r"max \|dist\|:\s+([\d.]+)"), rms=found(r"post-fit RMS:\s+([\d.]+)"),
                   length=found(r"track: \w+ \(([\d.]+) m"), scale=found(r"scale:\s+([\d.]+)"))
    return rows


def main():
    for p in ("raw_laps", "laps"):
        (OUT / p).mkdir(parents=True, exist_ok=True)
    LISTS.mkdir(exist_ok=True)
    keys = {CIRCUITS[s["circuit_short_name"]]: s["session_key"] for s in get(f"sessions_{YEAR}", "sessions", session_name="Qualifying", year=YEAR)
            if s["circuit_short_name"] in CIRCUITS}
    drops, soft = [("circuits whose map has the right length", len(CIRCUITS)), ("not raced that season", len(keys) - len(CIRCUITS))], {}
    for c in sorted(keys):
        laps, wet = session(keys[c])
        if not wet:
            soft[c] = laps
    drops.append(("wet qualifying", len(soft) - len(keys)))

    # one car is enough to see whether the map is the circuit they drive
    for c in list(soft):
        n = soft[c].groupby("driver_number").size()
        car = n[n >= LAPS].index[0]
        d = pd.DataFrame(align(c, keys[c], car, soft[c][soft[c].driver_number == car]))
        print(f"{c}: farthest from the map {d.off_map.median():.1f} m, fit {d.rms.median():.1f} m, scale {d.scale.median():.4f}", flush=True)
        if d.off_map.median() > OFF_MAP:
            soft.pop(c)
    drops.append((f"cars leave the map by more than {OFF_MAP} m", len(soft) - len(keys) - drops[-1][1]))

    kept, count = [], {}
    for c, laps in soft.items():
        d = pd.DataFrame([r for car, l in laps.groupby("driver_number") for r in align(c, keys[c], car, l)])
        ok = pd.Series(True, d.index)
        for why, keep in ((f"a hole of over {GAP} s in the telemetry", d.gap <= GAP), (f"ends over {CLOSE} m from where it started", d.close <= CLOSE),
                          (f"start line over {START} m from the circuit's median", (d.offset - d.offset.median()).abs() <= START)):
            count[why] = count.get(why, 0) - int((ok & ~keep).sum())
            ok &= keep
        d = d[ok].sort_values("T")
        d["rank"] = d.groupby("car").cumcount() + 1
        d["laps"] = d.groupby("car").lap.transform("size")
        count["fast laps on soft tyres"] = count.get("fast laps on soft tyres", 0) + len(ok)
        kept.append(d[d["rank"] <= LAPS])
        print(c, d.car.nunique(), "cars,", d[d.laps >= LAPS].car.nunique(), "with three clean laps", flush=True)
    index = pd.concat(kept)
    index["can_be_drawn"] = index.laps >= LAPS
    full = index[index.can_be_drawn].groupby("circuit").car.nunique()
    short = [c for c in soft if full.get(c, 0) < CARS]
    index = index[~index.circuit.isin(short)].sort_values(["circuit", "car", "rank"])
    drops += [(f"under {CARS} cars with three clean laps", -len(short)), ("circuits left", len(soft) - len(short)),
              ("cars with three clean laps, all circuits", int(full.drop(short, errors="ignore").sum())), ("laps: fast laps on soft tyres", count.pop("fast laps on soft tyres"))]
    drops += [(f"laps: {k}", v) for k, v in count.items()] + [("laps kept, up to three a car", len(index))]
    index.to_csv(OUT / "index.csv", index=False)
    index.assign(session=index.circuit.map(keys)).sort_values(["circuit", "T"])[["circuit", "session", "lap", "rank", "can_be_drawn"]].to_csv(LISTS / f"racing_{YEAR}.csv", index=False)
    pd.DataFrame(drops, columns=["rule", "count"]).to_csv(LISTS / f"racing_{YEAR}_drops.csv", index=False)
    print(pd.DataFrame(drops).to_string(index=False, header=False))


if __name__ == "__main__":
    main()
