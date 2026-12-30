"""OpenF1 raw json -> one apex-14 telemetry csv per push lap (within 2% of that car's best).

The speed stream runs behind the position stream and is shifted back here. The pilot used 0.11 s. A better measurement
made later gives 0.06 s (get_data/check_data.py), which the main study uses.
"""
import json
import os
import sys

import numpy as np
import pandas as pd

LAG = 0.11
COLUMNS = ["t", "s", "speed", "throttle", "brake", "gear", "rpm", "x", "y"]
UNITS = "t[s], s[m], speed[m/s], throttle[], brake[], gear[], rpm[rpm], x[m], y[m]"
CARS = [1, 4, 16, 55, 63, 44, 81, 11]


def load(name):
    with open(f"raw/{name}.json") as f:
        return pd.DataFrame(json.load(f))


def stream(name):
    d = load(name)
    d["ts"] = pd.to_datetime(d["date"], format="ISO8601", utc=True)
    return d.sort_values("ts").drop_duplicates("ts")


circuit = sys.argv[1]
os.makedirs("laps", exist_ok=True)
laps, stints = load(f"{circuit}_laps"), load(f"{circuit}_stints")
index = []
for car_no in CARS:
    car, loc = stream(f"{circuit}_{car_no}_car"), stream(f"{circuit}_{car_no}_loc")
    mine = laps[(laps.driver_number == car_no) & laps.lap_duration.notna() & laps.date_start.notna()]
    if mine.empty:
        continue
    for _, lap in mine[mine.lap_duration < mine.lap_duration.min() * 1.02].iterrows():
        n, t0, T = int(lap.lap_number), pd.to_datetime(lap.date_start, utc=True), float(lap.lap_duration)
        st = stints[(stints.driver_number == car_no) & (stints.lap_start <= n) & (stints.lap_end >= n)]
        ct = (car.ts - t0).dt.total_seconds().values - LAG
        lt = (loc.ts - t0).dt.total_seconds().values
        mc, ml = (ct >= -1) & (ct <= T + 1), (lt >= -1) & (lt <= T + 1)
        c, l, ct, lt = car[mc], loc[ml], ct[mc], lt[ml]
        if len(c) < 100 or len(l) < 100:
            continue
        t = np.unique(np.concatenate([[0.0], ct, lt, [T]]))
        t = t[(t >= 0) & (t <= T)]
        t = t[np.concatenate([[True], np.diff(t) > 0.02])]
        v = np.interp(t, ct, c.speed.values / 3.6)
        near = np.clip(np.searchsorted(ct, t), 0, len(ct) - 1)
        x, y = (np.interp(t, lt, l[k].values / 10.0) for k in "xy")
        s = np.concatenate([[0], np.cumsum(np.diff(t) * 0.5 * (v[1:] + v[:-1]))])
        out = pd.DataFrame(dict(
            t=t, s=s, speed=v, throttle=c.throttle.values[near] / 100.0, brake=c.brake.values[near] / 100.0,
            gear=c.n_gear.values[near], rpm=c.rpm.values[near], x=x, y=y))
        name = f"{circuit}_{car_no}_{n}"
        with open(f"laps/{name}.csv", "w") as f:
            f.write(f"# source: openf1\n# event: {circuit}\n# driver: {car_no}\n# lap: {n}\n# lap_time_s: {T}\n"
                    f"# grid: s\n# columns: {UNITS}\n#\n")
            out[COLUMNS].to_csv(f, index=False)
        index.append(dict(lap=name, track=circuit, driver=car_no, T=T, compound=st.compound.iloc[0] if len(st) else "?",
                          gap=float(np.diff(ct).max()), close=float(np.hypot(x[-1] - x[0], y[-1] - y[0]))))
pd.DataFrame(index).to_csv(f"index_{circuit}.csv", index=False)
print(circuit, len(index), "laps")
