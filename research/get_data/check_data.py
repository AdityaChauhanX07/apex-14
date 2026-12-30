"""Do the downloaded data say what we think they say? python3 check_data.py > check_data.txt

Rivers: long-term rain and flow against the averages in the CAMELS tables, which come from other people's processing.
Solar: does the daily energy follow that day's sunlight, or that of the day before or after?
Racing: how far does the speed stream run behind the position stream? Tested on made-up positions with a known lag too.
"""
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd

import openf1

HERE = Path(__file__).parent
DATA = HERE.parent / "data"


def quantiles(x):
    return "median {:.3f}, 5 to 95%: {:.3f} to {:.3f}".format(*np.quantile(x, [0.5, 0.05, 0.95]))


def rivers():
    clim, hydro = (pd.read_csv(DATA / "rivers" / f"camels_{t}.txt", sep=";", dtype={"gauge_id": str}).set_index("gauge_id") for t in ("clim", "hydro"))
    rain, flow, holes = [], [], 0
    for g in pd.read_csv(HERE / "lists" / "rivers.csv", dtype={"gauge": str}).gauge:
        d = pd.read_csv(DATA / "rivers" / f"{g}.csv")
        holes += int(d[["P", "T"]].isna().sum().sum())
        d = d[d.year.between(1990, 2009)]  # the years CAMELS averages over
        rain.append(d.P.mean() / clim.p_mean[g])
        flow.append(d.Q.mean() / hydro.q_mean[g])
    print(f"rivers: {len(rain)}, missing weather values {holes}")
    print("  our mean flow / CAMELS mean flow:", quantiles(flow))
    print("  our mean rain at the gauge / CAMELS mean rain over the catchment:", quantiles(rain))


def shift(job):
    """Correlation of day-to-day changes in energy with those in sunlight on the day before, the same day and the day after."""
    system, year, lon = job
    e = pd.read_csv(DATA / "solar" / "energy" / f"{system}.csv", index_col="day").kwh
    e.index = pd.DatetimeIndex(e.index)
    z = np.load(DATA / "solar" / "sun" / f"{system}_{year}.npz")
    t = pd.date_range(f"{year}-01-01", periods=len(z["ghi"]), freq="30min") + pd.Timedelta(minutes=round(lon * 4))  # sun time
    g = pd.Series(z["ghi"]).groupby(t.normalize()).sum()
    e, g = np.log(e.clip(lower=0.05)), np.log(g.clip(lower=100))
    e, g = (x.reindex(pd.date_range(f"{year}-01-03", f"{year}-12-28")) for x in (e, g))
    e, g = (x - x.rolling(15, center=True, min_periods=8).mean() for x in (e, g))
    return system, year, [e.corr(g.shift(k)) for k in (1, 0, -1)]


def solar():
    lon = pd.read_csv(DATA / "solar" / "systems.csv", dtype={"system": str}).set_index("system").lon
    jobs = [(*re.match(r"(\d+)_(\d+)$", f.stem).groups(),) for f in sorted((DATA / "solar" / "sun").glob("*.npz")) if ".part" not in f.name]
    with ProcessPoolExecutor(2) as pool:
        r = list(pool.map(shift, [(s, int(y), lon[s]) for s, y in jobs], chunksize=20))
    c = np.array([x[2] for x in r])
    best = c.argmax(axis=1)
    print(f"solar: {len(r)} system years")
    print("  day-to-day link between energy and the same day's sunlight:", quantiles(c[:, 1]))
    print(f"  best with the day before: {(best == 0).sum()}, the same day: {(best == 1).sum()}, the day after: {(best == 2).sum()}")
    for (s, y, k), b in zip(r, best):
        if b != 1 or k[1] < 0.5:
            print(f"    system {s}, {y}: day before {k[0]:.2f}, same day {k[1]:.2f}, day after {k[2]:.2f}")


def seconds(d):
    return (pd.to_datetime(d.date, format="ISO8601", utc=True) - pd.Timestamp("2023-01-01", tz="UTC")).dt.total_seconds().values


def lag(job):
    """Shift the speed stream until the distance it covers in each position step fits, counting hard braking and hard acceleration only."""
    key, car = job
    place, fast = (pd.DataFrame(openf1.get(f"{key}_{car}_{p}", p)) for p in ("location", "car_data"))
    if place.empty or fast.empty:
        return None
    out = []
    for known in (None, 0.0, 0.06, 0.11):
        t, tv = seconds(place), seconds(fast)
        o, ov = np.unique(t, return_index=True)[1], np.unique(tv, return_index=True)[1]
        t, x, y, tv, v = t[o], place.x.values[o] / 10, place.y.values[o] / 10, tv[ov], fast.speed.values[ov] / 3.6
        far = np.concatenate([[0], np.cumsum(np.diff(tv) * (v[1:] + v[:-1]) / 2)])
        if known is not None:
            x, y = np.interp(t + known, tv, far), np.zeros(len(t))
        dt, u = np.diff(t), np.hypot(np.diff(x), np.diff(y))
        hard = (dt > 0.15) & (dt < 0.4) & (u / dt > 20) & (u / dt < 105) & (np.abs(np.diff(np.interp(t, tv, v))) / dt > 8)
        if hard.sum() < 100:
            return None
        tries = np.arange(-0.1, 0.25, 0.005)
        miss = [np.mean(np.clip((np.diff(np.interp(t + a, tv, far))[hard] / dt[hard] - u[hard] / dt[hard]) ** 2, 0, 100)) for a in tries]
        out.append(tries[int(np.argmin(miss))])
        if known is None:
            cost = np.sqrt(miss[int(np.argmin(np.abs(tries - 0.06)))] / min(miss)) - 1
    return out + [cost]


def racing():
    jobs = sorted(re.match(r"(\d+)_(\d+)_location", f.name).groups() for f in openf1.RAW.glob("*_location.json.gz"))
    with ProcessPoolExecutor(4) as pool:
        r = np.array([x for x in pool.map(lag, jobs, chunksize=4) if x])
    print(f"racing: {len(r)} cars and sessions")
    print("  speed stream behind the position stream, s:", quantiles(r[:, 0]))
    print(f"  how much worse 0.06 s fits than each car's own best: median {np.median(r[:, 4]):.2%}, 95% of cars under {np.quantile(r[:, 4], 0.95):.2%}")
    for k, known in enumerate((0.0, 0.06, 0.11), 1):
        print(f"  made-up positions with a lag of {known:.2f}, found:", quantiles(r[:, k]))


if __name__ == "__main__":
    for part in sys.argv[1:] or ("rivers", "solar", "racing"):
        {"rivers": rivers, "solar": solar, "racing": racing}[part]()
