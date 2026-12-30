"""Rivers for the main study: python3 rivers.py

Picks rivers from the CAMELS list by the rules in 03-design.md, downloads daily flow (USGS) and weather (Daymet) and
writes data/rivers/<gauge>.csv: water year, day of the year J, rain P in mm, mean temperature T in C, flow Q in mm.
Q is empty where the gauge has no reading. The weather starts four years before the first scored year.
Also writes lists/rivers.csv (every river that passes, with its good years, 24 of them drawn for the trial run) and
lists/rivers_drops.csv.
"""
import io
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd
import requests

HERE = Path(__file__).parent
OUT = HERE.parent / "data" / "rivers"
LISTS = HERE / "lists"
FIRST, LAST, WARM = 1990, 2014, 4  # scored water years, and years of weather before each
SEED, TRIAL = 1406, 24
CAMELS = "https://zenodo.org/api/records/15529996/files/{}.txt/content"
USGS = "https://waterservices.usgs.gov/nwis/dv/"
DAYMET = "https://daymet.ornl.gov/single-pixel/api/data"
PILOT = set("""02177000 03504000 02143000 03460000 02111500 02112360 02128000 03439000 03479000 07197000 07340300 02472000
               14325000 12035000 14301000 11532500 02102908 02051500""".split())

http = requests.Session()
http.headers["User-Agent"] = "research-script/1.0"
http.mount("https://", requests.adapters.HTTPAdapter(pool_maxsize=16))


def get(url, **params):
    for wait in (2, 5, 15, 40, 0):
        try:
            r = http.get(url, params=params, timeout=90)
            if r.status_code == 200:
                return r
            if r.status_code == 404:
                return None
        except requests.RequestException:
            pass
        time.sleep(wait)
    raise SystemExit(f"could not download {url} {params}")


def camels(name):
    f = OUT / f"{name}.txt"
    if not f.exists():
        f.write_bytes(get(CAMELS.format(name)).content)
    return pd.read_csv(f, sep=";", dtype={"gauge_id": str}).set_index("gauge_id")


def download(gauge, lat, lon, area):
    f = OUT / f"{gauge}.csv"
    if f.exists():
        return
    days = pd.date_range(f"{FIRST - WARM - 1}-10-01", f"{LAST}-09-30")
    r = get(USGS, format="json", sites=gauge, startDT=f"{FIRST - 1}-10-01", endDT=f"{LAST}-09-30", parameterCd="00060", statCd="00003")
    series = r.json()["value"]["timeSeries"] if r else []
    # a site can list the same flow under several sensors, the longest record is the main one
    values = max((v["value"] for s in series for v in s["values"]), key=len, default=[])
    q = pd.Series({pd.Timestamp(v["dateTime"][:10]): float(v["value"]) for v in values}, dtype=float)
    q = q.where(q >= 0) * 0.0283168 * 86400 / (area * 1e6) * 1000  # cubic feet a second to mm a day
    text = get(DAYMET, lat=lat, lon=lon, vars="prcp,tmax,tmin", start=str(days[0].date()), end=f"{LAST}-12-31").text
    met = pd.read_csv(io.StringIO(text[text.index("year,yday"):]))
    met.columns = ["y", "d", "p", "tx", "tn"]
    met.index = pd.to_datetime(met.y.astype(str) + met.d.astype(str).str.zfill(3), format="%Y%j")
    met = met.reindex(days)  # daymet leaves out 31 December in leap years
    met.p = met.p.fillna(0)
    met[["tx", "tn"]] = met[["tx", "tn"]].interpolate()
    pd.DataFrame(dict(year=days.year + (days.month >= 10), J=days.day_of_year, P=met.p.values, T=((met.tx + met.tn) / 2).values,
                      Q=q.reindex(days).values)).round(4).to_csv(f, index=False)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    LISTS.mkdir(exist_ok=True)
    a = camels("camels_clim").join(camels("camels_topo")).join(camels("camels_hydro"), rsuffix="_h")
    drops = [("on the CAMELS list", len(a))]
    for why, keep in (("more than 10% of rain falls as snow", lambda d: d.frac_snow < 0.10),
                      ("smaller than 50 or larger than 2500 km2", lambda d: d.area_gages2.between(50, 2500)),
                      ("flow under 10 or over 95% of rain", lambda d: d.runoff_ratio.between(0.10, 0.95)),
                      ("aridity 1.5 or more", lambda d: d.aridity < 1.5),
                      ("used in the pilot", lambda d: ~d.index.isin(PILOT))):
        n = len(a)
        a = a[keep(a)]
        drops.append((why, len(a) - n))
    with ThreadPoolExecutor(8) as pool:
        list(pool.map(lambda r: download(r.Index, r.gauge_lat, r.gauge_lon, r.area_gages2), a.itertuples()))
    rows, years = [], 0
    for r in a.itertuples():
        d = pd.read_csv(OUT / f"{r.Index}.csv")
        d = d[d.year >= FIRST]
        full = d.groupby("year").Q.apply(lambda q: q.notna().mean())
        good = [int(y) for y in full.index[full >= 0.95]]
        years += len(full) - len(good)
        rows.append(dict(gauge=r.Index, lat=round(r.gauge_lat, 4), lon=round(r.gauge_lon, 4), area_km2=round(r.area_gages2),
                         good_years=len(good), years=" ".join(map(str, good))))
    d = pd.DataFrame(rows)
    drops.append(("fewer than ten years with flow on 95% of days", -int((d.good_years < 10).sum())))
    d = d[d.good_years >= 10].reset_index(drop=True)
    trial = np.random.default_rng(SEED).permutation(len(d))[:TRIAL]
    d.insert(0, "group", np.where(d.index.isin(trial), "trial", "main"))
    drops += [("rivers left", len(d)), ("river years left", int(d.good_years.sum())), ("drawn for: trial", TRIAL), ("drawn for: main", len(d) - TRIAL)]
    d.to_csv(LISTS / "rivers.csv", index=False)
    pd.DataFrame(drops, columns=["rule", "rivers"]).to_csv(LISTS / "rivers_drops.csv", index=False)
    print(pd.DataFrame(drops).to_string(index=False, header=False))


if __name__ == "__main__":
    main()
