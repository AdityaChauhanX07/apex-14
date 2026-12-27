"""Daily river flow (USGS) with rain and temperature (Daymet), 2003-2015, for the pilot rivers.

Writes rivers/<gauge>.csv with water year, rain P, potential evaporation E, the same in the wrong temperature
unit EF (used by one planted bug) and flow Q, all in mm a day. Q is -1 where the gauge has no reading.
"""
import io
import os
import time
import warnings
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pandas as pd
import requests

warnings.filterwarnings("ignore")
GAUGES = ("02177000 03504000 02143000 03460000 02111500 02112360 02128000 03439000 03479000 "
          "07197000 07340300 02472000 14325000 14301000 02102908 02051500").split()
# 12035000 and 11532500 were downloaded too, but the gauges report more river flow than rainfall. Dropped before any run.
HEAD = {"User-Agent": "research-script/1.0"}
USGS = "https://waterservices.usgs.gov/nwis"
DAYMET = "https://daymet.ornl.gov/single-pixel/api/data"


def evaporation(temp, rad):
    """Oudin formula: radiation (MJ) and mean temperature (C) to mm a day"""
    return np.where(temp > -5, rad / 2.45 * (temp + 5) / 100, 0)


def one(gauge):
    site = requests.get(f"{USGS}/site/?format=rdb&sites={gauge}&siteOutput=expanded", headers=HEAD, timeout=40).text
    site = "\n".join(l for l in site.splitlines() if not l.startswith("#"))
    site = pd.read_csv(io.StringIO(site), sep="\t", dtype=str).iloc[1]
    lat, lon, area = float(site.dec_lat_va), float(site.dec_long_va), float(site.drain_area_va) * 2.58999

    flow = requests.get(f"{USGS}/dv/?format=json&sites={gauge}&startDT=2003-01-01&endDT=2015-12-31"
                        "&parameterCd=00060&statCd=00003", headers=HEAD, timeout=60).json()
    flow = flow["value"]["timeSeries"][0]["values"][0]["value"]
    q = pd.Series({pd.Timestamp(v["dateTime"][:10]): float(v["value"]) for v in flow})
    q[q < 0] = np.nan
    q = q * 0.0283168 * 86400 / (area * 1e6) * 1000  # cubic feet a second to mm a day

    met = requests.get(f"{DAYMET}?lat={lat}&lon={lon}&vars=prcp,tmax,tmin&start=2003-01-01&end=2015-12-31",
                       headers=HEAD, timeout=90).text
    met = pd.read_csv(io.StringIO(met[met.index("year,yday"):]))
    met.columns = ["y", "d", "p", "tx", "tn"]
    met.index = pd.to_datetime(met.y.astype(str) + met.d.astype(str).str.zfill(3), format="%Y%j")
    days = pd.date_range("2003-01-01", "2015-12-31")
    met = met.reindex(days)
    met.p = met.p.fillna(0)  # daymet leaves out 31 December in leap years
    met[["tx", "tn"]] = met[["tx", "tn"]].interpolate()

    temp, j, phi = (met.tx + met.tn) / 2, days.dayofyear.values, np.radians(lat)
    dec = 0.409 * np.sin(2 * np.pi * j / 365 - 1.39)
    sun = np.arccos(np.clip(-np.tan(phi) * np.tan(dec), -1, 1))
    rad = 24 * 60 / np.pi * 0.082 * (1 + 0.033 * np.cos(2 * np.pi * j / 365)) * (
        sun * np.sin(phi) * np.sin(dec) + np.cos(phi) * np.cos(dec) * np.sin(sun))
    out = pd.DataFrame(dict(year=days.year + (days.month >= 10), P=met.p.values, E=evaporation(temp, rad),
                            EF=evaporation(temp * 1.8 + 32, rad), Q=q.reindex(days).values))
    out.fillna({"Q": -1}).round(4).to_csv(f"rivers/{gauge}.csv", index=False)
    return f"{gauge} {site.station_nm}, {area:.0f} km2, rain {met.p.sum() / 13:.0f} mm, flow {np.nansum(q) / 13:.0f} mm a year"


def retry(gauge):
    for k in range(4):
        try:
            return one(gauge)
        except (requests.RequestException, ValueError, KeyError, IndexError) as e:
            err = e
            time.sleep(3 * (k + 1))
    raise SystemExit(f"could not download {gauge}: {err}")


os.makedirs("rivers", exist_ok=True)
with ThreadPoolExecutor(4) as pool:
    for line in pool.map(retry, [g for g in GAUGES if not os.path.exists(f"rivers/{g}.csv")]):
        print(line, flush=True)
