"""Solar systems for the main study: python3 solar.py pick, then python3 solar.py sun

pick: reads the PVDAQ metadata and every daily energy file of the systems that pass the rules in 03-design.md, counts
      good years, and draws the systems for the trial run, for one place and for varied data.
sun:  reads half-hourly sunlight, temperature and wind for each chosen system and year from the NSRDB file of that year,
      about 70 MB of requests per system and year.

Writes data/solar/energy/<system>.csv, data/solar/sun/<system>_<year>.npz and data/solar/systems.csv, all of them left out
of the repo, and lists/solar.csv and lists/solar_drops.csv with system numbers only.
"""
import io
import json
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from pathlib import Path

import numpy as np
import pandas as pd
import requests

HERE = Path(__file__).parent
OUT = HERE.parent / "data" / "solar"
LISTS = HERE / "lists"
PVDAQ = "https://oedi-data-lake.s3.amazonaws.com/"
NSRDB = "https://nrel-pds-nsrdb.s3.amazonaws.com/GOES/aggregated/v4.0.0/nsrdb_{}.h5"
SUN = ("ghi", "dhi", "air_temperature", "wind_speed")
YEARS = range(1998, 2026)  # years with an NSRDB file
SEED = 1404
APART = 60  # km
TRIAL_ONE, TRIAL_VARIED = 6, 18
# looked at while the design was written, then by the review
SEEN = set("""10005 10040 10184 10223 10248 10337 10378 10402 10478 10631 10645 10822 11788 12061
              10176 10200 10323 10618 10746 10805 10905 11685""".split())

YEAR_RULES = ("years with any energy", "energy on fewer than 330 days", "more than 5% of days with almost none",
              "more than 1% of days above 10 hours at the rated size", "yearly energy outside a factor of 1.3 of the other years")

http = requests.Session()
http.headers["User-Agent"] = "research-script/1.0"
http.mount("https://", requests.adapters.HTTPAdapter(pool_maxsize=32))


def get(url, **kw):
    for wait in (1, 3, 10, 30, 0):
        try:
            r = http.get(url, timeout=60, **kw)
            if r.status_code in (200, 206):
                return r
        except requests.RequestException:
            pass
        time.sleep(wait)
    raise SystemExit(f"could not download {url}")


def keys(prefix):
    found, token = [], None
    while True:
        p = {"list-type": 2, "prefix": prefix, "max-keys": 1000}
        if token:
            p["continuation-token"] = token
        x = get(PVDAQ, params=p).text
        found += re.findall(r"<Key>([^<]*)</Key>", x)
        more = re.search(r"<NextContinuationToken>([^<]*)", x)
        if not more:
            return found
        token = more[1]


def number(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return np.nan


def metadata():
    """Only the numbers the study needs. Names stay on the server."""
    f = OUT / "metadata.csv"
    if f.exists():
        return pd.read_csv(f, dtype={"system": str})

    def one(key):
        j = get(PVDAQ + key).json()
        site, mounts = j.get("Site") or {}, list((j.get("Mount") or {}).values())
        m = mounts[0] if len(mounts) == 1 else {}
        return dict(system=key.split("/")[-1].split("_")[0], lat=number(site.get("latitude")), lon=number(site.get("longitude")),
                    kw=number((j.get("System") or {}).get("power")), mounts=len(mounts), tracking=str(m.get("tracking")),
                    tilt=number(m.get("tilt")), azimuth=number(m.get("azimuth")))

    with ThreadPoolExecutor(24) as pool:
        d = pd.DataFrame(pool.map(one, [k for k in keys("pvdaq/csv/system_metadata/") if k.endswith(".json")]))
    d.to_csv(f, index=False)
    return d


def energy(system):
    """Daily energy in kWh, all inverters together. A day with an inverter missing is a missing day."""
    f = OUT / "energy" / f"{system}.csv"
    if not f.exists():
        parts = []
        files = [k for k in keys(f"pvdaq/csv/pvdata/system_id={system}/") if k.endswith(".csv")]
        if len(files) <= 30:  # one file a year, the others are minute by minute and not used
            for k in files:
                d = pd.read_csv(io.StringIO(get(PVDAQ + k).text), index_col=0)
                c = [c for c in d.columns if re.fullmatch(r"ac_energy_inv_\d+_daily_sum", c)]
                if c:
                    parts.append(d[c].sum(axis=1, skipna=False))
        q = pd.concat(parts) if parts else pd.Series(dtype=float)
        q.index = pd.to_datetime(q.index).normalize()
        q[~q.index.duplicated()].sort_index().rename("kwh").to_csv(f, index_label="day")
    d = pd.read_csv(f, index_col="day").kwh
    d.index = pd.DatetimeIndex(d.index)
    return d.dropna()


def good_years(system, kw):
    """The years that pass, and how many each rule drops."""
    q, drop, level = energy(system), dict.fromkeys(YEAR_RULES, 0), {}
    for y, d in q.groupby(q.index.year):
        if y not in YEARS:
            continue
        drop["years with any energy"] += 1
        if len(d) < 330 or d.median() <= 0:
            drop["energy on fewer than 330 days"] += 1
        elif (d < 0.02 * d.median()).mean() > 0.05:
            drop["more than 5% of days with almost none"] += 1
        elif (d > 10 * kw).mean() > 0.01:
            drop["more than 1% of days above 10 hours at the rated size"] += 1
        else:
            level[int(y)] = d.mean()
    # panels get added or taken away: keep the largest group of years within a factor of 1.3
    groups = [[y for y in level if low <= level[y] <= 1.3 * low] for low in sorted(level.values())]
    best = max(groups, key=len, default=[])
    drop["yearly energy outside a factor of 1.3 of the other years"] += len(level) - len(best)
    return best, drop


def km(a, b):
    la, lb = np.radians(a.lat), np.radians(b.lat)
    h = np.sin((la - lb) / 2) ** 2 + np.cos(la) * np.cos(lb) * np.sin(np.radians(a.lon - b.lon) / 2) ** 2
    return 12742 * np.arcsin(np.sqrt(h))


def spread(d, rng, most=None, away=()):
    """Go through the systems in random order and keep each one that is far enough from all kept so far."""
    kept = []
    for i in rng.permutation(len(d)):
        r = d.iloc[i]
        if len(kept) == most:
            break
        if all(km(r, k) >= APART for k in kept) and all(km(r, k) >= APART for k in away):
            kept.append(r)
    return kept


def pick():
    (OUT / "energy").mkdir(parents=True, exist_ok=True)
    LISTS.mkdir(exist_ok=True)
    d = metadata()
    drops = [("systems in PVDAQ", len(d))]

    def rule(why, keep):
        nonlocal d
        n = len(d)
        d = d[keep]
        drops.append((why, len(d) - n))

    rule("tracking, or more than one mount", (d.mounts == 1) & (d.tracking == "f"))
    rule("tilt, direction or rated size not known", d.tilt.notna() & d.azimuth.between(0, 360) & (d.kw > 0))
    rule("tilt under 5 degrees", d.tilt >= 5)
    rule("outside the 48 states", d.lat.between(24.5, 49.5) & d.lon.between(-125, -66.5))
    rule("already looked at", ~d.system.isin(SEEN))
    with ThreadPoolExecutor(24) as pool:
        found = list(pool.map(good_years, d.system, d.kw))
    years = {s: good for s, (good, _) in zip(d.system, found)}
    d = d.assign(good=d.system.map(years), n=d.system.map(lambda s: len(years[s])))
    rule("fewer than three good years of daily energy", d.n >= 3)
    drops.append(("systems left", len(d)))
    year_drops = [(f"system years: {k}", (1 if k == YEAR_RULES[0] else -1) * sum(f[k] for _, f in found)) for k in YEAR_RULES]
    drops.append(("of these with ten good years", int((d.n >= 10).sum())))
    rng = np.random.default_rng(SEED)
    groups = {"trial, one place": spread(d[d.n >= 10], rng, TRIAL_ONE)}
    groups["one place"] = spread(d[d.n >= 10], rng, away=groups["trial, one place"])
    groups["trial, varied"] = spread(d, rng, TRIAL_VARIED, away=groups["trial, one place"] + groups["one place"])
    groups["varied"] = spread(d, rng, away=groups["trial, one place"] + groups["trial, varied"])
    rows = []
    for group, systems in groups.items():
        drops.append((f"drawn for: {group}", len(systems)))
        for s in systems:
            y = rng.permutation(s.good)[:10 if "one place" in group else 3]
            rows.append(dict(group=group, system=s.system, good_years=s.n, used=" ".join(map(str, sorted(y[:-2]))),
                             set_aside=" ".join(map(str, sorted(y[-2:])))))
    drops += year_drops
    pd.DataFrame(rows).to_csv(LISTS / "solar.csv", index=False)
    d[d.system.isin([r["system"] for r in rows])].drop(columns=["good", "n", "mounts", "tracking"]).to_csv(OUT / "systems.csv", index=False)
    pd.DataFrame(drops, columns=["rule", "systems"]).to_csv(LISTS / "solar_drops.csv", index=False)
    print(pd.DataFrame(drops).to_string(index=False, header=False))


def grid():
    """Latitude and longitude of all two million NSRDB cells, read from the table inside one yearly file."""
    f = OUT / "grid.npy"
    if not f.exists():
        import fsspec
        import h5py
        url = NSRDB.format(2014)
        m = h5py.File(fsspec.filesystem("https", block_size=2**20).open(url, cache_type="readahead"), "r")["meta"]
        start, n, kind, step = m.id.get_offset(), m.shape[0], m.dtype, 60000

        def part(a):
            b = min(n, a + step)
            r = get(url, headers={"Range": f"bytes={start + a * kind.itemsize}-{start + b * kind.itemsize - 1}"})
            x = np.frombuffer(r.content, kind)
            return np.c_[x["latitude"], x["longitude"]]

        with ThreadPoolExecutor(12) as pool:
            np.save(f, np.vstack(list(pool.map(part, range(0, n, step)))).astype("f4"))
    return np.load(f)


def read_sun(system, year, cell):
    """One cell and year. Runs in its own process, because h5py reads one thing at a time within a process."""
    import fsspec
    import h5py
    f = OUT / "sun" / f"{system}_{year}.npz"
    for wait in (5, 20, 60, 0):
        try:
            h = h5py.File(fsspec.filesystem("https").open(NSRDB.format(year), block_size=2**17, cache_type="readahead"), "r", rdcc_nbytes=2**23)
            np.savez_compressed(f.with_suffix(".part.npz"), **{v: (h[v][:, cell] / h[v].attrs["psm_scale_factor"]).astype("f4") for v in SUN})
            f.with_suffix(".part.npz").rename(f)
            return f.name
        except Exception as e:  # a dropped connection shows up as many different errors
            error = e
            time.sleep(wait)
    raise error


def sun():
    (OUT / "sun").mkdir(exist_ok=True)
    place = pd.read_csv(OUT / "systems.csv", dtype={"system": str}).set_index("system")
    cells = grid()
    jobs = []
    for r in pd.read_csv(LISTS / "solar.csv", dtype={"system": str}).itertuples():
        p = place.loc[r.system]
        cell = int(np.argmin((cells[:, 0] - p.lat) ** 2 + ((cells[:, 1] - p.lon) * np.cos(np.radians(p.lat))) ** 2))
        jobs += [(r.system, int(y), cell) for y in f"{r.used} {r.set_aside}".split()]
    jobs = [j for j in sorted(set(jobs)) if not (OUT / "sun" / f"{j[0]}_{j[1]}.npz").exists()]
    print(len(jobs), "system years to read", flush=True)
    t = time.time()
    # nearly all of the time is waiting for answers, so there can be many more readers than cores
    with ProcessPoolExecutor(48) as pool:
        for n, r in enumerate(as_completed([pool.submit(read_sun, *j) for j in jobs]), 1):
            r.result()
            if n % 20 == 0 or n == len(jobs):
                print(n, "done after", round(time.time() - t), "s", flush=True)


if __name__ == "__main__":
    {"pick": pick, "sun": sun}[sys.argv[1]]()
