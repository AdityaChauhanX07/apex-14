"""Are the bug-free river and solar simulators right? Whole runs on every trial place against hydrogr and pvlib.

The lap simulator is checked against apex-14's own code in src/bin/check_racing.rs. Needs numpy pandas pvlib hydrogr.
"""
import csv
import math
import random
import subprocess
import warnings

import numpy as np
import pandas as pd
import pvlib
from hydrogr import InputDataHandler, ModelGr4j

from check_bugs import BUGS, DATA, FAST, HERE, SETTINGS, settings

warnings.filterwarnings("ignore")
LISTS = HERE.parent / "get_data" / "lists"
rng = random.Random(1407)


def fast(sim, jobs):
    text = "\n".join(f"{sim}|{unit}||{' '.join(map(repr, map(float, x)))}" for unit, x in jobs)
    out = subprocess.run([FAST], input=text, stdout=subprocess.PIPE, text=True, check=True).stdout.splitlines()
    return [np.array(o.split(), float) for o in out]


def evaporation(lat, J, T):
    """the listed equations W01 to W05"""
    env = dict(sin=np.sin, cos=np.cos, tan=np.tan, pi=math.pi, max=np.maximum, arccos=lambda x: np.arccos(np.clip(x, -1, 1)), lat=lat, J=J, T=T)
    right = {b["place"]: b["right"] for b in BUGS["rivers"].values()}
    for p in ("W01", "W02", "W03", "W04", "W05"):
        name, text = right[p].split("=", 1)
        env[name.strip()] = eval(text.strip(), {}, env)
    return env["E"]


def rivers():
    jobs, theirs = [], []
    for r in [r for r in csv.DictReader(open(LISTS / "rivers.csv")) if r["group"] == "trial"]:
        year = int(r["years"].split()[rng.randrange(10)])
        d = pd.read_csv(DATA / "rivers" / f"{r['gauge']}.csv")
        d = d[d.year.between(year - 4, year)].reset_index(drop=True)
        E = evaporation(math.radians(float(r["lat"])), d.J.values.astype(float), d["T"].values)
        frame = pd.DataFrame(dict(date=pd.date_range(f"{year - 5}-10-01", periods=len(d)), precipitation=d.P, evapotranspiration=E,
                                  temperature=d["T"], flow_mm=1.0)).set_index("date", drop=False)
        for near in (None, True, True, False):
            x = SETTINGS["rivers"][0] if near is None else settings("rivers", rng, near)
            jobs.append((f"{r['gauge']} {year}", x))
            q = ModelGr4j(dict(zip(("X1", "X2", "X3", "X4"), x))).run(InputDataHandler(ModelGr4j, frame).data)["flow"].values
            theirs.append(q[((d.year == year) & d.Q.notna()).values])
    ours = [o ** 2 for o in fast("rivers", jobs)]
    gap = max(np.max(np.abs(a - b)) for a, b in zip(ours, theirs))
    print(f"rivers: {len(jobs)} runs of one year on 24 rivers, largest gap to hydrogr {gap:.0e} mm, mean flow {np.mean([b.mean() for b in theirs]):.2f} mm")


def solar(tilt_of_the_earth, note):
    info = pd.read_csv(DATA / "solar" / "systems.csv", dtype={"system": str}).set_index("system")
    sun, sky, jobs, theirs = pvlib.solarposition, pvlib.irradiance, [], []
    for r in [r for r in csv.DictReader(open(LISTS / "solar.csv")) if r["group"].startswith("trial")]:
        s, year = info.loc[r["system"]], int(rng.choice(r["used"].split()))
        z = np.load(DATA / "solar" / "sun" / f"{r['system']}_{year}.npz")
        ghi, dhi, air, wind = (z[k].astype(float) for k in ("ghi", "dhi", "air_temperature", "wind_speed"))
        when = pd.date_range(f"{year}-01-01", periods=len(ghi), freq="30min", tz="UTC")
        n = when.dayofyear.values
        dec, lat = sun.declination_cooper69(n) * tilt_of_the_earth / math.radians(23.45), math.radians(s.lat)
        ha = np.radians((sun.hour_angle(when, s.lon, sun.equation_of_time_pvcdrom(n)) + 180) % 360 - 180)
        zenith = sun.solar_zenith_analytical(lat, ha, dec)
        azimuth = np.degrees(sun.solar_azimuth_analytical(lat, ha, dec, zenith))
        zenith = np.degrees(zenith)
        dni = sky.dni(pd.Series(ghi), pd.Series(dhi), pd.Series(zenith)).fillna(0).values
        aoi = sky.aoi(s.tilt, s.azimuth, zenith, azimuth)
        light = dni * np.cos(np.radians(aoi)).clip(0) * np.nan_to_num(pvlib.iam.ashrae(aoi, 0.05)) + sky.isotropic(s.tilt, dhi) + sky.get_ground_diffuse(s.tilt, ghi, 0.2)
        kwh = pd.read_csv(DATA / "solar" / "energy" / f"{r['system']}.csv", index_col="day").kwh.dropna()
        days = [d[:10] for d in kwh.index if d[:4] == str(year)]
        by_sun = (when + pd.Timedelta(float(round(s.lon * 4)), "min")).strftime("%Y-%m-%d")
        for near in (None, True, False):
            x = SETTINGS["solar"][0] if near is None else settings("solar", rng, near)
            P0, gamma, Tn, Pa = x[0] * s.kw * 1000, x[1], x[2], x[3] * s.kw * 1000
            cell = pvlib.temperature.noct_sam(light, air, wind / 0.51, Tn, 0.0)  # it takes wind higher up and slows it by 0.51
            dc = pvlib.pvsystem.pvwatts_dc(light, cell, P0, gamma)
            ac = np.maximum(np.nan_to_num(pvlib.inverter.pvwatts(dc, Pa, 1.0, 1.0)), 0)
            jobs.append((f"{r['system']} {year}", x))
            theirs.append(pd.Series(ac / 2000).groupby(by_sun).sum().reindex(days).values)
    ours = fast("solar", jobs)
    rms, day = (max(f(a - b) / b.mean() for a, b in zip(ours, theirs) if b.any()) for f in (lambda d: np.sqrt(np.mean(d ** 2)), lambda d: np.max(np.abs(d))))
    print(f"solar, {note}: {len(jobs)} runs of one year on 24 systems, largest RMS gap to pvlib {rms:.1e} of a typical day, worst single day {day:.1e}")


rivers()
solar(math.radians(23.45), "pvlib as it is")
solar(0.4093, "pvlib with 23.45 degrees rounded to 0.4093 as in our list")
