"""Is every bug switched on as listed? A second program, built straight from bugs/bugs.csv, against the fast one.

python3 check_bugs.py racing|rivers|solar

The three simulators below hold no equations, only the steps around them. Each {place} is filled with the text of the
right or the wrong equation from bugs.csv, and Python runs the result. Every bug alone runs on 3 trial units, at the
untuned settings and at 2 random ones. Then 600 random sets of 2 to 7 bugs run at settings from anywhere within the limits.
"""
import csv
import math
import random
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
FAST = HERE / "target" / "release" / "jobs"
DATA = HERE.parent / "data"

RACING = """
def run(line, Cl, Cd, Fe, Fb, mu):
    rho, A, g, Crr, m = 1.225, 1.5, 9.81, 0.015, 798.0
    curve, length, at = line
    n = len(curve)
    speed = []
    for k in curve:
        try:
            {R05}
        except (ValueError, ZeroDivisionError):  # the wings hold the car at any speed
            vc = 200.0
        speed.append(max(0.1, min(200.0, vc)) if k >= 1e-9 else 200.0)
    {R03}
    for i in list(range(n)) * 2:
        v, k, ds = speed[i], curve[i], length[i]
        {R01}
        {R02}
        {R04}
        {R06}
        if Fy >= Fg * (1 - 1e-12):  # at the limit of a corner both are equal up to rounding
            Fx = 0.0
        else:
            {R07}
        {R08}
        check(Fl, Fd, Fg, Fy, Fx, a)
        try:
            {R09}
        except ValueError:  # it stops before the next point
            vn = 0.1
        speed[(i + 1) % n] = min(speed[(i + 1) % n], max(0.1, vn))
    for i in list(range(n - 1, -1, -1)) * 2:
        v, k, ds = speed[i], curve[i], length[i - 1]
        {R01}
        {R02}
        {R04}
        {R10}
        if Fy >= Fg * (1 - 1e-12):  # at the limit of a corner both are equal up to rounding
            Fx = 0.0
        else:
            {R11}
        {R12}
        check(Fl, Fd, Fg, Fy, Fx, a)
        try:
            {R13}
        except ValueError:
            vn = 0.1
        speed[i - 1] = min(speed[i - 1], max(0.1, vn))
    return [speed[int(a)] * (1 - w) + speed[int(b)] * w for a, b, w in at]
"""

RIVERS = """
def run(river, x1, x2, x3, x4):
    lat, days, scored = river
    size = 42
    arrived1, arrived2 = [0.0], [0.0]
    for t in range(1, size + 1):
        t = float(t)
        if t < x4:
            {W14}
            arrived1.append(H1)
        else:
            arrived1.append(1.0)
        if t < 2 * x4:
            {W15}
            arrived2.append(H2)
        else:
            arrived2.append(1.0)
    check(*arrived1, *arrived2)
    slow, fast = [0.0] * (len(days) + size), [0.0] * (len(days) + size)
    S, R, flow = 0.3 * x1, 0.5 * x3, []
    for i, (J, P, T) in enumerate(days):
        {W01}
        {W02}
        {W03}
        {W04}
        {W05}
        {W06}
        {W07}
        {W08}
        {W09}
        S = max(0.0, S1)
        {W10}
        {W11}
        S = max(0.0, S1)
        {W12}
        {W13}
        for j in range(size):
            slow[i + j] += U9 * (arrived1[j + 1] - arrived1[j])
            fast[i + j] += U1 * (arrived2[j + 1] - arrived2[j])
        Q9, Q1 = slow[i], fast[i]
        {W16}
        {W17}
        R = R1
        {W18}
        {W19}
        R = max(0.0, R1)
        {W20}
        {W21}
        check(dec, ws, dr, Ra, E, Pn, En, Ps, Es, S, Pc, Pr, Q9, Q1, F, Qr, R, Qd, Q)
        flow.append(sqrt(max(0.0, Q)))
    return [flow[i] for i in scored]
"""

SOLAR = """
def run(year, P0, gamma, Tn, Pa):
    lat, lon, tilt, az, rated, steps, days = year
    P0, Pa = P0 * rated, Pa * rated
    energy = [0.0] * days
    for n, t, GHI, DHI, Ta, w, day in steps:
        {P01}
        {P02}
        {P03}
        {P04}
        {P05}
        {P06}
        Ib = 0.0
        if cosz >= cos(88 * pi / 180):
            {P07}
        if cosi <= 0:
            cosi = K = 0.0
        else:
            {P08}
            K = max(0.0, K)
        {P09}
        {P10}
        {P11}
        {P12}
        {P13}
        check(dec, Et, ts, ha, cosz, cosi, Ib, K, Id, Ig, G, Tc, Pd)
        if Pd > 0:
            {P14}
            {P15}
            Pg = max(0.0, Pg)
            {P16}
            check(eta, Pg)
            energy[day] += dE / 1000
    return energy
"""


def check(*numbers):
    if not all(map(math.isfinite, numbers)):
        raise OverflowError


MATH = {n: getattr(math, n) for n in ("sin", "cos", "tan", "tanh", "sqrt", "pi")}
MATH |= dict(arccos=lambda x: math.acos(max(-1.0, min(1.0, x))), check=check)
BUGS = {}
for row in csv.DictReader(open(HERE.parent / "bugs" / "bugs.csv")):
    BUGS.setdefault(row["simulator"], {})[row["bug"]] = row


def slow(sim, bugs, unit, x):
    text = {"racing": RACING, "rivers": RIVERS, "solar": SOLAR}[sim]
    chosen = {r["place"]: r["right"] for r in BUGS[sim].values()} | {BUGS[sim][b]["place"]: BUGS[sim][b]["wrong"] for b in bugs}
    for place, equation in chosen.items():
        text = text.replace("{%s}" % place, equation)
    scope = dict(MATH)
    exec(text, scope)
    try:
        out = scope["run"](unit, *x)
        check(*out)
        return np.array(out)
    except (ValueError, ZeroDivisionError, OverflowError, TypeError):  # a root of a negative number, 1/0, too large
        return None


# the untuned settings, their limits, and the ones searched on a plain scale
SETTINGS = dict(
    racing=([2.8, 1.1, 11000, 25000, 1.55], [0.05, 0.01, 550, 2500, 0.5], [25, 8, 66000, 125000, 5], ()),
    rivers=([350, 0, 90, 1.7], [10, -20, 1, 0.5], [5000, 20, 1000, 20], (1,)),
    solar=([0.86, -0.0047, 45, 1 / 1.1], [0.1, -0.02, 20, 0.1], [10, 0, 100, 10], (1, 2)))


def settings(sim, rng, near):
    start, low, high, plain = SETTINGS[sim]
    x = []
    for i, (s, a, b) in enumerate(zip(start, low, high)):
        if i in plain:
            x.append(min(b, max(a, s + rng.uniform(-0.2, 0.2) * (b - a))) if near else rng.uniform(a, b))
        else:
            x.append(min(b, max(a, s * math.exp(rng.uniform(-0.7, 0.7)))) if near else math.exp(rng.uniform(math.log(a), math.log(b))))
    return x


def units(sim):
    """three trial units, as the second program needs them"""
    if sim == "racing":
        names = [r["name"] for r in csv.DictReader(open(DATA / "racing" / "2024" / "index.csv")) if r["rank"] == "1"][5::45][:3]
        names.sort()
        lines = subprocess.run([FAST, "lines", *names], capture_output=True, text=True, check=True).stdout.splitlines()
        out = {}
        for line in sorted(lines):
            name, *arrays = line.split("|")
            k, ds, at = (list(map(float, a.split())) for a in arrays)
            out[name] = k, ds, list(zip(at[::3], at[1::3], at[2::3]))
        return out
    if sim == "rivers":
        out = {}
        for r in [r for r in csv.DictReader(open(HERE.parent / "get_data" / "lists" / "rivers.csv")) if r["group"] == "trial"][2::9][:3]:
            year = int(r["years"].split()[7])
            rows = [d for d in csv.DictReader(open(DATA / "rivers" / f"{r['gauge']}.csv")) if year - 4 <= int(d["year"]) <= year]
            scored = [i for i, d in enumerate(rows) if int(d["year"]) == year and d["Q"]]
            out[f"{r['gauge']} {year}"] = math.radians(float(r["lat"])), [(float(d["J"]), float(d["P"]), float(d["T"])) for d in rows], scored
        return out
    import pandas as pd
    out = {}
    info = pd.read_csv(DATA / "solar" / "systems.csv", dtype={"system": str}).set_index("system")
    for r in [r for r in csv.DictReader(open(HERE.parent / "get_data" / "lists" / "solar.csv")) if r["group"].startswith("trial")][1::9][:3]:
        year, s = r["used"].split()[0], info.loc[r["system"]]
        z = np.load(DATA / "solar" / "sun" / f"{r['system']}_{year}.npz")
        when = pd.date_range(f"{year}-01-01", periods=len(z["ghi"]), freq="30min")
        kwh = pd.read_csv(DATA / "solar" / "energy" / f"{r['system']}.csv", index_col="day").kwh.dropna()
        kwh = kwh[kwh.index.str[:4] == year]
        number = {d[:10]: i for i, d in enumerate(kwh.index)}
        by_sun = (when + pd.Timedelta(float(round(s.lon * 4)), "min")).strftime("%Y-%m-%d")
        steps = [(float(w.dayofyear), w.hour + w.minute / 60, float(a), float(b), float(c), float(d), number[day])
                 for w, a, b, c, d, day in zip(when, z["ghi"], z["dhi"], z["air_temperature"], z["wind_speed"], by_sun) if day in number]
        out[f"{r['system']} {year}"] = (math.radians(s.lat), s.lon, math.radians(s.tilt), math.radians(s.azimuth - 180), s.kw * 1000, steps, len(number))
    return out


def one(job):
    sim, name, bugs, x = job
    return slow(sim, bugs, UNITS[name], x)


def main(sim):
    global UNITS
    UNITS = units(sim)
    names, rng = list(UNITS), random.Random(1405)
    jobs = [(sim, n, bugs, x) for bugs in [()] + [(b,) for b in BUGS[sim]] for n in names
            for x in (SETTINGS[sim][0], settings(sim, rng, True), settings(sim, rng, True))]
    alone = len(jobs)
    places = sorted({r["place"] for r in BUGS[sim].values()})
    for i in range(600):
        bugs = tuple(rng.choice([b for b in BUGS[sim] if b.startswith(p)]) for p in rng.sample(places, rng.randint(2, 7)))
        jobs.append((sim, names[i % 3], bugs, settings(sim, rng, i % 2 == 0)))
    text = "\n".join("|".join([s, n, " ".join(b), " ".join(map(repr, map(float, x)))]) for s, n, b, x in jobs)
    fast = subprocess.run([FAST], input=text, stdout=subprocess.PIPE, text=True, check=True).stdout.splitlines()
    with ProcessPoolExecutor(4) as pool:
        second = list(pool.map(one, jobs, chunksize=20))
    size = max(np.mean(second[0]), 1e-9)
    gaps, failed, wrong = [], 0, []
    for job, a, b in zip(jobs, fast, second):
        if (a == "failed") != (b is None):
            wrong.append(job)
            gaps.append(np.nan)
        elif b is None:
            failed += 1
            gaps.append(0.0)
        else:
            gaps.append(np.max(np.abs(np.array(a.split(), float) - b)) / max(size, np.max(np.abs(b))))
    # some broken simulators magnify the last digit of a setting so much that no two programs can agree on them
    touchy = []
    for i, job in enumerate(jobs):
        if gaps[i] > 1e-9:
            again = [slow(sim, job[2], UNITS[job[1]], [v * (1 + e) for v in job[3]]) for e in (1e-14, -1e-14, 1e-13, -1e-13)]
            if any(b is not None and np.max(np.abs(b - second[i])) / size > gaps[i] / 10 for b in again):
                touchy.append((job[2], gaps[i]))
                gaps[i] = 0.0
    print(f"{sim}: {len(BUGS[sim])} bugs alone, {alone} runs, largest gap {np.nanmax(gaps[:alone]):.0e} of the signal")
    print(f"{sim}: random sets of 2 to 7 bugs, {len(jobs) - alone} runs, largest gap {np.nanmax(gaps[alone:]):.0e} of the signal")
    for bugs, g in touchy:
        print(f"    unstable: {' '.join(bugs)}, gap {g:.0e}")
    print(f"{sim}: runs that fail in both programs {failed}, in one only {len(wrong)}, too unstable to compare {len(touchy)}")
    for job, g in sorted(zip(jobs, gaps), key=lambda z: -np.nan_to_num(z[1], nan=9))[:5]:
        if not g < 1e-8:
            print("   ", g, job[1:])


if __name__ == "__main__":
    main(sys.argv[1])
