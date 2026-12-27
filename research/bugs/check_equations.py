"""Are the equations in equations.txt right? Compares them with independent libraries, largest gap for each.

Solar against pvlib, evaporation against pyet, GR4J against hydrogr. The racing equations are apex-14's own and are
checked against its code in phase 5. Needs numpy pandas pvlib pyet hydrogr.
"""
import math

import numpy as np
import pandas as pd
import pvlib
import pyet
from hydrogr import InputDataHandler, ModelGr4j

import make_bugs

MATH = dict(sin=np.sin, cos=np.cos, tan=np.tan, tanh=np.tanh, sqrt=np.sqrt, pi=math.pi, arccos=np.arccos,
            max=np.maximum, min=np.minimum)
EQUATIONS = {}
for line in (make_bugs.HERE / "equations.txt").read_text().splitlines():
    if line and not line.startswith("#"):
        part = line.split(" | ")
        EQUATIONS[part[1]] = make_bugs.show(make_bugs.parse(part[3])[0])


def work(place, **known):
    """work out one equation, or both if the line holds two"""
    names = [e.split("=", 1) for e in EQUATIONS[place].split(";")]
    env = {**MATH, **known}
    for name, right in names:
        env[name.strip()] = eval(right.strip(), {}, env)
    found = [env[name.strip()] for name, _ in names]
    return found if len(found) > 1 else found[0]


def gap(what, ours, theirs):
    print(f"{what:42} {np.max(np.abs(np.asarray(ours) - np.asarray(theirs))):.1e}   (typical value {np.mean(np.abs(theirs)):.3g})")


rng, rad = np.random.default_rng(0), np.radians
sun, sky = pvlib.solarposition, pvlib.irradiance

# solar, one year of half hours at 40 N 100 W
when = pd.date_range("2019-01-01", "2019-12-31 23:30", freq="30min", tz="UTC")
n, hour, lat, lon = when.dayofyear.values.astype(float), (when.hour + when.minute / 60).values, 40.0, -100.0
dec = work("P01", n=n)
gap("P01 declination, radians", dec, sun.declination_cooper69(n))
Et = work("P02", n=n)[1]
gap("P02 equation of time, minutes", Et, sun.equation_of_time_pvcdrom(n))
ha = work("P04", ts=work("P03", t=hour, lon=lon, Et=Et))
hp = rad((sun.hour_angle(when, lon, Et) + 180) % 360 - 180)
gap("P03 P04 hour angle, sine", np.sin(ha), np.sin(hp))
zenith = sun.solar_zenith_analytical(rad(lat), hp, dec)
gap("P05 height of the sun, cosine", work("P05", lat=rad(lat), dec=dec, ha=ha), np.cos(zenith))
azimuth, up = np.degrees(sun.solar_azimuth_analytical(rad(lat), hp, dec, zenith)), np.cos(zenith) > 0.02
for tilt, az in ((25, 180), (30, 230), (15, 95)):
    ours = work("P06", lat=rad(lat), dec=dec, ha=ha, tilt=rad(tilt), az=rad(az - 180))
    gap(f"P06 sun on a panel tilted {tilt} facing {az}, cosine", ours[up], sky.aoi_projection(tilt, az, np.degrees(zenith), azimuth)[up])
angle, ghi, dhi = np.linspace(0, 80, 50), rng.uniform(0, 900, 50), rng.uniform(0, 400, 50)
air, wind = rng.uniform(-5, 35, 50), rng.uniform(0, 10, 50)
gap("P08 share not reflected", work("P08", cosi=np.cos(rad(angle))), pvlib.iam.ashrae(angle, 0.05))
gap("P09 light from the sky, W/m2", work("P09", DHI=dhi, tilt=rad(25)), sky.isotropic(25, dhi))
gap("P10 light from the ground, W/m2", work("P10", GHI=ghi, tilt=rad(25)), sky.get_ground_diffuse(25, ghi, 0.2))
gap("P12 panel temperature at 1 m/s wind, C", work("P12", Ta=air, Tn=45.0, G=ghi, w=1.0), pvlib.temperature.ross(ghi, air, 45.0))
Tc = work("P12", Ta=air, Tn=45.0, G=ghi, w=wind)
Pd = work("P13", P0=5000.0, G=ghi, gamma=-0.004, Tc=Tc)
gap("P13 power from the panels, W", Pd, pvlib.pvsystem.pvwatts_dc(ghi, Tc, 5000.0, -0.004))
Pg = work("P15", eta=work("P14", Pd=Pd, Pa=4000.0)[1], Pd=Pd, Pa=4000.0)
gap("P14 P15 power to the grid, W", np.maximum(Pg, 0), np.maximum(pvlib.inverter.pvwatts(Pd, 4000.0, 1.0, 1.0), 0))

# evaporation at 38 N. pyet lets the latent heat change a little with temperature, we use the usual 2.45
J, days, lat = np.arange(1, 366.0), pd.date_range("2019-01-01", periods=365), rad(38.0)
dec = work("W01", J=J)
Ra = work("W04", dr=work("W03", J=J), ws=work("W02", lat=lat, dec=dec), lat=lat, dec=dec)
gap("W01-W04 sunlight above the air, MJ/m2", Ra, np.asarray(pyet.extraterrestrial_r(days, lat)).ravel())
T = pd.Series(rng.uniform(-10, 30, 365), days)
gap("W05 potential evaporation, mm", work("W05", Ra=Ra, T=T.values), np.asarray(pyet.oudin(T, lat=lat)).ravel())


def gr4j(P, E, x1, x2, x3, x4):
    """a full GR4J run using nothing but the listed equations"""
    size = int(np.ceil(2 * x4)) + 1
    h1 = [0.0] + [1.0 if t >= x4 else work("W14", t=t, x4=x4) for t in range(1, size + 1)]
    h2 = [0.0] + [1.0 if t >= 2 * x4 else work("W15", t=t, x4=x4) for t in range(1, size + 1)]
    S, R, slow, fast, flow = 0.3 * x1, 0.5 * x3, np.zeros(len(P) + size), np.zeros(len(P) + size), []
    for i in range(len(P)):
        Pn, En = work("W06", P=P[i], E=E[i])
        Ps, Es = work("W07", x1=x1, S=S, Pn=Pn), work("W08", x1=x1, S=S, En=En)
        S = work("W09", S=S, Ps=Ps, Es=Es)
        Pc = work("W10", S=S, x1=x1)
        S = work("W11", S=S, Pc=Pc)
        U9, U1 = work("W13", Pr=work("W12", Pc=Pc, Pn=Pn, Ps=Ps))
        slow[i:i + size] += U9 * np.diff(h1)
        fast[i:i + size] += U1 * np.diff(h2)
        F = work("W16", x2=x2, R=R, x3=x3)
        R = work("W17", R=R, Q9=slow[i], F=F)
        Qr = work("W18", R=R, x3=x3)
        R = work("W19", R=R, Qr=Qr)
        flow.append(work("W21", Qr=Qr, Qd=work("W20", Q1=fast[i], F=F)))
    return np.array(flow)


P = np.where(rng.random(900) < 0.35, rng.gamma(0.8, 12, 900), 0)
E = np.clip(3 + 2 * np.sin(np.arange(900) / 58) + rng.normal(0, 0.4, 900), 0, None)
data = pd.DataFrame(dict(date=pd.date_range("2000-01-01", periods=900), precipitation=P, evapotranspiration=E,
                         temperature=15.0, flow_mm=1.0)).set_index("date", drop=False)
for x in ((350.0, -1.0, 90.0, 1.7), (900.0, 0.8, 40.0, 3.4)):
    theirs = ModelGr4j(dict(zip(("X1", "X2", "X3", "X4"), x))).run(InputDataHandler(ModelGr4j, data).data)["flow"].values
    gap(f"W06-W21 river flow with x = {x}, mm", gr4j(P, E, *x)[500:], theirs[500:])
