# The planted bugs

Written by `make_bugs.py` from `equations.txt`. Do not edit by hand.

| Simulator | Places | Sign | Missing | Number | Unit | All | A setting can cancel it |
|---|---|---|---|---|---|---|---|
| racing | 13 | 10 | 14 | 36 | 18 | 78 | 3 |
| rivers | 21 | 30 | 27 | 48 | 30 | 135 | 0 |
| solar | 16 | 26 | 28 | 52 | 24 | 130 | 16 |
| **all** | 50 | 66 | 69 | 136 | 72 | 343 | 19 |

## Racing

### R01 downforce

`Fl = 0.5*rho*A * Cl * v**2`

From car_params.rs downforce.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R01-N1 | number | 0.5*rho*A doubled | `Fl = (2*0.5*rho*A) * Cl * v**2` |
| R01-N2 | number | 0.5*rho*A halved | `Fl = (0.5*rho*A/2) * Cl * v**2` |
| R01-N3 | number | 2 becomes 4 | `Fl = 0.5*rho*A * Cl * v**4` |
| R01-N4 | number | 2 becomes 1 | `Fl = 0.5*rho*A * Cl * v**1` |
| R01-U1 | unit | v: km/h taken for m/s | `Fl = 0.5*rho*A * Cl * (3.6*v)**2` |

### R02 drag

`Fd = 0.5*rho*A * Cd * v**2`

From car_params.rs drag_force.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R02-N1 | number | 0.5*rho*A doubled (cancelled by tuning drag) | `Fd = (2*0.5*rho*A) * Cd * v**2` |
| R02-N2 | number | 0.5*rho*A halved (cancelled by tuning drag) | `Fd = (0.5*rho*A/2) * Cd * v**2` |
| R02-N3 | number | 2 becomes 4 | `Fd = 0.5*rho*A * Cd * v**4` |
| R02-N4 | number | 2 becomes 1 | `Fd = 0.5*rho*A * Cd * v**1` |
| R02-U1 | unit | v: km/h taken for m/s (cancelled by tuning drag) | `Fd = 0.5*rho*A * Cd * (3.6*v)**2` |

### R03 rolling resistance

`Fr = Crr*g * m`

From car_params.rs rolling_resistance_force.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R03-N1 | number | Crr*g doubled | `Fr = (2*Crr*g) * m` |
| R03-N2 | number | Crr*g halved | `Fr = (Crr*g/2) * m` |
| R03-U1 | unit | m: pounds taken for kilograms | `Fr = Crr*g * (2.205*m)` |

### R04 grip limit

`Fg = mu * (m*g + Fl)`

From car_params.rs max_grip_force.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R04-S1 | sign | + becomes - in front of Fl | `Fg = mu * (m*g - Fl)` |
| R04-M1 | missing | + Fl left out | `Fg = mu * (m*g)` |
| R04-N1 | number | g doubled | `Fg = mu * (m*(2*g) + Fl)` |
| R04-N2 | number | g halved | `Fg = mu * (m*(g/2) + Fl)` |
| R04-U1 | unit | m: pounds taken for kilograms | `Fg = mu * ((2.205*m)*g + Fl)` |

### R05 fastest speed in a corner

`vc = sqrt(mu*m*g / (m*k - mu*0.5*rho*A*Cl))`

From qss.rs cornering_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R05-S1 | sign | - becomes + in front of mu*0.5*rho*A*Cl | `vc = sqrt(mu*m*g / (m*k + mu*0.5*rho*A*Cl))` |
| R05-M1 | missing | - mu*0.5*rho*A*Cl left out | `vc = sqrt(mu*m*g / (m*k))` |
| R05-N1 | number | g doubled | `vc = sqrt(mu*m*(2*g) / (m*k - mu*0.5*rho*A*Cl))` |
| R05-N2 | number | g halved | `vc = sqrt(mu*m*(g/2) / (m*k - mu*0.5*rho*A*Cl))` |
| R05-N3 | number | 0.5*rho*A doubled | `vc = sqrt(mu*m*g / (m*k - mu*(2*0.5*rho*A)*Cl))` |
| R05-N4 | number | 0.5*rho*A halved | `vc = sqrt(mu*m*g / (m*k - mu*(0.5*rho*A/2)*Cl))` |
| R05-U1 | unit | m: pounds taken for kilograms | `vc = sqrt(mu*(2.205*m)*g / ((2.205*m)*k - mu*0.5*rho*A*Cl))` |
| R05-U2 | unit | k: per foot taken for per metre | `vc = sqrt(mu*m*g / (m*(k/3.281) - mu*0.5*rho*A*Cl))` |

### R06 sideways force, driving

`Fy = m * v**2 * k`

From qss.rs forward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R06-N1 | number | 2 becomes 4 | `Fy = m * v**4 * k` |
| R06-N2 | number | 2 becomes 1 | `Fy = m * v**1 * k` |
| R06-U1 | unit | m: pounds taken for kilograms | `Fy = (2.205*m) * v**2 * k` |
| R06-U2 | unit | v: km/h taken for m/s | `Fy = m * (3.6*v)**2 * k` |
| R06-U3 | unit | k: per foot taken for per metre | `Fy = m * v**2 * (k/3.281)` |

### R07 grip left for driving

`Fx = sqrt(Fg**2 - Fy**2)`

From qss.rs forward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R07-S1 | sign | - becomes + in front of Fy**2 | `Fx = sqrt(Fg**2 + Fy**2)` |
| R07-M1 | missing | - Fy**2 left out | `Fx = sqrt(Fg**2)` |
| R07-N1 | number | 2 becomes 4 | `Fx = sqrt(Fg**4 - Fy**2)` |
| R07-N2 | number | 2 becomes 1 | `Fx = sqrt(Fg**1 - Fy**2)` |
| R07-N3 | number | 2 becomes 4 | `Fx = sqrt(Fg**2 - Fy**4)` |
| R07-N4 | number | 2 becomes 1 | `Fx = sqrt(Fg**2 - Fy**1)` |

### R08 driving force balance

`a = (min(Fx, Fe) - Fd - Fr) / m`

From qss.rs forward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R08-S1 | sign | - becomes + in front of Fd | `a = (min(Fx, Fe) + Fd - Fr) / m` |
| R08-S2 | sign | - becomes + in front of Fr | `a = (min(Fx, Fe) - Fd + Fr) / m` |
| R08-M1 | missing | - Fd left out | `a = (min(Fx, Fe) - Fr) / m` |
| R08-M2 | missing | - Fr left out | `a = (min(Fx, Fe) - Fd) / m` |
| R08-M3 | missing | limit Fx left out | `a = (Fe - Fd - Fr) / m` |
| R08-M4 | missing | limit Fe left out | `a = (Fx - Fd - Fr) / m` |
| R08-U1 | unit | m: pounds taken for kilograms | `a = (min(Fx, Fe) - Fd - Fr) / (2.205*m)` |

### R09 speed one step ahead

`vn = sqrt(v**2 + 2*a*ds)`

From qss.rs forward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R09-S1 | sign | + becomes - in front of 2*a*ds | `vn = sqrt(v**2 - 2*a*ds)` |
| R09-M1 | missing | + 2*a*ds left out | `vn = sqrt(v**2)` |
| R09-N1 | number | 2 becomes 4 | `vn = sqrt(v**4 + 2*a*ds)` |
| R09-N2 | number | 2 becomes 1 | `vn = sqrt(v**1 + 2*a*ds)` |
| R09-N3 | number | 2 becomes 4 | `vn = sqrt(v**2 + 4*a*ds)` |
| R09-N4 | number | 2 becomes 1 | `vn = sqrt(v**2 + 1*a*ds)` |
| R09-U1 | unit | v: km/h taken for m/s | `vn = sqrt((3.6*v)**2 + 2*a*ds)` |
| R09-U2 | unit | ds: feet taken for metres | `vn = sqrt(v**2 + 2*a*(3.281*ds))` |

### R10 sideways force, braking

`Fy = m * v**2 * k`

From qss.rs backward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R10-N1 | number | 2 becomes 4 | `Fy = m * v**4 * k` |
| R10-N2 | number | 2 becomes 1 | `Fy = m * v**1 * k` |
| R10-U1 | unit | m: pounds taken for kilograms | `Fy = (2.205*m) * v**2 * k` |
| R10-U2 | unit | v: km/h taken for m/s | `Fy = m * (3.6*v)**2 * k` |
| R10-U3 | unit | k: per foot taken for per metre | `Fy = m * v**2 * (k/3.281)` |

### R11 grip left for braking

`Fx = sqrt(Fg**2 - Fy**2)`

From qss.rs backward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R11-S1 | sign | - becomes + in front of Fy**2 | `Fx = sqrt(Fg**2 + Fy**2)` |
| R11-M1 | missing | - Fy**2 left out | `Fx = sqrt(Fg**2)` |
| R11-N1 | number | 2 becomes 4 | `Fx = sqrt(Fg**4 - Fy**2)` |
| R11-N2 | number | 2 becomes 1 | `Fx = sqrt(Fg**1 - Fy**2)` |
| R11-N3 | number | 2 becomes 4 | `Fx = sqrt(Fg**2 - Fy**4)` |
| R11-N4 | number | 2 becomes 1 | `Fx = sqrt(Fg**2 - Fy**1)` |

### R12 braking force balance

`a = (min(Fx, Fb) + Fd + Fr) / m`

From qss.rs backward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R12-S1 | sign | + becomes - in front of Fd | `a = (min(Fx, Fb) - Fd + Fr) / m` |
| R12-S2 | sign | + becomes - in front of Fr | `a = (min(Fx, Fb) + Fd - Fr) / m` |
| R12-M1 | missing | + Fd left out | `a = (min(Fx, Fb) + Fr) / m` |
| R12-M2 | missing | + Fr left out | `a = (min(Fx, Fb) + Fd) / m` |
| R12-M3 | missing | limit Fx left out | `a = (Fb + Fd + Fr) / m` |
| R12-M4 | missing | limit Fb left out | `a = (Fx + Fd + Fr) / m` |
| R12-U1 | unit | m: pounds taken for kilograms | `a = (min(Fx, Fb) + Fd + Fr) / (2.205*m)` |

### R13 speed one step back

`vn = sqrt(v**2 + 2*a*ds)`

From qss.rs backward_speed.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| R13-S1 | sign | + becomes - in front of 2*a*ds | `vn = sqrt(v**2 - 2*a*ds)` |
| R13-M1 | missing | + 2*a*ds left out | `vn = sqrt(v**2)` |
| R13-N1 | number | 2 becomes 4 | `vn = sqrt(v**4 + 2*a*ds)` |
| R13-N2 | number | 2 becomes 1 | `vn = sqrt(v**1 + 2*a*ds)` |
| R13-N3 | number | 2 becomes 4 | `vn = sqrt(v**2 + 4*a*ds)` |
| R13-N4 | number | 2 becomes 1 | `vn = sqrt(v**2 + 1*a*ds)` |
| R13-U1 | unit | v: km/h taken for m/s | `vn = sqrt((3.6*v)**2 + 2*a*ds)` |
| R13-U2 | unit | ds: feet taken for metres | `vn = sqrt(v**2 + 2*a*(3.281*ds))` |

## Rivers

### W01 sun's declination

`dec = 0.409 * sin(2*pi/365*J - 1.39)`

From Allen et al. 1998, eq. 24.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W01-S1 | sign | - becomes + in front of 1.39 | `dec = 0.409 * sin(2*pi/365*J + 1.39)` |
| W01-M1 | missing | - 1.39 left out | `dec = 0.409 * sin(2*pi/365*J)` |
| W01-N1 | number | 0.409 becomes 0.818 | `dec = 0.818 * sin(2*pi/365*J - 1.39)` |
| W01-N2 | number | 0.409 becomes 0.2045 | `dec = 0.2045 * sin(2*pi/365*J - 1.39)` |
| W01-N3 | number | 2*pi/365 doubled | `dec = 0.409 * sin((2*2*pi/365)*J - 1.39)` |
| W01-N4 | number | 2*pi/365 halved | `dec = 0.409 * sin((2*pi/365/2)*J - 1.39)` |
| W01-N5 | number | 1.39 becomes 2.78 | `dec = 0.409 * sin(2*pi/365*J - 2.78)` |
| W01-N6 | number | 1.39 becomes 0.695 | `dec = 0.409 * sin(2*pi/365*J - 0.695)` |

### W02 sunset angle

`ws = arccos(-tan(lat)*tan(dec))`

From Allen et al. 1998, eq. 25.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W02-S1 | sign | - becomes + in front of the expression | `ws = arccos(tan(lat)*tan(dec))` |
| W02-U1 | unit | lat: degrees taken for radians | `ws = arccos(-tan((57.3*lat))*tan(dec))` |
| W02-U2 | unit | dec: degrees taken for radians | `ws = arccos(-tan(lat)*tan((57.3*dec)))` |

### W03 distance to the sun

`dr = 1 + 0.033*cos(2*pi/365*J)`

From Allen et al. 1998, eq. 23.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W03-S1 | sign | + becomes - in front of 0.033*cos(2*pi/365*J) | `dr = 1 - 0.033*cos(2*pi/365*J)` |
| W03-M1 | missing | + 0.033*cos(2*pi/365*J) left out | `dr = 1` |
| W03-N1 | number | 0.033 becomes 0.066 | `dr = 1 + 0.066*cos(2*pi/365*J)` |
| W03-N2 | number | 0.033 becomes 0.0165 | `dr = 1 + 0.0165*cos(2*pi/365*J)` |
| W03-N3 | number | 2*pi/365 doubled | `dr = 1 + 0.033*cos((2*2*pi/365)*J)` |
| W03-N4 | number | 2*pi/365 halved | `dr = 1 + 0.033*cos((2*pi/365/2)*J)` |

### W04 sunlight above the atmosphere

`Ra = 37.6 * dr * (ws*sin(lat)*sin(dec) + cos(lat)*cos(dec)*sin(ws))`

From Allen et al. 1998, eq. 21.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W04-S1 | sign | + becomes - in front of cos(lat)*cos(dec)*sin(ws) | `Ra = 37.6 * dr * (ws*sin(lat)*sin(dec) - cos(lat)*cos(dec)*sin(ws))` |
| W04-M1 | missing | + cos(lat)*cos(dec)*sin(ws) left out | `Ra = 37.6 * dr * (ws*sin(lat)*sin(dec))` |
| W04-N1 | number | 37.6 becomes 75.2 | `Ra = 75.2 * dr * (ws*sin(lat)*sin(dec) + cos(lat)*cos(dec)*sin(ws))` |
| W04-N2 | number | 37.6 becomes 18.8 | `Ra = 18.8 * dr * (ws*sin(lat)*sin(dec) + cos(lat)*cos(dec)*sin(ws))` |
| W04-U1 | unit | ws: degrees taken for radians | `Ra = 37.6 * dr * ((57.3*ws)*sin(lat)*sin(dec) + cos(lat)*cos(dec)*sin((57.3*ws)))` |
| W04-U2 | unit | lat: degrees taken for radians | `Ra = 37.6 * dr * (ws*sin((57.3*lat))*sin(dec) + cos((57.3*lat))*cos(dec)*sin(ws))` |
| W04-U3 | unit | dec: degrees taken for radians | `Ra = 37.6 * dr * (ws*sin(lat)*sin((57.3*dec)) + cos(lat)*cos((57.3*dec))*sin(ws))` |

### W05 potential evaporation

`E = max(0, Ra*(T + 5) / (2.45*100))`

From Oudin et al. 2005.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W05-S1 | sign | + becomes - in front of 5 | `E = max(0, Ra*(T - 5) / (2.45*100))` |
| W05-M1 | missing | + 5 left out | `E = max(0, Ra*(T) / (2.45*100))` |
| W05-N1 | number | 5 becomes 10 | `E = max(0, Ra*(T + 10) / (2.45*100))` |
| W05-N2 | number | 5 becomes 2.5 | `E = max(0, Ra*(T + 2.5) / (2.45*100))` |
| W05-N3 | number | 2.45*100 doubled | `E = max(0, Ra*(T + 5) / ((2*2.45*100)))` |
| W05-N4 | number | 2.45*100 halved | `E = max(0, Ra*(T + 5) / ((2.45*100/2)))` |
| W05-U1 | unit | Ra: kilowatt hours taken for megajoules | `E = max(0, (Ra/3.6)*(T + 5) / (2.45*100))` |
| W05-U2 | unit | T: fahrenheit taken for celsius | `E = max(0, Ra*((1.8*T+32) + 5) / (2.45*100))` |

### W06 net rain and net demand

`Pn = max(0, P - E); En = max(0, E - P)`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W06-S1 | sign | - becomes + in front of E | `Pn = max(0, P + E); En = max(0, E - P)` |
| W06-S2 | sign | - becomes + in front of P | `Pn = max(0, P - E); En = max(0, E + P)` |
| W06-M1 | missing | - E left out | `Pn = max(0, P); En = max(0, E - P)` |
| W06-M2 | missing | - P left out | `Pn = max(0, P - E); En = max(0, E)` |
| W06-U1 | unit | P: inches taken for millimetres | `Pn = max(0, (P/25.4) - E); En = max(0, E - (P/25.4))` |
| W06-U2 | unit | E: inches taken for millimetres | `Pn = max(0, P - (E/25.4)); En = max(0, (E/25.4) - P)` |

### W07 rain into the soil store

`Ps = x1*(1 - (S/x1)**2)*tanh(Pn/x1) / (1 + S/x1*tanh(Pn/x1))`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W07-S1 | sign | - becomes + in front of (S/x1)**2 | `Ps = x1*(1 + (S/x1)**2)*tanh(Pn/x1) / (1 + S/x1*tanh(Pn/x1))` |
| W07-S2 | sign | + becomes - in front of S/x1*tanh(Pn/x1) | `Ps = x1*(1 - (S/x1)**2)*tanh(Pn/x1) / (1 - S/x1*tanh(Pn/x1))` |
| W07-M1 | missing | - (S/x1)**2 left out | `Ps = x1*(1)*tanh(Pn/x1) / (1 + S/x1*tanh(Pn/x1))` |
| W07-M2 | missing | + S/x1*tanh(Pn/x1) left out | `Ps = x1*(1 - (S/x1)**2)*tanh(Pn/x1) / (1)` |
| W07-N1 | number | 2 becomes 4 | `Ps = x1*(1 - (S/x1)**4)*tanh(Pn/x1) / (1 + S/x1*tanh(Pn/x1))` |
| W07-N2 | number | 2 becomes 1 | `Ps = x1*(1 - (S/x1)**1)*tanh(Pn/x1) / (1 + S/x1*tanh(Pn/x1))` |
| W07-U1 | unit | S: inches taken for millimetres | `Ps = x1*(1 - ((S/25.4)/x1)**2)*tanh(Pn/x1) / (1 + (S/25.4)/x1*tanh(Pn/x1))` |
| W07-U2 | unit | Pn: inches taken for millimetres | `Ps = x1*(1 - (S/x1)**2)*tanh((Pn/25.4)/x1) / (1 + S/x1*tanh((Pn/25.4)/x1))` |

### W08 evaporation from the soil store

`Es = S*(2 - S/x1)*tanh(En/x1) / (1 + (1 - S/x1)*tanh(En/x1))`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W08-S1 | sign | - becomes + in front of S/x1 | `Es = S*(2 + S/x1)*tanh(En/x1) / (1 + (1 - S/x1)*tanh(En/x1))` |
| W08-S2 | sign | + becomes - in front of (1 - S/x1)*tanh(En/x1) | `Es = S*(2 - S/x1)*tanh(En/x1) / (1 - (1 - S/x1)*tanh(En/x1))` |
| W08-S3 | sign | - becomes + in front of S/x1 | `Es = S*(2 - S/x1)*tanh(En/x1) / (1 + (1 + S/x1)*tanh(En/x1))` |
| W08-M1 | missing | - S/x1 left out | `Es = S*(2)*tanh(En/x1) / (1 + (1 - S/x1)*tanh(En/x1))` |
| W08-M2 | missing | + (1 - S/x1)*tanh(En/x1) left out | `Es = S*(2 - S/x1)*tanh(En/x1) / (1)` |
| W08-M3 | missing | - S/x1 left out | `Es = S*(2 - S/x1)*tanh(En/x1) / (1 + (1)*tanh(En/x1))` |
| W08-N1 | number | 2 becomes 4 | `Es = S*(4 - S/x1)*tanh(En/x1) / (1 + (1 - S/x1)*tanh(En/x1))` |
| W08-N2 | number | 2 becomes 1 | `Es = S*(1 - S/x1)*tanh(En/x1) / (1 + (1 - S/x1)*tanh(En/x1))` |
| W08-U1 | unit | S: inches taken for millimetres | `Es = (S/25.4)*(2 - (S/25.4)/x1)*tanh(En/x1) / (1 + (1 - (S/25.4)/x1)*tanh(En/x1))` |
| W08-U2 | unit | En: inches taken for millimetres | `Es = S*(2 - S/x1)*tanh((En/25.4)/x1) / (1 + (1 - S/x1)*tanh((En/25.4)/x1))` |

### W09 soil store after rain

`S1 = S + Ps - Es`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W09-S1 | sign | + becomes - in front of Ps | `S1 = S - Ps - Es` |
| W09-S2 | sign | - becomes + in front of Es | `S1 = S + Ps + Es` |
| W09-M1 | missing | + Ps left out | `S1 = S - Es` |
| W09-M2 | missing | - Es left out | `S1 = S + Ps` |
| W09-U1 | unit | Ps: inches taken for millimetres | `S1 = S + (Ps/25.4) - Es` |
| W09-U2 | unit | Es: inches taken for millimetres | `S1 = S + Ps - (Es/25.4)` |

### W10 leak from the soil store

`Pc = S*(1 - (1 + (4/9*S/x1)**4)**(-0.25))`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W10-S1 | sign | - becomes + in front of (1 + (4/9*S/x1)**4)**(-0.25) | `Pc = S*(1 + (1 + (4/9*S/x1)**4)**(-0.25))` |
| W10-S2 | sign | + becomes - in front of (4/9*S/x1)**4 | `Pc = S*(1 - (1 - (4/9*S/x1)**4)**(-0.25))` |
| W10-S3 | sign | - becomes + in front of the expression | `Pc = S*(1 - (1 + (4/9*S/x1)**4)**(0.25))` |
| W10-M1 | missing | - (1 + (4/9*S/x1)**4)**(-0.25) left out | `Pc = S*(1)` |
| W10-M2 | missing | + (4/9*S/x1)**4 left out | `Pc = S*(1 - (1)**(-0.25))` |
| W10-N1 | number | 4/9 doubled | `Pc = S*(1 - (1 + ((2*4/9)*S/x1)**4)**(-0.25))` |
| W10-N2 | number | 4/9 halved | `Pc = S*(1 - (1 + ((4/9/2)*S/x1)**4)**(-0.25))` |
| W10-N3 | number | 4 becomes 8 | `Pc = S*(1 - (1 + (4/9*S/x1)**8)**(-0.25))` |
| W10-N4 | number | 4 becomes 2 | `Pc = S*(1 - (1 + (4/9*S/x1)**2)**(-0.25))` |
| W10-N5 | number | 0.25 becomes 0.5 | `Pc = S*(1 - (1 + (4/9*S/x1)**4)**(-0.5))` |
| W10-N6 | number | 0.25 becomes 0.125 | `Pc = S*(1 - (1 + (4/9*S/x1)**4)**(-0.125))` |
| W10-U1 | unit | S: inches taken for millimetres | `Pc = (S/25.4)*(1 - (1 + (4/9*(S/25.4)/x1)**4)**(-0.25))` |

### W11 soil store after the leak

`S1 = S - Pc`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W11-S1 | sign | - becomes + in front of Pc | `S1 = S + Pc` |
| W11-M1 | missing | - Pc left out | `S1 = S` |
| W11-U1 | unit | Pc: inches taken for millimetres | `S1 = S - (Pc/25.4)` |

### W12 water on its way to the river

`Pr = Pc + (Pn - Ps)`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W12-S1 | sign | + becomes - in front of (Pn - Ps) | `Pr = Pc - (Pn - Ps)` |
| W12-S2 | sign | - becomes + in front of Ps | `Pr = Pc + (Pn + Ps)` |
| W12-M1 | missing | + (Pn - Ps) left out | `Pr = Pc` |
| W12-M2 | missing | - Ps left out | `Pr = Pc + (Pn)` |
| W12-U1 | unit | Pc: inches taken for millimetres | `Pr = (Pc/25.4) + (Pn - Ps)` |
| W12-U2 | unit | Pn: inches taken for millimetres | `Pr = Pc + ((Pn/25.4) - Ps)` |
| W12-U3 | unit | Ps: inches taken for millimetres | `Pr = Pc + (Pn - (Ps/25.4))` |

### W13 slow and fast share

`U9 = 0.9*Pr; U1 = 0.1*Pr`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W13-N1 | number | 0.9 becomes 1.8 | `U9 = 1.8*Pr; U1 = 0.1*Pr` |
| W13-N2 | number | 0.9 becomes 0.45 | `U9 = 0.45*Pr; U1 = 0.1*Pr` |
| W13-N3 | number | 0.1 becomes 0.2 | `U9 = 0.9*Pr; U1 = 0.2*Pr` |
| W13-N4 | number | 0.1 becomes 0.05 | `U9 = 0.9*Pr; U1 = 0.05*Pr` |
| W13-U1 | unit | Pr: inches taken for millimetres | `U9 = 0.9*(Pr/25.4); U1 = 0.1*(Pr/25.4)` |

### W14 delay of the slow share

`H1 = (t/x4)**2.5`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W14-N1 | number | 2.5 becomes 5 | `H1 = (t/x4)**5` |
| W14-N2 | number | 2.5 becomes 1.25 | `H1 = (t/x4)**1.25` |

### W15 delay of the fast share

`H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 - t/x4)**2.5`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W15-S1 | sign | - becomes + in front of 0.5*(2 - t/x4)**2.5 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 + 0.5*(2 - t/x4)**2.5` |
| W15-S2 | sign | - becomes + in front of t/x4 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 + t/x4)**2.5` |
| W15-M1 | missing | - 0.5*(2 - t/x4)**2.5 left out | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1` |
| W15-M2 | missing | - t/x4 left out | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2)**2.5` |
| W15-N1 | number | 0.5 becomes 1 | `H2 = 1*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 - t/x4)**2.5` |
| W15-N2 | number | 0.5 becomes 0.25 | `H2 = 0.25*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 - t/x4)**2.5` |
| W15-N3 | number | 2.5 becomes 5 | `H2 = 0.5*(t/x4)**5 if t <= x4 else 1 - 0.5*(2 - t/x4)**2.5` |
| W15-N4 | number | 2.5 becomes 1.25 | `H2 = 0.5*(t/x4)**1.25 if t <= x4 else 1 - 0.5*(2 - t/x4)**2.5` |
| W15-N5 | number | 0.5 becomes 1 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 1*(2 - t/x4)**2.5` |
| W15-N6 | number | 0.5 becomes 0.25 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.25*(2 - t/x4)**2.5` |
| W15-N7 | number | 2 becomes 4 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(4 - t/x4)**2.5` |
| W15-N8 | number | 2 becomes 1 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(1 - t/x4)**2.5` |
| W15-N9 | number | 2.5 becomes 5 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 - t/x4)**5` |
| W15-N10 | number | 2.5 becomes 1.25 | `H2 = 0.5*(t/x4)**2.5 if t <= x4 else 1 - 0.5*(2 - t/x4)**1.25` |

### W16 exchange with groundwater

`F = x2*(R/x3)**3.5`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W16-N1 | number | 3.5 becomes 7 | `F = x2*(R/x3)**7` |
| W16-N2 | number | 3.5 becomes 1.75 | `F = x2*(R/x3)**1.75` |
| W16-U1 | unit | R: inches taken for millimetres | `F = x2*((R/25.4)/x3)**3.5` |

### W17 routing store after inflow

`R1 = max(0, R + Q9 + F)`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W17-S1 | sign | + becomes - in front of Q9 | `R1 = max(0, R - Q9 + F)` |
| W17-S2 | sign | + becomes - in front of F | `R1 = max(0, R + Q9 - F)` |
| W17-M1 | missing | + Q9 left out | `R1 = max(0, R + F)` |
| W17-M2 | missing | + F left out | `R1 = max(0, R + Q9)` |
| W17-U1 | unit | Q9: inches taken for millimetres | `R1 = max(0, R + (Q9/25.4) + F)` |
| W17-U2 | unit | F: inches taken for millimetres | `R1 = max(0, R + Q9 + (F/25.4))` |

### W18 flow out of the routing store

`Qr = R*(1 - (1 + (R/x3)**4)**(-0.25))`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W18-S1 | sign | - becomes + in front of (1 + (R/x3)**4)**(-0.25) | `Qr = R*(1 + (1 + (R/x3)**4)**(-0.25))` |
| W18-S2 | sign | + becomes - in front of (R/x3)**4 | `Qr = R*(1 - (1 - (R/x3)**4)**(-0.25))` |
| W18-S3 | sign | - becomes + in front of the expression | `Qr = R*(1 - (1 + (R/x3)**4)**(0.25))` |
| W18-M1 | missing | - (1 + (R/x3)**4)**(-0.25) left out | `Qr = R*(1)` |
| W18-M2 | missing | + (R/x3)**4 left out | `Qr = R*(1 - (1)**(-0.25))` |
| W18-N1 | number | 4 becomes 8 | `Qr = R*(1 - (1 + (R/x3)**8)**(-0.25))` |
| W18-N2 | number | 4 becomes 2 | `Qr = R*(1 - (1 + (R/x3)**2)**(-0.25))` |
| W18-N3 | number | 0.25 becomes 0.5 | `Qr = R*(1 - (1 + (R/x3)**4)**(-0.5))` |
| W18-N4 | number | 0.25 becomes 0.125 | `Qr = R*(1 - (1 + (R/x3)**4)**(-0.125))` |
| W18-U1 | unit | R: inches taken for millimetres | `Qr = (R/25.4)*(1 - (1 + ((R/25.4)/x3)**4)**(-0.25))` |

### W19 routing store after outflow

`R1 = R - Qr`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W19-S1 | sign | - becomes + in front of Qr | `R1 = R + Qr` |
| W19-M1 | missing | - Qr left out | `R1 = R` |
| W19-U1 | unit | Qr: inches taken for millimetres | `R1 = R - (Qr/25.4)` |

### W20 fast flow

`Qd = max(0, Q1 + F)`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W20-S1 | sign | + becomes - in front of F | `Qd = max(0, Q1 - F)` |
| W20-M1 | missing | + F left out | `Qd = max(0, Q1)` |
| W20-U1 | unit | Q1: inches taken for millimetres | `Qd = max(0, (Q1/25.4) + F)` |
| W20-U2 | unit | F: inches taken for millimetres | `Qd = max(0, Q1 + (F/25.4))` |

### W21 river flow

`Q = Qr + Qd`

From Perrin et al. 2003.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| W21-S1 | sign | + becomes - in front of Qd | `Q = Qr - Qd` |
| W21-M1 | missing | + Qd left out | `Q = Qr` |
| W21-U1 | unit | Qr: inches taken for millimetres | `Q = (Qr/25.4) + Qd` |
| W21-U2 | unit | Qd: inches taken for millimetres | `Q = Qr + (Qd/25.4)` |

## Solar

### P01 sun's declination

`dec = 0.4093 * sin(2*pi/365*(284 + n))`

From Cooper 1969, in Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P01-S1 | sign | + becomes - in front of n | `dec = 0.4093 * sin(2*pi/365*(284 - n))` |
| P01-M1 | missing | + n left out | `dec = 0.4093 * sin(2*pi/365*(284))` |
| P01-N1 | number | 0.4093 becomes 0.8186 | `dec = 0.8186 * sin(2*pi/365*(284 + n))` |
| P01-N2 | number | 0.4093 becomes 0.20465 | `dec = 0.20465 * sin(2*pi/365*(284 + n))` |
| P01-N3 | number | 2*pi/365 doubled | `dec = 0.4093 * sin((2*2*pi/365)*(284 + n))` |
| P01-N4 | number | 2*pi/365 halved | `dec = 0.4093 * sin((2*pi/365/2)*(284 + n))` |
| P01-N5 | number | 284 becomes 568 | `dec = 0.4093 * sin(2*pi/365*(568 + n))` |
| P01-N6 | number | 284 becomes 142 | `dec = 0.4093 * sin(2*pi/365*(142 + n))` |

### P02 equation of time

`B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)`

From PVCDROM, as in pvlib.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P02-S1 | sign | - becomes + in front of 81 | `B = 2*pi/365*(n + 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-S2 | sign | - becomes + in front of 7.53*cos(B) | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) + 7.53*cos(B) - 1.5*sin(B)` |
| P02-S3 | sign | - becomes + in front of 1.5*sin(B) | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) + 1.5*sin(B)` |
| P02-M1 | missing | - 81 left out | `B = 2*pi/365*(n); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-M2 | missing | - 7.53*cos(B) left out | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 1.5*sin(B)` |
| P02-M3 | missing | - 1.5*sin(B) left out | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B)` |
| P02-N1 | number | 2*pi/365 doubled | `B = (2*2*pi/365)*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N2 | number | 2*pi/365 halved | `B = (2*pi/365/2)*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N3 | number | 81 becomes 162 | `B = 2*pi/365*(n - 162); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N4 | number | 81 becomes 40.5 | `B = 2*pi/365*(n - 40.5); Et = 9.87*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N5 | number | 9.87 becomes 19.74 | `B = 2*pi/365*(n - 81); Et = 19.74*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N6 | number | 9.87 becomes 4.935 | `B = 2*pi/365*(n - 81); Et = 4.935*sin(2*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N7 | number | 2 becomes 4 | `B = 2*pi/365*(n - 81); Et = 9.87*sin(4*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N8 | number | 2 becomes 1 | `B = 2*pi/365*(n - 81); Et = 9.87*sin(1*B) - 7.53*cos(B) - 1.5*sin(B)` |
| P02-N9 | number | 7.53 becomes 15.06 | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 15.06*cos(B) - 1.5*sin(B)` |
| P02-N10 | number | 7.53 becomes 3.765 | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 3.765*cos(B) - 1.5*sin(B)` |
| P02-N11 | number | 1.5 becomes 3 | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 3*sin(B)` |
| P02-N12 | number | 1.5 becomes 0.75 | `B = 2*pi/365*(n - 81); Et = 9.87*sin(2*B) - 7.53*cos(B) - 0.75*sin(B)` |

### P03 solar time

`ts = t + lon/15 + Et/60`

From Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P03-S1 | sign | + becomes - in front of lon/15 | `ts = t - lon/15 + Et/60` |
| P03-S2 | sign | + becomes - in front of Et/60 | `ts = t + lon/15 - Et/60` |
| P03-M1 | missing | + lon/15 left out | `ts = t + Et/60` |
| P03-M2 | missing | + Et/60 left out | `ts = t + lon/15` |
| P03-N1 | number | 15 becomes 30 | `ts = t + lon/30 + Et/60` |
| P03-N2 | number | 15 becomes 7.5 | `ts = t + lon/7.5 + Et/60` |
| P03-N3 | number | 60 becomes 120 | `ts = t + lon/15 + Et/120` |
| P03-N4 | number | 60 becomes 30 | `ts = t + lon/15 + Et/30` |
| P03-U1 | unit | lon: radians taken for degrees | `ts = t + (lon/57.3)/15 + Et/60` |
| P03-U2 | unit | Et: hours taken for minutes | `ts = t + lon/15 + (Et/60)/60` |

### P04 hour angle

`ha = pi/12 * (ts - 12)`

From Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P04-S1 | sign | - becomes + in front of 12 | `ha = pi/12 * (ts + 12)` |
| P04-M1 | missing | - 12 left out | `ha = pi/12 * (ts)` |
| P04-N1 | number | pi/12 doubled | `ha = (2*pi/12) * (ts - 12)` |
| P04-N2 | number | pi/12 halved | `ha = (pi/12/2) * (ts - 12)` |
| P04-N3 | number | 12 becomes 24 | `ha = pi/12 * (ts - 24)` |
| P04-N4 | number | 12 becomes 6 | `ha = pi/12 * (ts - 6)` |

### P05 height of the sun

`cosz = sin(lat)*sin(dec) + cos(lat)*cos(dec)*cos(ha)`

From Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P05-S1 | sign | + becomes - in front of cos(lat)*cos(dec)*cos(ha) | `cosz = sin(lat)*sin(dec) - cos(lat)*cos(dec)*cos(ha)` |
| P05-M1 | missing | + cos(lat)*cos(dec)*cos(ha) left out | `cosz = sin(lat)*sin(dec)` |
| P05-U1 | unit | lat: degrees taken for radians | `cosz = sin((57.3*lat))*sin(dec) + cos((57.3*lat))*cos(dec)*cos(ha)` |
| P05-U2 | unit | dec: degrees taken for radians | `cosz = sin(lat)*sin((57.3*dec)) + cos(lat)*cos((57.3*dec))*cos(ha)` |
| P05-U3 | unit | ha: degrees taken for radians | `cosz = sin(lat)*sin(dec) + cos(lat)*cos(dec)*cos((57.3*ha))` |

### P06 angle between sun and panel

`cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)`

From Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P06-S1 | sign | - becomes + in front of sin(dec)*cos(lat)*sin(tilt)*cos(az) | `cosi = sin(dec)*sin(lat)*cos(tilt) + sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-S2 | sign | + becomes - in front of cos(dec)*cos(lat)*cos(tilt)*cos(ha) | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) - cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-S3 | sign | + becomes - in front of cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) - cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-S4 | sign | + becomes - in front of cos(dec)*sin(tilt)*sin(az)*sin(ha) | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) - cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-M1 | missing | - sin(dec)*cos(lat)*sin(tilt)*cos(az) left out | `cosi = sin(dec)*sin(lat)*cos(tilt) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-M2 | missing | + cos(dec)*cos(lat)*cos(tilt)*cos(ha) left out | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-M3 | missing | + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha) left out | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-M4 | missing | + cos(dec)*sin(tilt)*sin(az)*sin(ha) left out | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos(ha)` |
| P06-U1 | unit | dec: degrees taken for radians | `cosi = sin((57.3*dec))*sin(lat)*cos(tilt) - sin((57.3*dec))*cos(lat)*sin(tilt)*cos(az) + cos((57.3*dec))*cos(lat)*cos(tilt)*cos(ha) + cos((57.3*dec))*sin(lat)*sin(tilt)*cos(az)*cos(ha) + cos((57.3*dec))*sin(tilt)*sin(az)*sin(ha)` |
| P06-U2 | unit | lat: degrees taken for radians | `cosi = sin(dec)*sin((57.3*lat))*cos(tilt) - sin(dec)*cos((57.3*lat))*sin(tilt)*cos(az) + cos(dec)*cos((57.3*lat))*cos(tilt)*cos(ha) + cos(dec)*sin((57.3*lat))*sin(tilt)*cos(az)*cos(ha) + cos(dec)*sin(tilt)*sin(az)*sin(ha)` |
| P06-U3 | unit | tilt: degrees taken for radians | `cosi = sin(dec)*sin(lat)*cos((57.3*tilt)) - sin(dec)*cos(lat)*sin((57.3*tilt))*cos(az) + cos(dec)*cos(lat)*cos((57.3*tilt))*cos(ha) + cos(dec)*sin(lat)*sin((57.3*tilt))*cos(az)*cos(ha) + cos(dec)*sin((57.3*tilt))*sin(az)*sin(ha)` |
| P06-U4 | unit | az: degrees taken for radians | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos((57.3*az)) + cos(dec)*cos(lat)*cos(tilt)*cos(ha) + cos(dec)*sin(lat)*sin(tilt)*cos((57.3*az))*cos(ha) + cos(dec)*sin(tilt)*sin((57.3*az))*sin(ha)` |
| P06-U5 | unit | ha: degrees taken for radians | `cosi = sin(dec)*sin(lat)*cos(tilt) - sin(dec)*cos(lat)*sin(tilt)*cos(az) + cos(dec)*cos(lat)*cos(tilt)*cos((57.3*ha)) + cos(dec)*sin(lat)*sin(tilt)*cos(az)*cos((57.3*ha)) + cos(dec)*sin(tilt)*sin(az)*sin((57.3*ha))` |

### P07 direct sunlight

`Ib = max(0, GHI - DHI) / cosz`

From Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P07-S1 | sign | - becomes + in front of DHI | `Ib = max(0, GHI + DHI) / cosz` |
| P07-M1 | missing | - DHI left out | `Ib = max(0, GHI) / cosz` |
| P07-U1 | unit | GHI: kJ an hour taken for watts | `Ib = max(0, (3.6*GHI) - DHI) / cosz` |
| P07-U2 | unit | DHI: kJ an hour taken for watts | `Ib = max(0, GHI - (3.6*DHI)) / cosz` |

### P08 share not reflected

`K = 1 - 0.05*(1/cosi - 1)`

From ASHRAE form, Souka and Safwat 1966.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P08-S1 | sign | - becomes + in front of 0.05*(1/cosi - 1) | `K = 1 + 0.05*(1/cosi - 1)` |
| P08-S2 | sign | - becomes + in front of 1 | `K = 1 - 0.05*(1/cosi + 1)` |
| P08-M1 | missing | - 0.05*(1/cosi - 1) left out | `K = 1` |
| P08-M2 | missing | - 1 left out | `K = 1 - 0.05*(1/cosi)` |
| P08-N1 | number | 0.05 becomes 0.1 | `K = 1 - 0.1*(1/cosi - 1)` |
| P08-N2 | number | 0.05 becomes 0.025 | `K = 1 - 0.025*(1/cosi - 1)` |

### P09 light from the sky

`Id = DHI*(1 + cos(tilt))/2`

From Liu and Jordan 1963.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P09-S1 | sign | + becomes - in front of cos(tilt) | `Id = DHI*(1 - cos(tilt))/2` |
| P09-M1 | missing | + cos(tilt) left out | `Id = DHI*(1)/2` |
| P09-N1 | number | 2 becomes 4 | `Id = DHI*(1 + cos(tilt))/4` |
| P09-N2 | number | 2 becomes 1 | `Id = DHI*(1 + cos(tilt))/1` |
| P09-U1 | unit | DHI: kJ an hour taken for watts | `Id = (3.6*DHI)*(1 + cos(tilt))/2` |
| P09-U2 | unit | tilt: degrees taken for radians | `Id = DHI*(1 + cos((57.3*tilt)))/2` |

### P10 light from the ground

`Ig = GHI*0.2/2*(1 - cos(tilt))`

From Liu and Jordan 1963.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P10-S1 | sign | - becomes + in front of cos(tilt) | `Ig = GHI*0.2/2*(1 + cos(tilt))` |
| P10-M1 | missing | - cos(tilt) left out | `Ig = GHI*0.2/2*(1)` |
| P10-N1 | number | 0.2/2 doubled | `Ig = GHI*(2*0.2/2)*(1 - cos(tilt))` |
| P10-N2 | number | 0.2/2 halved | `Ig = GHI*(0.2/2/2)*(1 - cos(tilt))` |
| P10-U1 | unit | GHI: kJ an hour taken for watts | `Ig = (3.6*GHI)*0.2/2*(1 - cos(tilt))` |
| P10-U2 | unit | tilt: degrees taken for radians | `Ig = GHI*0.2/2*(1 - cos((57.3*tilt)))` |

### P11 light on the panel

`G = Ib*cosi*K + Id + Ig`

From PVWatts v5, eq. 2.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P11-S1 | sign | + becomes - in front of Id | `G = Ib*cosi*K - Id + Ig` |
| P11-S2 | sign | + becomes - in front of Ig | `G = Ib*cosi*K + Id - Ig` |
| P11-M1 | missing | + Id left out | `G = Ib*cosi*K + Ig` |
| P11-M2 | missing | + Ig left out | `G = Ib*cosi*K + Id` |
| P11-U1 | unit | Ib: kJ an hour taken for watts | `G = (3.6*Ib)*cosi*K + Id + Ig` |
| P11-U2 | unit | Id: kJ an hour taken for watts | `G = Ib*cosi*K + (3.6*Id) + Ig` |
| P11-U3 | unit | Ig: kJ an hour taken for watts | `G = Ib*cosi*K + Id + (3.6*Ig)` |

### P12 panel temperature

`Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7 + 3.8*w)`

From Duffie and Beckman.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P12-S1 | sign | + becomes - in front of (Tn - 20)*G*9.5/800 / (5.7 + 3.8*w) | `Tc = Ta - (Tn - 20)*G*9.5/800 / (5.7 + 3.8*w)` |
| P12-S2 | sign | - becomes + in front of 20 | `Tc = Ta + (Tn + 20)*G*9.5/800 / (5.7 + 3.8*w)` |
| P12-S3 | sign | + becomes - in front of 3.8*w | `Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7 - 3.8*w)` |
| P12-M1 | missing | + (Tn - 20)*G*9.5/800 / (5.7 + 3.8*w) left out | `Tc = Ta` |
| P12-M2 | missing | - 20 left out (cancelled by tuning running temperature) | `Tc = Ta + (Tn)*G*9.5/800 / (5.7 + 3.8*w)` |
| P12-M3 | missing | + 3.8*w left out | `Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7)` |
| P12-N1 | number | 20 becomes 40 (cancelled by tuning running temperature) | `Tc = Ta + (Tn - 40)*G*9.5/800 / (5.7 + 3.8*w)` |
| P12-N2 | number | 20 becomes 10 (cancelled by tuning running temperature) | `Tc = Ta + (Tn - 10)*G*9.5/800 / (5.7 + 3.8*w)` |
| P12-N3 | number | 9.5/800 doubled (cancelled by tuning running temperature) | `Tc = Ta + (Tn - 20)*G*(2*9.5/800) / (5.7 + 3.8*w)` |
| P12-N4 | number | 9.5/800 halved (cancelled by tuning running temperature) | `Tc = Ta + (Tn - 20)*G*(9.5/800/2) / (5.7 + 3.8*w)` |
| P12-N5 | number | 5.7 becomes 11.4 | `Tc = Ta + (Tn - 20)*G*9.5/800 / (11.4 + 3.8*w)` |
| P12-N6 | number | 5.7 becomes 2.85 | `Tc = Ta + (Tn - 20)*G*9.5/800 / (2.85 + 3.8*w)` |
| P12-N7 | number | 3.8 becomes 7.6 | `Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7 + 7.6*w)` |
| P12-N8 | number | 3.8 becomes 1.9 | `Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7 + 1.9*w)` |
| P12-U1 | unit | Ta: fahrenheit taken for celsius | `Tc = (1.8*Ta+32) + (Tn - 20)*G*9.5/800 / (5.7 + 3.8*w)` |
| P12-U2 | unit | G: kJ an hour taken for watts (cancelled by tuning running temperature) | `Tc = Ta + (Tn - 20)*(3.6*G)*9.5/800 / (5.7 + 3.8*w)` |
| P12-U3 | unit | w: km/h taken for m/s | `Tc = Ta + (Tn - 20)*G*9.5/800 / (5.7 + 3.8*(3.6*w))` |

### P13 power from the panels

`Pd = P0*G/1000*(1 + gamma*(Tc - 25))`

From PVWatts v5, eq. 8.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P13-S1 | sign | + becomes - in front of gamma*(Tc - 25) | `Pd = P0*G/1000*(1 - gamma*(Tc - 25))` |
| P13-S2 | sign | - becomes + in front of 25 (cancelled by tuning panel power and heat loss) | `Pd = P0*G/1000*(1 + gamma*(Tc + 25))` |
| P13-M1 | missing | + gamma*(Tc - 25) left out | `Pd = P0*G/1000*(1)` |
| P13-M2 | missing | - 25 left out (cancelled by tuning panel power and heat loss) | `Pd = P0*G/1000*(1 + gamma*(Tc))` |
| P13-N1 | number | 1000 becomes 2000 (cancelled by tuning panel power and heat loss) | `Pd = P0*G/2000*(1 + gamma*(Tc - 25))` |
| P13-N2 | number | 1000 becomes 500 (cancelled by tuning panel power and heat loss) | `Pd = P0*G/500*(1 + gamma*(Tc - 25))` |
| P13-N3 | number | 25 becomes 50 (cancelled by tuning panel power and heat loss) | `Pd = P0*G/1000*(1 + gamma*(Tc - 50))` |
| P13-N4 | number | 25 becomes 12.5 (cancelled by tuning panel power and heat loss) | `Pd = P0*G/1000*(1 + gamma*(Tc - 12.5))` |
| P13-U1 | unit | G: kJ an hour taken for watts (cancelled by tuning panel power and heat loss) | `Pd = P0*(3.6*G)/1000*(1 + gamma*(Tc - 25))` |
| P13-U2 | unit | Tc: fahrenheit taken for celsius (cancelled by tuning panel power and heat loss) | `Pd = P0*G/1000*(1 + gamma*((1.8*Tc+32) - 25))` |

### P14 inverter efficiency

`z = Pd/Pa; eta = 0.9858 - 0.0162*z - 0.0059/z`

From PVWatts v5, eq. 10.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P14-S1 | sign | - becomes + in front of 0.0162*z | `z = Pd/Pa; eta = 0.9858 + 0.0162*z - 0.0059/z` |
| P14-S2 | sign | - becomes + in front of 0.0059/z | `z = Pd/Pa; eta = 0.9858 - 0.0162*z + 0.0059/z` |
| P14-M1 | missing | - 0.0162*z left out | `z = Pd/Pa; eta = 0.9858 - 0.0059/z` |
| P14-M2 | missing | - 0.0059/z left out | `z = Pd/Pa; eta = 0.9858 - 0.0162*z` |
| P14-N1 | number | 0.9858 becomes 1.9716 | `z = Pd/Pa; eta = 1.9716 - 0.0162*z - 0.0059/z` |
| P14-N2 | number | 0.9858 becomes 0.4929 | `z = Pd/Pa; eta = 0.4929 - 0.0162*z - 0.0059/z` |
| P14-N3 | number | 0.0162 becomes 0.0324 | `z = Pd/Pa; eta = 0.9858 - 0.0324*z - 0.0059/z` |
| P14-N4 | number | 0.0162 becomes 0.0081 | `z = Pd/Pa; eta = 0.9858 - 0.0081*z - 0.0059/z` |
| P14-N5 | number | 0.0059 becomes 0.0118 | `z = Pd/Pa; eta = 0.9858 - 0.0162*z - 0.0118/z` |
| P14-N6 | number | 0.0059 becomes 0.00295 | `z = Pd/Pa; eta = 0.9858 - 0.0162*z - 0.00295/z` |

### P15 power to the grid

`Pg = min(eta*Pd, Pa)`

From PVWatts v5, eq. 11.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P15-M1 | missing | limit eta*Pd left out | `Pg = Pa` |
| P15-M2 | missing | limit Pa left out | `Pg = eta*Pd` |

### P16 energy of one half-hour step

`dE = 0.5*Pg`

From definition.

| Bug | Type | What changes | Equation with the bug |
|---|---|---|---|
| P16-N1 | number | 0.5 becomes 1 (cancelled by tuning panel power and inverter limit) | `dE = 1*Pg` |
| P16-N2 | number | 0.5 becomes 0.25 (cancelled by tuning panel power and inverter limit) | `dE = 0.25*Pg` |
