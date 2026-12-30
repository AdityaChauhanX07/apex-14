# Data

What was downloaded, which rules it had to pass, what dropped out and who owns it. The rules themselves are in
[section 4 of the design](03-design.md#4-data). Nothing here has met a planted bug yet.

## What there is now

| | Main runs | Trial run | Set aside, never tuned on |
|---|---|---|---|
| Racing | 11 circuits of the 2025 season, downloading | up to 8 circuits of the 2024 season, downloading | 2 other laps of the same car, and its fastest lap on 2 circuits the bug set does not use |
| Rivers | 211 rivers, 20 to 25 good years each | 24 rivers | 2 other years, drawn for each bug set |
| Solar, one place | 38 systems, 8 years each | 6 systems | 2 other years, drawn once for each system |
| Solar, varied data | 148 systems, 1 year each | 18 systems | 2 other years, drawn once for each system |

**Not finished on 30 December:** race telemetry and the sunlight files were still downloading. Their final counts, the
racing drops and `check_data.txt` on the full data follow.

One unit is one lap, one river year or one solar year.

## What dropped out

Every rule was applied in the order shown. The counts come straight from the scripts
([get_data/lists/](get_data/lists/)).

**Rivers**

| Rule | |
|---|---:|
| on the CAMELS list | 671 |
| more than 10% of rain falls as snow | -331 |
| smaller than 50 or larger than 2500 km2 | -42 |
| flow under 10 or over 95% of rain | -35 |
| aridity 1.5 or more | -13 |
| used in the pilot | -15 |
| fewer than ten years with flow on 95% of days | 0 |
| rivers left | 235 |
| river years left | 5848 |
| drawn for: trial | 24 |
| drawn for: main | 211 |

**Solar**

| Rule | |
|---|---:|
| systems in PVDAQ | 1853 |
| tracking, or more than one mount | -246 |
| tilt, direction or rated size not known | -151 |
| tilt under 5 degrees | -249 |
| outside the 48 states | -11 |
| already looked at | -18 |
| fewer than three good years of daily energy | -166 |
| systems left | 1012 |
| of these with ten good years | 77 |
| drawn for: trial, one place | 6 |
| drawn for: one place | 38 |
| drawn for: trial, varied | 18 |
| drawn for: varied | 148 |
| system years: years with any energy | 9819 |
| system years: energy on fewer than 330 days | -2993 |
| system years: more than 5% of days with almost none | -168 |
| system years: more than 1% of days above 10 hours at the rated size | -95 |
| system years: yearly energy outside a factor of 1.3 of the other years | -293 |

The last rule of the design, that the bug-free tuned simulator explains at least half of the variance, needs the
simulators. It is applied in phase 5 and its drops are added here.

## Does the data say what we think it says?

[get_data/check_data.py](get_data/check_data.py) tests the parts where a silent mistake would hurt most. Its output is in
[get_data/check_data.txt](get_data/check_data.txt).

- **Rivers.** Our mean flow equals the CAMELS average to three digits in nearly every river. Our rain is taken at the gauge
  and CAMELS averages over the whole catchment, so it differs a little: the middle river has 98% of theirs.
- **Solar.** Energy could be stored under the wrong day. In every system year read, the day-to-day changes in energy follow
  the same day's sunlight and not that of the day before or after.
- **Racing.** Speed and position arrive in two separate streams, and the speed runs 0.06 s behind. The measurement finds
  known lags of 0, 0.06 and 0.11 s exactly on made-up positions. The pilot had used 0.11 s.

## Where it comes from

| Data | Version | Licence or terms | Cite |
|---|---|---|---|
| CAMELS river list and averages | 1.2, [Zenodo 15529996](https://zenodo.org/records/15529996) | CC BY 4.0 | Newman 2015, Addor 2017 |
| Daily river flow, USGS | water years 1990 to 2014, downloaded 30 Dec 2026 | US public domain | USGS Water Data for the Nation |
| Daily weather, Daymet | V4 R1, single-pixel service at the gauge | open, [NASA data use policy](https://science.nasa.gov/earth-science/earth-science-data/data-information-policy) | Thornton 2022 |
| Daily solar energy, PVDAQ | as on 30 Dec 2026 | CC BY 4.0 | Deline 2021 |
| Sunlight, temperature and wind, NSRDB | GOES aggregated v4.0.0, 4 km, half-hourly | CC BY 3.0 US | Sengupta 2018 |
| Race telemetry, OpenF1 | downloaded 30 Dec 2026 | CC BY-NC-SA 4.0, for research and other non-commercial use. Unofficial, not linked to Formula 1 | OpenF1 |
| Circuit maps, TUMFTM | commit `e59595d` | LGPL-3.0, centre lines from OpenStreetMap | TUMFTM database |

The entries are in [literature/data.bib](literature/data.bib) and [literature/methods.bib](literature/methods.bib).

**What is not in this repo.** No raw or converted data at all: OpenF1's terms are share-alike and non-commercial, and
this repo's licence is neither. The scripts download everything again. Solar metadata carry people's names and the
coordinates of their roofs, so the scripts keep only the numbers they need, on the local disk, and the lists here give
system numbers. Car numbers stand for drivers, so the racing lists give circuits and lap numbers only.

**Libraries.** Python 3.13.18 with numpy 2.5.5, pandas 2.3.3, h5py 3.16.0 and fsspec 2026.9.0 (BSD), requests 2.34.2
(Apache 2.0), aiohttp 3.14.5 (Apache 2.0 and MIT). The checks in phase 3 used pvlib 0.16.2 (BSD), pyet 1.5.0 (MIT) and
hydrogr 1.2.2 (GPL 2, used for comparison only, no code taken). Laps are put on the maps by apex-14's own
`telemetry-align`.

## Getting it again

```sh
cd research/get_data
python3 rivers.py          # about 2 minutes
python3 solar.py pick      # about 2 minutes
python3 solar.py sun       # 65 GB of requests, 240 MB kept
python3 racing.py 2025     # needs cargo build --release first, 30 requests a minute is the limit
python3 racing.py 2024
python3 check_data.py > check_data.txt
```

All draws use fixed seeds: 1404 for solar, 1406 for the trial rivers. Rivers and circuits are not sampled, all that pass
are kept. PVDAQ and OpenF1 can change over time, so a later download may give slightly other counts.
