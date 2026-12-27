# Pilot

A small first test of the question in [../01-question.md](../01-question.md), on real laps and real rivers. It was used to
choose the question and the predictions. None of its numbers go into the paper as results.

## What came out

Share of correct fixes that raise the error on real data by more than 1%, with 95% ranges over bug sets:

| Data | Bug sets | Straight away | After re-tuning |
|---|---|---|---|
| Racing, 8 dry laps on 4 circuits | 36 | 55% [48, 61] | 16% [13, 20] |
| Rivers, 8 years of one river | 24 | 69% [63, 75] | 14% [10, 18] |
| Rivers, 1 year of each of 8 rivers | 24 | 73% [66, 79] | 12% [8, 16] |

- **Varied data:** one river minus eight is 3.8 points [1.8, 5.9] over all 60 bug sets. It is 1.9 [-0.2, 4.1] in the 24
  sets of the judging run alone. Racing shows nothing, -0.4 [-1.4, 0.6].
- **Shared settings:** the same picture when one group of settings covers the whole data set.
- **Loop:** offered only correct fixes, a keep-if-better loop ends with a blocked one in 56% of runs on one circuit or
  one river, 53% on four circuits and 24% on eight rivers.
- **Control:** on simulated laps, where the planted bug is the only flaw, fixing it never looked worse (0 of 256).
- **Several fixes at once:** after re-tuning, fixing one bug looks worse in 16% of racing cases, four together in 6%, all
  five in none. Rivers go 14, 2.5 and 0%.

## Layout

| Path | What it is |
|---|---|
| `run.sh` | downloads the data and rebuilds every table, 20 to 30 minutes on 4 cores |
| `summary.py` | prints every number above from the tables, no download needed |
| `results/` | the tables, plus `summary.txt` |
| `code/src/fast.rs` | racing simulator that can hold several bugs at once, with the list of 32 bugs |
| `code/src/river.rs` | GR4J daily river-flow model, with the list of 28 bugs |
| `code/src/lib.rs` | slower racing copy with one bug at a time, only used to check the fast one |
| `code/src/bin/` | `ljudge`, `rjudge`: straight away against re-tuned. `lattice`, `rlattice`: all 32 states of a bug set. `shared`: one group of settings for the whole data set. `fcheck`, `rcheck`: checks |
| `scripts/` | downloads and lap preparation |

```sh
python3 summary.py   # numbers only
./run.sh             # everything
```

Needs cargo, and python3 with numpy, pandas and requests.

## Checks

- With no bugs, the fast racing simulator matches `apex_physics::qss_lap_sim` to within 0.000002 m/s and 0.0000001 s
  a lap, on 31 laps and 2 groups of settings. With each bug in turn it matches the slower copy
  to within 0.000003 m/s.
- The river model matches a separately written single-bug version, except for `QrLinear`. That bug makes the flow
  blow up for some settings, in both versions. It has to be fixed or dropped before the main runs.
- A quick search landed more than 0.5% above a much heavier one in 6 of 240 racing cases (`results/check_racing.txt`).
  The judging runs restart each fit from its neighbours to catch these.

## Known limits

- The bugs were picked by hand. The main study needs a list made by a rule.
- 4 circuits and 16 rivers, and every racing bug set is scored on the same 8 laps, so the ranges cover the choice of
  bugs but not the choice of circuits.
- The racing laps for the judging run are the first two files per circuit, which are mostly from one car.
- An earlier version of the river judging run stopped after 70 seconds and kept only the 16 bug sets that had finished.
  It gave 69% and 12% for one river, 72% and 10% for eight. The numbers here use all 24.

## Data

Nothing raw is stored here. Laps come from [OpenF1](https://openf1.org/) (2024 qualifying), circuit maps from the
[TUMFTM racetrack database](https://github.com/TUMFTM/racetrack-database), river flow from
[USGS](https://waterservices.usgs.gov/) and weather from [Daymet](https://daymet.ornl.gov/). Cars are numbered 1, 2, 3...
in the result tables.
