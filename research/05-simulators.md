# Simulators

Three simulators, 343 bugs that can be switched on and off, and the search that tunes them. This page says how each part
was tested and what came out. The code is in [sims/](sims/), the raw output of every test in [sims/checks/](sims/checks/).
All of it used trial data only, except the bug-free fits in the last section.

## What was built

| | Racing | Rivers | Solar |
|---|---|---|---|
| Model | point mass, one lap at the limit | GR4J, daily | PVWatts chain, half-hourly |
| Tuned settings | 5 | 4 | 4 |
| Scored series | speed, one value every 10 m | square root of daily flow | daily energy |
| Places for bugs | 13 | 21 | 16 |
| Bugs | 78 | 135 | 130 |

The equations are not typed in twice. A script ([sims/make_places.py](sims/make_places.py)) writes the code of every place
from the bug list, so the bug that runs is the bug on the list.

## Is the bug-free version right?

Each simulator was compared with an existing program. hydrogr and pvlib are other people's libraries. apex-14 is our own,
so the racing match shows that this is apex-14's simulator, not that apex-14 is right.

| | Compared with | Runs | Largest gap | Allowed |
|---|---|---|---|---|
| Racing | apex-14 | 1015 laps, 6 groups of settings each | 0.000005 m/s | 0.00001 m/s |
| Rivers | hydrogr | 96 years on 24 rivers | 0.0000009 mm | 0.00001 mm |
| Solar | pvlib | 72 years on 24 systems | 0.0095% of a typical day | 0.1% |

- The racing match is made with the tie rule off (see below). The rule moves a lap by at most 0.000007 m/s RMS.
- The solar gap is an RMS over the days of a year. The worst single day is 0.18% off. That comes from the list, which
  rounds 23.45 degrees to 0.4093 rad. With that number put into pvlib too, the worst day is 0.0004% off.

## Does every switch do what the list says?

A second program ([sims/check_bugs.py](sims/check_bugs.py)) runs the same equations straight from the text of the list, in
another language and with none of the fast code. Both ran every bug by itself on 3 units with 3 groups of settings, and 600
random sets of 2 to 7 bugs for each simulator.

| | Bugs alone | Largest gap | Random sets | Largest gap | Runs that fail in both | in one only |
|---|---:|---:|---:|---:|---:|---:|
| Racing | 711 runs | 5e-15 | 600 runs | 3e-12 | 158 | 0 |
| Rivers | 1224 runs | 1e-9 | 600 runs | 2e-9 | 153 | 0 |
| Solar | 1179 runs | 1e-15 | 600 runs | 1e-15 | 0 | 0 |

Gaps are shares of the signal. Three of the random sets, 2 in racing and 1 in rivers, could not be compared: their output
changes a lot when the settings move in their 13th or 14th digit.

**What this does not show.** Both programs read the same list. If an equation on the list were wrong, both would be wrong.
For rivers and solar the libraries above cover that. For racing the list was copied from apex-14, and that match only shows
that nothing was lost on the way.

## Can rounding decide a result?

It could. With 8 racing bugs the error of a typical lap jumped by 3 to 4% when the settings changed by a hundred-millionth,
and a jump of 1% already counts as "looks worse" in this study. The cause was a tie: at the limit of a corner two forces
are equal, and the last digit decided which one was larger. Forces equal to 12 digits now count as equal. After that none
of the 78 racing bugs jumps, and none in solar.

That was tested with one bug at a time and at typical settings. With some bugs (R04-M1, R07-M1, R07-N4 and R11-N4 in racing,
W15-N7 in rivers) the error has steps, and tuning can end right at the edge of one. So the main runs store the tuned
settings with every digit.

One river bug still does, W18-S3, by 2.3% on one of the test units and not at all on a typical one. It makes a river store
grow without end on some rivers, and the trial run decides if it stays.

## Is the tuning good enough?

Every version gets the same search: 128 random points, a small population bred from the best of them, least squares, and
walks along the directions in which the error hardly changes. Then two more rounds start from the settings of related
versions, and a direct search finishes each. One fit takes 500 to 600 calls of 8 runs each.

The design set two tests before the search was written. The first makes up data with known settings and asks for them
back. The second gives random versions a search ten times as long and counts how often it finds something better. Both ran
on 25 fresh bug sets, not those used to build the search.

| | Sets | Known answer found (at least 99%) | Long search better by over 0.5% (at most 1%) | |
|---|---|---:|---:|---|
| Racing | that count | | 1 of 300 | passed |
| Rivers | that count | 200 of 200 | 1 of 300 | passed |
| Solar | that count | | 0 of 300 | passed |
| Racing | as drawn | 199 of 200 | 1 of 282 | passed |
| Rivers | as drawn | 197 of 200 (98.5%) | 8 of 300 (2.7%) | **failed** |
| Solar | as drawn | 200 of 200 | 0 of 300 | passed |

"Sets that count" are those whose simulator still explains half of the data with all five bugs in. The main number uses
only those. Empty cells were not run separately, because the harder test on sets as drawn had passed. In racing, 18 of 300
versions as drawn cannot run with any settings and are left out.

**The failure.** Rivers do not pass on sets as drawn. All 8 misses are in versions that explain less than half of the
data, and there the long search lowers the error by 0.6 to 4.9%. The design says to make the search longer until it
passes. That was tried: a search almost three times as long still missed 8 of 300 on other draws, 1 of them in a version
that explains more than half. In these wrecked simulators the error has many separate dips, and more searching hardly
helps. So the search stays as it is, and the one river number that uses such sets, the first 100 as drawn, is reported with
this warning.

One fit takes about 0.09 s in racing and solar and 0.15 s in rivers on one core. Half a million fits for each simulator
come to about 12 hours on 4 cores.

## What can tuning do about each bug by itself?

Every bug was tested alone on 8 trial units from 8 places. The full table is [bugs/one_bug.csv](bugs/one_bug.csv).

| | Racing | Rivers | Solar | All |
|---|---:|---:|---:|---:|
| **Cancelled**: the wrong simulator can be tuned to give the right output | 10 | 1 | 24 | 35 |
| of these on the list already | 3 | 0 | 16 | 19 |
| **Never worse**: the right simulator can be tuned to give the wrong output | 13 | 2 | 31 | 46 |
| of these cancelled as well | 9 | 1 | 23 | 33 |

"Can be tuned" means to within 0.1% of the average value, in more than half of the units. The limits on the settings stop
some bugs from being cancelled everywhere, even some of the 19 that cancel on paper.

- Fixing a cancelled bug changes nothing once the simulator is tuned again. Fixing a never-worse bug can only help or do
  nothing. Both pull the main number down for reasons that have nothing to do with the data.
- In solar 32 of 130 bugs are one or the other, in racing 14 of 78, in rivers 2 of 135. So the main number is not directly
  comparable between simulators, and it is also reported without them, as planned.
- One bug does nothing at all: P04-S1 adds 12 hours instead of taking them off, which turns the hour angle by
  exactly one full circle. It will be dropped in the trial run, as the design says.
- Four racing bugs (R07-N2, R07-N3, R11-N2, R11-N3) never gave a finite lap here. They are up for the "cannot run" rule in
  the trial run.

## How well do the bug-free simulators fit?

| | Units | Typical unit | Units under half |
|---|---:|---:|---:|
| Racing, main | 583 | 96.1% of the variance | 0 |
| Rivers, main | 5250 | 78.7% | 194 |
| Solar, main | 787 | 91.1% | 5 |

What drops out is in [04-data.md](04-data.md). The design asks for 80% in solar.

Some tuned settings end at a limit even without bugs. Rivers end at the lowest groundwater exchange in 3% of the main
years, and about 1 racing lap in 80 ends at some limit. Solar does it far more: the heat loss is zero in 223 of 787 years
and the running temperature is at one of its limits in 390. In 141 of those 390 the heat loss is zero, so the running
temperature has no effect at all. For the rest the likely reason is that daily energy says little about it, but that was
not tested.

## What this says about the plan

Conditions for the freeze (section 8 of the design):

| | | |
|---|---|---|
| 1 | bug-free versions match their references | met |
| 2 | every switch equals the second program | met |
| 3 | the search passes both tests | met on sets that count, not met for rivers as drawn |
| 4 | enough places | met: 11 circuits, 211 rivers, 145 varied and 38 ten-year solar systems |
| 5 | typical solar fit of 80% | met: 91% |
| 6 | the table script runs on trial output | phase 6 |

Still open for the trial run: which bugs are dropped, how many draws it takes to get 200 sets that count, and the table
script. In the tests above it took 2.3 draws to get one in racing, 3.2 in rivers and 2.1 in solar.

## Running it

The data scripts in [get_data/](get_data/) come first. Then, in `sims/`, after `cargo build --release`:

| | |
|---|---|
| `python make_places.py` | writes the equations into the code again |
| `python check_right.py` and `target/release/check_racing 2024 2025` | the bug-free versions against hydrogr, pvlib and apex-14 |
| `python check_bugs.py racing`, then `rivers` and `solar` | every switch against the second program |
| `target/release/check_ties` | does rounding decide a result |
| `target/release/check_search racing long 25` | the search tests: `long` or `known`, with `drawn` before the number for sets as drawn |
| `target/release/one_bug > ../bugs/one_bug.csv` | what tuning can do about each bug |
| `target/release/fit_units racing`, then `python drop_units.py` | bug-free fits, and the units that drop out |

The checks in Python need numpy, pandas, hydrogr 1.2.2 and pvlib 0.16.2.
