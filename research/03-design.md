# Phase 3: study design

Written on 27 December 2026, before any main run. The simulators for the main study are not built yet, and none of its
bug sets has been run on anything. The pilot used an older, shorter list made by hand. Phases 5 and 6 build and test
everything below. After the trial run the code and this design are frozen in one commit, named in the log at the bottom.
Every later change goes in that log too, with its reason.

The question, the terms and the predictions P1 to P7 are in [01-question.md](01-question.md) and stay as they are.

## The study in short

| | |
|---|---|
| Simulators | a lap simulator, a river-flow model, a solar-panel model |
| Bugs | 343, made by a rule from every equation: [bugs/list.md](bugs/list.md) |
| Bug sets | 200 for each simulator, 5 bugs each |
| Data for each set | 8 units from one place, and 8 units from 8 places |
| Judging | straight away, after re-tuning, and after re-tuning on data the tuning never saw |
| Main number | share of single correct fixes that raise the error by more than 1% after re-tuning |
| Control | the same sets on simulated data, where the planted bugs are the only thing wrong |

## 1. Simulators

| | Racing | Rivers | Solar |
|---|---|---|---|
| What it is | apex-14's point-mass lap simulator, as it ships | GR4J, with evaporation worked out from temperature | the PVWatts chain, with textbook sun angles |
| Input | circuit map | daily rain and temperature | half-hourly sunlight, temperature and wind |
| Output that is scored | speed every 10 m of the lap | daily river flow | daily energy |
| Unit | one lap | one water year | one calendar year |
| Error | RMS difference in speed | RMS difference in the square root of flow | RMS difference in daily energy |
| Checked against | the original code in this repository | hydrogr and pyet | pvlib |

The error of a data set is the mean over its 8 units. The square root in rivers is the usual way to stop a few floods
from deciding everything. Rivers run one extra year before the scored one, so that the starting water level does not
matter. The other two have no memory from one unit to the next.

The settings that get tuned are the numbers an outside user could not look up:

| Simulator | Setting | Untuned value | Limits |
|---|---|---|---|
| racing | downforce coefficient | 2.8 | 0.05 to 25 |
| | drag coefficient | 1.1 | 0.01 to 8 |
| | engine force | 11 000 N | 550 to 66 000 N |
| | brake force | 25 000 N | 2 500 to 125 000 N |
| | tyre grip | 1.55 | 0.5 to 5 |
| rivers | x1, soil store | 350 mm | 10 to 5000 mm |
| | x2, exchange with groundwater | 0 mm a day | -20 to 20 mm a day |
| | x3, routing store | 90 mm | 1 to 1000 mm |
| | x4, time base | 1.7 days | 0.5 to 20 days |
| solar | panel power after losses | 0.86 of the rated size | 0.1 to 10 times the rated size |
| | loss with heat | -0.47% per °C | -2% to 0 per °C |
| | running temperature (NOCT) | 45 °C | 20 to 100 °C |
| | inverter limit | the rated size / 1.1 | 0.1 to 10 times the rated size |

The untuned values come from outside this study: apex-14's preset, the medians in Perrin et al. (2003) and the PVWatts
defaults. The limits are wide on purpose. Wide limits help tuning absorb bugs, which works against P1.

## 2. Bugs

**The rule.** [bugs/equations.txt](bugs/equations.txt) holds every equation, one for each place in the code: 13 in
racing, 21 in rivers, 16 in solar. Signs, terms, fixed numbers and quantities with units are marked.
[bugs/make_bugs.py](bugs/make_bugs.py) then applies the same four mistakes to every mark:

| Type | What happens |
|---|---|
| Wrong sign | each plus or minus is flipped, one at a time |
| Missing term | each added or subtracted term is left out, and each side of a limit, one at a time |
| Wrong number | each fixed number is doubled and halved, powers included |
| Unit mix-up | each speed, length, mass, temperature, angle, depth, time, energy or sunlight value is used in one other common unit |

Nobody picks or skips a bug by hand. That gives 78 bugs in racing, 135 in rivers and 130 in solar. The lap time formula
is left out because lap time is not scored. Steps that are not equations, such as loops and lookups, get no bugs.

The bug-free equations are right as far as we can test them: the solar and river ones agree with independent libraries
([bugs/check_equations.txt](bugs/check_equations.txt)). The racing ones are copied from apex-14's code and get their
check in phase 5.

Doubled powers and flipped units can wreck a simulator. They stay in: deciding which bugs are "realistic" would be a
choice made by hand. The checks in section 6 show what happens without them.

**When a bug is dropped.** Two reasons only, both tested in the trial run with one bug at a time, and each dropped bug is
listed with its reason in `bugs/dropped.csv`:

1. It does nothing: the output moves by less than 0.1% in every trial unit, at the untuned settings and the bug-free
   tuned ones.
2. It cannot run: no settings give a finite result in at least one trial unit in twenty.

**Bugs that tuning can cancel completely.** If drag is doubled by mistake, a drag coefficient half as big gives the same
simulator. After re-tuning such a fix changes nothing, by construction. There are 19 of these (3 in racing, 16 in
solar), worked out from the equations, confirmed by calculation and marked in the list. They count in the main number,
which they can only lower, and the share is also reported without them. Phase 5 looks for more of them on simulated
data: a bug is cancelled if the tuned simulator with only that bug gets the bug-free output back to within 0.1%.

**Drawing a set.** [bugs/draw_sets.py](bugs/draw_sets.py) draws 5 different places, then for each one a mistake type,
then a bug of that type, all with equal chances. Two more bugs from other places go with each set for the test of wrong
changes. The seeds are already in the script.

## 3. How many bug sets

200 for each simulator. The number was worked out from the pilot ([pilot/size.py](pilot/size.py)):

| | 100 sets | 200 sets |
|---|---|---|
| Rivers: width of the range on "one place minus varied" | ±1.8 points | ±1.3 points |
| Rivers: chance of seeing a true difference of 2 points | 63% | 89% |
| Rivers: chance of seeing a true difference of 3 points | 94% | over 99% |
| Racing: chance of seeing a true difference of 2 points | 99% | over 99% |

The plan was about 100. Twice as many costs a few hours of computing and brings a 2-point difference within reach. The
number is fixed: no early stop, and no extra sets after seeing results.

## 4. Data

| | Racing | Rivers | Solar |
|---|---|---|---|
| Measured series | qualifying telemetry, OpenF1 | daily flow, USGS | daily energy, PVDAQ (OEDI) |
| Input | circuit maps, TUMFTM | Daymet weather at the gauge | NSRDB satellite sunlight, 4 km grid |
| Places | about 14 circuits | about 235 rivers | about 100 regions, 30 or more with ten good years |

A bug set gets its own places, drawn at random with a fixed seed. **One place** is 8 laps from at least 4 cars in one
session, 8 years of one river or 8 years of one solar system. **Varied** is one unit from each of 8 places. Both use the
same bug set, so they are compared pair by pair.

**Data kept apart.** For every unit used in tuning, 2 more units from the same place (in racing also the same car) are
set aside and never tuned on. They serve only the third way of judging and the harm test.

**Data the pilot saw.** The predictions came from the pilot, so its 16 rivers and its laps are not used again. The trial
run also uses its own places in rivers and solar, and its own laps in racing.

**What gets thrown out.** These rules use the data alone or the bug-free simulator. None of them looks at a bug.

| | Rule |
|---|---|
| Circuit | the map's length is within 0.6% of today's lap, the session was dry |
| Lap | soft tyres, no gap in the telemetry over 1.35 s, ends within 8 m of where it started, start line within 10 m of the circuit's median, time within 3% of the car's best |
| River | on the CAMELS list, under 10% of rain falling as snow, 50 to 2500 km², flow between 10 and 95% of rain, aridity under 1.5 |
| River year | flow on at least 95% of days |
| Solar system | fixed panels, one known tilt of 5° or more, known direction, in the 48 states, one system for each 60 km region, drawn at random |
| Solar year | energy on at least 330 days, and no more than 5% of days with almost none |
| Any unit | the bug-free tuned simulator explains less than half of the variance |

A unit that drops out is replaced by the next one in the random order. The number dropped by each rule is reported.
The last rule makes every simulator a reasonable one before bugs go in. In the pilot it would have dropped 2 of 187
river-years.

Solar systems appear by number only. Many are on private roofs, so names and coordinates stay out of our files. Racing
laps carry no driver names.

## 5. Tuning

Every version of a simulator gets the same search: random starting points, then least squares from the best ones, then a
direct search to finish. After all 32 versions of a bug set are tuned, each is tuned again from the settings of its
neighbours, the versions with one bug more or one bug less. The best result counts.

A missed best fit can look like a real change, so the search has to pass two tests in the trial run:

- on simulated data it gets the known answer back, to within 0.1% of the signal, in at least 99% of 200 cases
- on real data a search ten times as long lowers the error by more than 0.5% in no more than 1% of 300 random cases

If it fails, the search is made longer until it passes. The measured gap goes in the paper.

If a run gives a number that is not finite, those settings count as infinitely bad. A version with no working settings
counts as worse than any version that has them.

## 6. Experiments

For each bug set and each data set, all 32 versions are tuned: no bugs, every mix, all five. The comparisons all come
from that table.

| Experiment | What is compared | Answers |
|---|---|---|
| **How often** | all 80 single fixes, straight away and re-tuned, one place and varied | P1, P2, P3 |
| **Loop** | the keep-if-better loop from all 5 bugs, 200 random orders for each set, one place and varied, with re-tuning | P4 |
| **Control** | the same sets, with the measured series replaced by the bug-free tuned output | P5 |
| **Harm** | where each loop ends, against the bug-free version, on the units set aside | P6 |
| **Wrong changes** | the 2 outside bugs added to each of the 32 versions, straight away and re-tuned | P7 |

Second results, planned now and reported whatever they show:

- the re-tuned fix judged on the units set aside
- several bugs fixed at once, 1 to 5, to test "fix in batches, then re-tune" and to compare with Dommenget and Rezny
- fixes judged at the untuned values, to separate errors that cancel by chance from errors that tuning made cancel
- one shared group of settings for the whole data set, except across different rivers
- results by mistake type, by number of bugs left, and by which pairs of places cancel
- without the bugs tuning can cancel
- without obvious bugs, those that alone more than double the tuned error in the typical unit
- the control by number of bugs left, next to the 2018 climate study

Anything else that turns up is labelled as found afterwards.

## 7. Rules for counting

- **Looks worse:** the error rises by more than 1%. **Looks better:** it falls by more than 1%.
- **Loop:** a fix is kept if the error falls by more than 0.1%. A blocked fix raises it by more than 0.1%.
- **Floor:** a change smaller than 0.01% of the average measured value is no change. This only matters in the control,
  where the error can be zero.
- **Main number:** each bug set gives one share out of 80. The result is the mean over the 200 sets.
- **Range:** the middle 95% of 10 000 resamples of the bug sets. Racing has few places, and one place supplies several
  sets, so results for one place are also resampled by place and the wider range is reported.
- **Differences** (one place against varied, real against simulated) are taken within each bug set first.

| | How it is decided |
|---|---|
| P1 | varied and one place each: the re-tuned share and its range against 5% |
| P2 | re-tuned share divided by the straight-away share, against one half |
| P3 | re-tuned share for one place minus varied, and its range, against 5 points |
| P4 | share of loops from one place that end with a blocked fix, and its range, against 25% |
| P5 | share that looks worse from versions with one bug left, real minus simulated, and its range against zero |
| P6 | share of loops that end more than 5% worse than the bug-free version on unseen data, against one third |
| P7 | rise in wrong changes that look better, from straight away to re-tuned, minus the same rise for correct fixes |

A prediction about "all three simulators" fails if one of them fails. Failures are reported as plainly as the rest.

## 8. Trial run and freeze

The trial run (phase 6) uses 12 bug sets for each simulator, with other seeds and other places. It may change these
things only: the dropped bugs, the length of the search, and the number of places that pass the data rules. Its numbers
are not mixed into the main results. The main runs start when all of these hold:

1. The bug-free simulators match their references: racing to 0.00001 m/s, rivers to 0.00001 mm, solar to 0.1%.
2. Every bug's switch gives the same numbers as a second program built straight from the equations in `bugs.csv`.
3. The search passes both tests in section 5.
4. Racing has at least 10 circuits, rivers at least 200 rivers, solar at least 40 regions, 30 of them with ten good
   years.
5. The typical solar unit has a bug-free fit that explains at least 80% of the variance.
6. The script that turns raw tables into the paper's numbers runs on the trial output.

If solar fails 4 or 5, a snow model on mountain snow records takes its place, with a bug list made by the same rule and
logged here before it runs.

The main runs are done once. Each output file records the commit, seed, settings and computing time.

## 9. Trying to break the result (phase 8)

Fixed now so that they cannot be picked later: cutoffs of 0.1, 0.5, 2 and 5%; mean absolute error instead of RMS; plain
flow in rivers; three tuned settings in racing, as in the pilot; a search ten times as long on 20 sets; leaving out one
circuit, region or mistake type at a time; and the planted bugs against real ones from public changelogs.

## What this design cannot show

- How common such bugs are in real projects. The share belongs to this list of bugs.
- What happens in simulators with hundreds of settings. These have 4 or 5.
- Whether 5 bugs is a realistic number. Results by number of bugs left show how much it matters.
- Mistakes that are not in an equation, such as wrong loops, wrong files or mixed-up columns.

## Log of changes

| Date | Change | Reason |
|---|---|---|
| 27 Dec 2026 | 200 bug sets, not about 100 | brings a 2-point difference within reach for a few hours of computing |
| 27 Dec 2026 | racing tunes 5 settings, the pilot's main number used 3 | brake force and grip cannot be looked up either. The pilot's loop runs with 5 gave 11 to 15%, against 16% with 3, so this does not favour P1 |
| 27 Dec 2026 | solar uses satellite sunlight and daily energy, not the sunlight sensors of 44 systems | those sensors measure light on the panel, which skips the sun-angle equations and leaves about six places for bugs. Daily energy also has far more regions, about 100 against 13 |
| 27 Dec 2026 | the bug list comes from a script | the pilot's list was made by hand |
