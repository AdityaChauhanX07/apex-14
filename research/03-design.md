# Phase 3: study design

Written on 27 December 2026, before any main run. The simulators for the main study are not built yet, and none of its
bug sets has been run on anything. The pilot used an older, shorter list made by hand. Phases 5 and 6 build and test
everything below. After the trial run the code and this design are frozen in one commit, named in the log at the bottom.
Every later change goes in that log too, with its reason. A review by an AI language model on 30 December changed several rules before any data
for the main study were downloaded. The author approved the bug list the same day.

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
| Control | the same sets on simulated data, once clean and once with realistic errors that have nothing to do with the simulator |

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
from deciding everything. "Variance" below always means the variance of the scored series in the unit: speed, square root
of flow, daily energy.

Rivers run four extra years before the scored one, so that the starting water level does not matter. One year is not
enough: on the pilot's rivers, starting the soil store at 10, 30 or 90% then still moves the error by more than 1% in 8
of 16. After four years only one river moves, and the bug-free fit is too poor to keep that river anyway. Every version
starts with the soil store at 30% and the routing store at 50%. The other two simulators have no memory from one unit to
the next.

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

**What the rule does not touch.** The first term of a sum is never left out (direct sunlight in P11, for example). The
number 1, square roots and `max(0, x)` are left alone. So the list covers most single slips in an equation, not all.

Doubled powers and flipped units can wreck a simulator. They stay on the list: deciding which bugs are "realistic" would
be a choice made by hand. What counts is whether the whole set still passes for a working simulator, and a rule decides
that:

**Which sets count.** A bug set counts only if the simulator with all five bugs in, once tuned, still explains at least
half of the variance in the typical unit, on the one-place data and on the varied data. The bug-free simulator has to
pass the same bar. The typical unit is the median of the 8. A set that fails is replaced by the next one in the random
order. The number replaced is reported, and so is the main number for the first 100 sets as drawn, without this rule.
The trial run uses the rule too. "Once tuned" means the first round of the search here, each unit by itself (section 5).

The question is about tuned simulators that people trust, and nobody trusts one that misses most of the data. The rule
looks only at the version with all five bugs and never at a fix. It leans towards P1: on the pilot's tables it moves the
re-tuned share from 16 to 20% in racing, from 14 to 15% for one river and from 12 to 14% for eight rivers. That is why
the number without the rule is reported next to it.

**When a bug is dropped.** Two reasons only, both tested in the trial run with one bug at a time, and each dropped bug is
listed with its reason in `bugs/dropped.csv`:

1. It does nothing: the output moves by less than 0.1% in every trial unit, at the untuned settings and the bug-free
   tuned ones.
2. It cannot run: no settings give a finite result in at least one trial unit in twenty.

**What counts as a failed run.** A run fails if any step inside it gives a number that is not finite, even if a later
step would hide it. An ordinary `min` hides such numbers silently, so every step is checked. The bug-free code has its
own guards, and these are not failures: corner speed is capped at 200 m/s and never drops below 0.1 m/s, no grip is left
when the sideways force uses all of it, rivers cannot hold less than no water and a flow below zero scores as no flow,
direct light is zero when the sun is less than 2 degrees above the horizon or behind the panel, and power is never below
zero. In rivers the input of the arccos that gives the sunset angle (W02) is held between -1 and 1, as the library pyet
does.

**Ties.** At the limit of a corner the sideways force and the grip are equal, up to rounding. The guard "no grip is left"
then hangs on the last digit of the computer. The bug-free code does not care, but with 8 of the 78 racing bugs (R07 and
R11, types S1, M1, N1 and N4) it means all grip or none, and the error of a typical lap jumps by 3 to 4% when the settings
change by a hundred-millionth. So forces that agree to 12 digits count as equal, and no grip is left.

**Bugs that tuning can cancel completely.** If drag is doubled by mistake, a drag coefficient half as big gives the same
simulator. After re-tuning such a fix changes nothing, by construction. There are 19 of these (3 in racing, 16 in
solar), worked out from the equations, confirmed by calculation and marked in the list. They count in the main number,
which they can only lower, and the share is also reported without them. Phase 5 looks for more of them on simulated
data: a bug is cancelled if the tuned simulator with only that bug gets the bug-free output back to within 0.1%. It found
16 more, and all 19 came out again ([bugs/one_bug.csv](bugs/one_bug.csv)).

**Fixes that can never look worse.** The other direction matters as well. If the right equation can copy the wrong one
with some setting, re-tuning makes the fix at least as good as the bug, whatever the data say. A panel model without the
temperature term, for example, equals the right one with no heat loss. Phase 5 looked for these the same way. There are 46,
of which 33 are cancelled bugs as well. They are marked in the same table and reported like the 19.

**Drawing a set.** [bugs/draw_sets.py](bugs/draw_sets.py) draws 5 different places, then for each one a mistake type,
then a bug of that type, all with equal chances. Two more bugs from other places go with each set for the test of wrong
changes. The seeds are already in the script. It can go on drawing for as long as the rule above needs replacements, and
the sets drawn so far never change.

## 3. How many bug sets

200 for each simulator. The number was worked out from the pilot ([pilot/size.py](pilot/size.py)):

| | 100 sets | 200 sets |
|---|---|---|
| Rivers: width of the range on "one place minus varied" | ±1.8 points | ±1.3 points |
| Rivers: chance of seeing a true difference of 2 points | 63% | 89% |
| Rivers: chance of seeing a true difference of 3 points | 94% | over 99% |
| Racing: chance of seeing a true difference of 2 points | 99% | over 99% |

The plan was about 100. Twice as many costs a few hours of computing and brings a 2-point difference within reach. The
number is fixed: 200 sets that pass the rule in section 2, no early stop, and no extra sets after seeing results. The
review expects this to take about 560 draws in racing, 1200 in rivers and 300 in solar. A replaced set costs one tuned
version, not 32.

## 4. Data

| | Racing | Rivers | Solar |
|---|---|---|---|
| Measured series | qualifying telemetry, OpenF1 | daily flow, USGS | daily energy, PVDAQ (OEDI) |
| Input | circuit maps, TUMFTM | Daymet weather at the gauge | NSRDB satellite sunlight, 4 km grid |
| Places | 11 circuits, 2025 season | 211 rivers | 148 regions for varied data, 38 with ten good years for one place |

The counts are those of phase 4, see [04-data.md](04-data.md).

A bug set gets its own places, drawn at random with a fixed seed. **One place** is one lap from each of 8 cars in one
session, 8 years of one river or 8 years of one solar system. **Varied** is one unit from each of 8 places. Both use the
same bug set, so they are compared pair by pair. The 8 cars are drawn too, among those with three clean laps there and one
on at least 2 circuits the bug set does not use. The lap is the car's fastest. Every set and every unit is fixed in advance
in [runs/](runs/), and [runs/check_plan.py](runs/check_plan.py) checks them against these rules. Sunlight is slow to download, so each solar system has its years drawn
once: 8 and 2 set aside for one place, 1 and 2 for varied data.

**Data kept apart.** Each group of tuned settings is also scored on data it was never tuned on. These serve only the
third way of judging and the harm test.

| | Set aside |
|---|---|
| Racing, same circuit | 2 other laps of the same car in the same session |
| Racing, other circuits | the same car's fastest lap on 2 circuits this bug set does not use, same season |
| Rivers and solar, one place | 2 other years, the same 2 for all 8 units |
| Rivers and solar, varied | 2 other years of each of the 8 places |

In racing the harm test uses the other circuits. Two laps of one car in one session are close to copies: they differ by
1.4 m/s, while the bug-free simulator misses by 2 to 4 m/s, so they say little about new data. Judging re-tuned fixes on
unseen data is reported for both.

**Data already seen.** The predictions came from the pilot, so its 16 rivers and its laps stay out of the main runs. So do
the solar systems looked at while the design was written or reviewed: 14 for a bug-free test fit, and 10176, 10200, 10323,
10618, 10746, 10805, 10905 and 11685 with bugs from the new list. The trial run uses places of its own in rivers (24)
and solar (6 for one place, 18 for varied data). In racing it uses the 2024 season, which the pilot used too, and the main
runs use 2025. The trial has fewer circuits, so it also takes sessions with some rain if every car stayed on dry tyres, and
its varied data are tested on other circuits of its own.

**What gets thrown out.** These rules use the data alone or the bug-free simulator. None of them looks at a bug.

| | Rule |
|---|---|
| Circuit | the map's length is within 0.6% of today's lap, a typical lap stays within 15 m of the map's centre line, the session was dry, 8 cars have three clean laps |
| Lap | soft tyres, no gap in the telemetry over 1.35 s, ends within 8 m of where it started, start line within 10 m of the circuit's median, time within 3% of the car's best. Up to three a car, fastest first |
| River | on the CAMELS list, under 10% of rain falling as snow, 50 to 2500 km², flow between 10 and 95% of rain, aridity under 1.5 |
| River year | flow on at least 95% of days |
| Solar system | fixed panels, one known tilt of 5° or more, known direction, in the 48 states. One system for each 60 km region, drawn at random. For one-place data the draw is among the systems with ten good years |
| Solar year | energy on at least 330 days, no more than 5% of days with almost none (under 2% of that year's typical day), no more than 1% of days above 10 hours at the rated size, and all years used from one system within a factor of 1.3 of each other |
| Any unit | the bug-free tuned simulator explains less than half of the variance |

A unit that drops out is replaced by the next one in the random order. The number dropped by each rule is reported.
The last rule makes every simulator a reasonable one before bugs go in. In the pilot it would have dropped 2 of 187
river-years.

Solar systems appear by number only. Many are on private roofs, so names and coordinates stay out of our files. Racing
laps carry no driver names.

## 5. Tuning

Every version of a simulator gets the same search: random starting points, then least squares from the best ones, then a
direct search to finish. After all 32 versions of a bug set are tuned, each is tuned again from the settings of its
neighbours: the versions with one bug more or one bug less, and the same version on the other 7 units. The best result
counts. At the end each version also tries the settings of all other versions of the same unit, and is tuned again from the
best of them if they do better.

A missed best fit can look like a real change, so the search has to pass two tests in the trial run:

- on simulated data it gets the known answer back, to within 0.1% of the signal, in at least 99% of 200 cases
- on real data a search ten times as long lowers the error by more than 0.5% in no more than 1% of 300 random cases

Both tests use versions with 0 to 5 bugs in, because bugs make the search harder. They run the whole procedure,
second round included, on bug sets as they are drawn. The long test is repeated on sets that count (section 2), because
the main number comes from those. The pilot's quick search would not pass: on the new list it ended more than 0.5% above a
longer one in 12% of racing, 15% of river and 2% of solar cases (the review's figures).

If it fails, the search is made longer until it passes. The measured gap goes in the paper. The results are in
[05-simulators.md](05-simulators.md). One case, rivers as drawn, still fails, and the author accepted that with a warning
in the paper.

If a run fails (section 2), those settings count as infinitely bad. A version with no working settings
counts as worse than any version that has them.

## 6. Experiments

For each bug set and each data set, all 32 versions are tuned: no bugs, every mix, all five. The comparisons all come
from that table.

| Experiment | What is compared | Answers |
|---|---|---|
| **How often** | all 80 single fixes, straight away and re-tuned, one place and varied | P1, P2, P3 |
| **Loop** | the keep-if-better loop from all 5 bugs, worked out over all orders, one place and varied, with re-tuning | P4 |
| **Clean control** | the same sets, with the measured series replaced by the bug-free tuned output | how often a fix looks worse when the other bugs are the only thing wrong |
| **Noisy control** | the same, plus the unit's own real misfit moved to the wrong time | P5 |
| **Harm** | where each loop ends, against the bug-free version, on the data set aside | P6 |
| **Wrong changes** | the 2 outside bugs added to each of the 32 versions, straight away and re-tuned | P7 |

**Why two controls.** In the clean control, fixing the last bug brings the error to exactly zero, so with one bug left a
fix can never look worse. That is arithmetic and says nothing about P5. The noisy control can fail. It takes the
difference between the measured series and the bug-free tuned output, shifts it in time and adds it to the bug-free tuned
output. The errors then have the size and the rhythm of the real ones, but no link to what the simulator gets wrong. In
rivers and solar the shift is a random 30 days or more in either direction, wrapping round the year. In racing it is a
random tenth of the lap or more, wrapping round the lap. If fixes look worse on real data but not here, the cause is what
the simulator leaves out, not noise.

**Share among visible fixes.** Many bugs barely move the error once the simulator is tuned, above all in solar, and a fix
that cannot be seen cannot look worse. So the main number comes with a second one: of the fixes that move the error by
more than 1% in either direction, the share that moves it up. In the pilot, after re-tuning, that is 25% in racing, 19%
for one river and 16% for eight rivers. A low main number with a high second number means "hard to see", not "safe".

Other results, planned now and reported whatever they show:

- the re-tuned fix judged on the data set aside
- the first 100 sets as drawn, without the rule on wrecked simulators
- several bugs fixed at once, 1 to 5, to test "fix in batches, then re-tune" and to compare with Dommenget and Rezny
- fixes judged at the untuned values, to separate errors that cancel by chance from errors that tuning made cancel
- one shared group of settings for the whole data set, except across different rivers. The error is then the root of the
  mean squared error over the 8 units, which is what the shared settings are tuned to
- results by mistake type, by number of bugs left, and by which pairs of places hide each other, counted on the clean
  control, where the second bug is the only possible reason
- without the bugs tuning can cancel, and without the fixes that can never look worse
- without obvious bugs, those that alone more than double the tuned error in the typical unit
- the controls by number of bugs left, next to the 2018 climate study
- real minus clean control, re-tuned share, for all fixes and for fixes with two or more bugs left. In the clean control a
  fix can only look worse because of the other bugs that are still in
- why a fix looks worse: of all fixes that look worse on real data, re-tuned, the share that also looks worse on the clean
  control (the other bugs alone are enough), the share whose bug, as the only one in, also looks worse to fix on real data
  (the simulator's own flaws alone are enough), the share with both reasons and the share with neither
- the main number with every unit's error divided by its own bug-free tuned error, so that all 8 units count the same.
  Errors are averaged as they are, so a big solar system or a wet river weighs more than a small one

Anything else that turns up is labelled as found afterwards.

## 7. Rules for counting

- **Looks worse:** the error rises by more than 1%. **Looks better:** it falls by more than 1%.
- **Loop:** a fix is kept if the error falls by more than 0.1%. A blocked fix raises it by more than 0.1%.
- **Floor:** a change smaller than 0.01% of the average measured value is no change. This only matters in the control,
  where the error can be zero.
- **Main number:** each bug set gives one share out of 80. The result is the mean over the 200 sets. Each simulator has its
  own number. They are never averaged: a sentence about all three gives the lowest and the highest.
- **Shares among some of the fixes**, such as one mistake type, are taken over all those fixes together. Leaving bugs out
  works like the main number: each set gives its share among the fixes that are left.
- **Range:** the middle 95% of 10 000 resamples of the bug sets. Where there are few places, racing for both kinds of data
  and solar for one place, each resample draws the places again as well, and a unit counts as often as its place was
  drawn. That is its weight in the error of its data set, and a bug set counts with the summed weight of its units.
- **Differences** (one place against varied, real against simulated) are taken within each bug set first.

A prediction **holds** if the whole range is on its side of the line, **fails** if the whole range is on the other side,
and is **unsettled** in between. One about all three simulators holds if it holds in all three and fails if it fails in
one. The same goes for the two kinds of data: P1, P2, P5, P6 and P7 are about both.

| | The number | Its side of the line |
|---|---|---|
| P1 | re-tuned share, for one place and for varied data | above 5% |
| P2 | re-tuned share divided by the straight-away share, for both | below one half |
| P3 | re-tuned share for one place minus varied | between -5 and 5 points |
| P4 | share of loops from one place that end with a blocked fix | above 25% |
| P5 | share that looks worse from versions with one bug left, real minus noisy control | above zero |
| P6 | share of loops that end more than 5% worse than the bug-free version on unseen data | below one third |
| P7 | rise in wrong changes that look better, from straight away to re-tuned, minus the same rise for correct fixes | below zero |

All of them are reported, whichever way they go.

## 8. Trial run and freeze

The trial run (phase 6) uses 12 bug sets for each simulator, with other seeds and other places. It may change these
things only: the dropped bugs, the length of the search, and the number of places that pass the data rules. Its numbers
are not mixed into the main results. The main runs start when all of these hold:

1. The bug-free simulators match their references: racing to 0.00001 m/s with the tie rule off, rivers to 0.00001 mm,
   solar to 0.1% (RMS over the days of a year, as a share of a typical day).
2. Every bug's switch gives the same numbers as a second program built straight from the equations in `bugs.csv`.
3. The search passes both tests in section 5.
4. Racing has at least 10 circuits, rivers at least 200 rivers, solar at least 100 regions for varied data and 30 with
   ten good years.
5. The typical solar unit has a bug-free fit that explains at least 80% of the variance.
6. The script that turns raw tables into the paper's numbers runs on the trial output.

If solar fails 4 or 5, a snow model on mountain snow records takes its place, with a bug list made by the same rule and
logged here before it runs.

The main runs are done once. Each output file records the commit, seed, settings and computing time. One fit takes 18 to
30 ms on one core with the pilot's search, and the design needs about half a million for each simulator. That is about 5
hours on 4 cores for all three, and several times that if the search has to be longer.

When the design is frozen it also gets a timestamp from an outside archive, because commit dates can be set by hand. It
covers [runs/frozen.txt](runs/frozen.txt), which names the frozen commit and the SHA-256 of the design, the bug lists and
the three plans.

The runs go in pieces of up to two hours. After each piece the finished sets are pushed, packed, to `runs/raw/parts/`. The
main results are not opened before all three simulators have their 200 sets.

## 9. Trying to break the result (phase 8)

Fixed now so that they cannot be picked later: cutoffs of 0.1, 0.5, 2 and 5%; mean absolute error instead of RMS; plain
flow in rivers; three tuned settings in racing, as in the pilot; a search ten times as long on 20 sets; leaving out one
circuit, region, mistake type or bug at a time, because in racing two bugs are each in about a fifth of the sets; and the
planted bugs against real ones from public changelogs.

The reruns use the 200 sets that count in the main runs, the same units, the 32 versions without outside bugs, real data
only, one place and varied. A set stays in even if it would not count under the changed score. Each rerun gives the share
straight away and re-tuned, and the difference to the main runs set by set.

- **Mean absolute error:** versions are tuned and judged by it. The search keeps whichever settings have the lower mean
  absolute error, and has to pass the ten-times test of section 5 on 100 cases.
- **Plain flow:** rivers without the square root, tuned and judged that way.
- **Three settings in racing:** downforce, drag and engine force, as in the pilot. Brake force and grip stay at their
  untuned values.
- **Search ten times as long:** the first 20 sets that count for each simulator.
- **Other cutoffs** change what counts as "looks worse". The loop keeps its 0.1%.
- **Leaving out** a bug means leaving out the sets that contain it. Leaving out a mistake type means leaving out its fixes.
  Leaving out a circuit or a region means leaving out its units from every average, and a set with no units left. A region
  is the first two digits of the gauge number in rivers, which stand for the large river basin, and a square of 5 degrees of
  latitude by 10 of longitude in solar, shown by a number only.
- **Real bugs:** every entry under "Bug fixes" in pvlib's "What's new" pages, in airGR's NEWS on CRAN and in VIC's release
  notes. An entry listed twice in the same words counts once. An entry counts if a calculation gave a wrong number. Each one
  is sorted into wrong sign, missing term, wrong number, unit mix-up, another kind of mistake, or "the text does not say".
  That is done twice, each time from scratch by an AI language model that gets only the rules and the texts, in another
  random order. The paper gives the share of the four types among the entries that name the mistake, next to their share
  among all that count, from both rounds, for pvlib, airGR and VIC separately. It also says how often the two rounds agree.
  The author sorts 50 random entries as well, without seeing the other answers, and the paper says how often both agree
  that an entry counts or not, and how often on the kind of mistake where both count it. pvlib and airGR are the closest
  relatives of the solar and the river simulator. VIC is a river and land model and our own choice, made because the
  records of ESM-Bench are not public. No such log is known for lap simulators.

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
| 30 Dec 2026 | the author approved the 343 bugs | asked for by the plan |
| 30 Dec 2026 | a set counts only if the tuned simulator with all five bugs still explains half of the variance. The first 100 sets are also reported without this rule | the review, by an AI language model, built all three simulators from the list: with five bugs in, 64% of racing sets, 83% of river sets and 32% of solar sets miss that bar. Nobody would trust those simulators, so they are not what the question is about. The rule leans towards P1, by 1 to 4 points in the pilot |
| 30 Dec 2026 | a second, noisy control, and P5 is judged on it | the clean control cannot fail with one bug left: the last fix always brings the error to zero |
| 30 Dec 2026 | rivers run 4 extra years, not 1 | repeated on the pilot's rivers: with 1 year the starting level moves the error by more than 1% in 8 of 16, with 4 years in 1, which fails the bug-free fit rule |
| 30 Dec 2026 | one-place solar data are drawn among systems with ten good years | drawing one system per region first leaves too few regions with ten good years |
| 30 Dec 2026 | one lap from each of 8 cars, not 8 laps from at least 4 cars | with laps set aside for every lap used, hardly any car had enough. 27 of the pilot's 32 cars have the 3 laps needed now |
| 30 Dec 2026 | the same 2 years are set aside for all 8 units of one place | the old wording could be read as 16 extra years |
| 30 Dec 2026 | racing's harm is tested on another circuit | two laps of one car in one session differ by 1.4 m/s (241 pairs in the pilot), so they are nearly copies |
| 30 Dec 2026 | racing's trial run uses the 2024 season and the main runs use others | keeps the pilot's and the trial's laps away from the main runs |
| 30 Dec 2026 | what the bug rule skips is written down | "nobody skips a bug by hand" was not quite true |
| 30 Dec 2026 | what counts as a failed run is written down | four racing bugs (R07-N2, R07-N3, R11-N2, R11-N3) take the square root of a negative number, and an ordinary `min` hides it |
| 30 Dec 2026 | predictions hold, fail or stay unsettled by one rule | some compared the whole range with the line, others only the value |
| 30 Dec 2026 | each simulator keeps its own number | an average over three unrelated simulators means nothing |
| 30 Dec 2026 | places are resampled too, for racing with varied data and solar with one place | these also have few places |
| 30 Dec 2026 | the search is tested on versions with bugs in | bugs make the search harder |
| 30 Dec 2026 | a second number: the share among fixes that move the error | many bugs are invisible after tuning, 80 of 130 in solar by the review's count, so a low share could mean "cannot be seen" |
| 30 Dec 2026 | fixes that can never look worse are marked as well | the 19 marks cover only one direction |
| 30 Dec 2026 | phase 8 also leaves out one bug at a time | R02-U1 and R03-U1 are each in 44 of the first 200 racing sets |
| 30 Dec 2026 | an outside timestamp at the freeze | commit dates can be set by hand |
| 30 Dec 2026 | racing: "the cars drive where the map says" means within 15 m | the limit was set after seeing 5 circuits in the pilot and before the other 9. It drops Catalunya (38 m), Melbourne (29 m) and Shanghai (16 to 18 m), whose maps show an older or different layout |
| 30 Dec 2026 | racing: no circuit is set aside for good. Unseen circuits are 2 the bug set does not use | the draw had picked Mexico City, at 2200 m with thin air. One circuit is a poor test of harm, and this matches how rivers do it |
| 30 Dec 2026 | racing: the main runs use 2025 only, and the trial accepts rain if every car stayed on dry tyres | in 2025 all 14 sessions were dry. In 2024 too few were, and the trial's numbers are not used in the paper |
| 30 Dec 2026 | racing: the speed stream is shifted by 0.06 s, not 0.11 | the pilot's 0.11 was wrong. On made-up positions with a known lag the new measurement is right to within 0.01 s, and it gives 0.06 on the pilot's data as well ([get_data/check_data.txt](get_data/check_data.txt)) |
| 30 Dec 2026 | solar: two new year rules, on steady energy and on days above 10 hours | some systems got more panels, one year giving up to 3.3 times another. In others the energy stops at exactly 12 hours at the rated size, a cut-off by the provider. Both would spoil the scores on unseen years. Only the energy records were looked at |
| 30 Dec 2026 | solar: each system's years are drawn once | the sunlight files take 70 MB of downloads for one system and year |
| 30 Dec 2026 | trial places: 24 rivers, 6 and 18 solar systems | the design had left the number open |
| 30 Dec 2026 | racing: a car can only be drawn if it has a clean lap on 2 circuits the bug set does not use | with varied data 1.5% of the drawn cars would otherwise have fewer than two |
| 30 Dec 2026 | racing: 0.06 s stays for all cars | over all 387 cars and sessions the middle value is 0.055 s. Cars differ by a few hundredths, but two halves of one session hardly agree on it, so most of that is noise |
| 30 Dec 2026 | racing: a tie rule at the limit of a corner | without it, rounding alone moved the error of a typical lap by 3 to 4% with 8 of the bugs, more than the 1% that counts as "looks worse". The rule moves a bug-free lap by less than 0.00001 m/s RMS |
| 30 Dec 2026 | a flow below zero scores as no flow, and "near the horizon" means under 2 degrees | the design had left both open. The 2 degrees are pvlib's own limit |
| 30 Dec 2026 | the second round of tuning also starts from the same version on the other 7 units | some best settings sit at the far end of a narrow valley, and a search that finds it for one lap helps the other seven. Searching each version on its own still missed 1 to 3% of the racing cases |
| 30 Dec 2026 | the search tests run on sets as drawn, and the long one also on sets that count | the main number uses only sets that count, but the first 100 sets as drawn are reported too. In early tests nearly all misses were in sets that do not count, so testing only the others would have made it look better than it is |
| 30 Dec 2026 | rivers: groundwater exchange is searched on a scale that is fine near zero | it can be a few mm or almost nothing, and on a plain scale 3 of 300 cases missed a better fit. The final tests use new random draws |
| 30 Dec 2026 | how the match to apex-14 and pvlib is measured | the tie rule is ours, not apex-14's. In solar a half-hour near the horizon limit can fall on the other side of it because our list rounds 23.45 degrees to 0.4093, which moves one day by up to 0.2% and a year by almost nothing |
| 30 Dec 2026 | rivers as drawn fail both search tests, and the search is not made longer for them | 8 of 300 cases missed against the 3 allowed, and 197 of 200 known answers found against the 198 asked for. All 8 misses are in versions that explain less than half of the data. A search almost three times as long did no better (8 of 300 on other draws). On sets that count, which make up the main number, rivers pass with 1 of 300 and 200 of 200 |
| 30 Dec 2026 | 35 bugs count as cancelled, not 19, and 46 fixes as never worse | tested on 8 trial units each. The limits on the settings stop some bugs from being cancelled in every unit, even some of the 19, so a mark needs more than half of the units |
| 30 Dec 2026 | rivers as drawn stay as they are, with a warning in the paper | accepted by the author. They feed one side number |
| 30 Dec 2026 | five bugs are dropped, 338 are left | the two rules of section 2, on every trial unit: four racing bugs cannot run in at least 427 of 432 laps, and P04-S1 does nothing. See [bugs/drop_test.csv](bugs/drop_test.csv) |
| 30 Dec 2026 | the loop is worked out exactly, not with 200 random orders | the next fix it keeps is any of those that help, with equal chances, so the chance of every ending can be calculated. Same loop as in the pilot, without the noise |
| 30 Dec 2026 | racing uses each car's fastest lap | the design said one lap for each car, not which one. The simulator drives at the limit |
| 30 Dec 2026 | details the design had left open: P5 to P7 are about both kinds of data, how shares among some fixes are taken, what a place's weight does, the error for shared settings | written down before the trial results were looked at, except for four racing sets used to try out the scripts |
| 30 Dec 2026 | more starting points in the later rounds of tuning | versions with a wrong change start from the version without it, and the other way round. In the controls each version also starts from its settings on the real data, and shared settings from those of the 8 units |
| 30 Dec 2026 | a last look at the end of tuning: the settings of all other versions of the same unit | in the first racing trial about 1 in 6000 comparisons had a re-tuned error above the one with the old settings, by up to 5.5%, which a perfect search cannot do. The step takes 3% more calls and can only lower errors, so the search tests that were passed still hold. Rivers as drawn go from 8 misses to 6 of 300. The trial was run again from the start |
| 30 Dec 2026 | the river list holds 5000 draws, solar 1200 | in the trial 12 of 107 river sets and 12 of 26 solar sets counted. A set has to pass on both kinds of data. Longer lists do not change the rows before |
| 30 Dec 2026 | the main runs will take about 16 hours on 4 cores | measured in the trial. The 5 hours above were for the pilot's search |
| 30 Dec 2026 | **frozen**: design, code and plan of the main runs in commit `8401cea1a0b0bee3b2c78b914168e6cebf40034b` | trial run done, conditions in [06-trial.md](06-trial.md). From here on nothing that affects the main numbers changes without a line in this table |
| 30 Dec 2026 | the frozen version is replaced, before any main set was run | a review of phases 4 to 6 by an AI language model asked for the changes below. The bug list, the simulators, the search and the three plans stay as they were |
| 30 Dec 2026 | the main tables are pushed after every piece of up to two hours, and the program can be told to stop after a number of minutes | they were only written to a folder that is never committed, on a machine that can be taken back |
| 30 Dec 2026 | section 9 now says how each rerun of phase 8 is done | which sets, how many and how a version is tuned were open, and would have been chosen after seeing the main numbers. What a region is was open too |
| 30 Dec 2026 | the difference between real data and the clean control is a planned number | in the trial the clean control gives about the same share as real data as long as two or more bugs are left. That could become a main finding, so it is fixed before the main runs |
| 30 Dec 2026 | the tuned settings are stored with every digit, not six | with some bugs the error has steps, and the best settings can sit right at the edge of one. In the trial the stored settings missed the stored error by more than 0.1% in 179 of 20 992 racing versions and 187 of 24 064 river versions. The errors themselves are not affected |
| 30 Dec 2026 | a side number in which all 8 units count the same | solar systems in the main data go from a few to 64 kW, and in 3% of the varied sets one has more than half of the total size. In the trial it moves the re-tuned share by 0.5 points at most |
| 30 Dec 2026 | the guard on W02 and the meaning of "once tuned" in the rule on which sets count are written down | both were in the code but not in the text. Without the guard W02-U1 and W02-U2 could not run. The first round of the search decides which sets count. The review compared it with the full search on the trial, and no set would change sides |
| 30 Dec 2026 | **frozen**, in place of `8401cea`: design, code and plan of the main runs in commit `8bb7f85f874f0ac42ccb7895ffdb76b32fc3e44d` | the changes above are in. Timestamp by OpenTimestamps on [runs/frozen.txt](runs/frozen.txt), proof in `runs/frozen.txt.ots`. The hash of this file there is the one before this line was added |
| 30 Dec 2026 | the code for the reruns of section 9 is written while the main runs go, and tested on trial sets only | the main runs use their own copy of the frozen commit. The changed code repeats one trial set of each simulator to the last stored digit |
| 30 Dec 2026 | the search passes the ten-times test for the mean absolute error, with 1 miss in 100 cases in racing, 1 in rivers and 0 in solar. Plain flow in rivers has 2 | [sims/checks/search_reruns.txt](sims/checks/search_reruns.txt). The test for plain flow is not a condition of section 9 and will be repeated on more cases before that rerun |
| 31 Dec 2026 | the list of 17 bug fixes in ESM-Bench cannot be used (section 9) | the paper says that its task records "are retained by the authors and are not distributed", and the older version on Zenodo has only counts. pvlib and airGR stay, their 284 entries are in [real_bugs/entries.csv](real_bugs/entries.csv). What takes the place of ESM-Bench is settled before the main results are opened |
| 31 Dec 2026 | the timestamp of the freeze is complete | `runs/frozen.txt.ots` now leads to Bitcoin block 982365, mined on 30 Dec 2026 at 22:19 UTC (merkle root checked on a public block explorer). So the design existed by then. The main runs had started at 21:56, right after the freeze was pushed, so the first few racing sets are older than the block. The results are opened only at the end |
| 31 Dec 2026 | VIC's release notes take the place of the ESM-Bench list (section 9) | our own choice, made after we found that the ESM-Bench records are not public, and before any entry was sorted or any main result opened. The notes on the web start with version 4.2. Older changes are in a long archived file without a list of bug fixes and are left out |
| 31 Dec 2026 | an entry of a change log counts once | VIC 4.2 lists two of its 26 entries twice, and pvlib one, in v0.6.3 and v0.7.0. That leaves 223 in pvlib, 60 in airGR and 61 in VIC. "Twice" means the same first sentence. One more VIC 4.2 entry (number 10) may be about the same fix as number 4, in other words, and stays |
| 31 Dec 2026 | pvlib, airGR and VIC are reported separately, without a joint share | pvlib has two thirds of the entries and would decide it |
| 31 Dec 2026 | the author sorts 50 random entries, without seeing the other answers | a check from outside. They are drawn from all 344 with a fixed seed. Both rounds of the main sorting are finished first, and the fingerprint (sha256) of their answers is pushed before the author's sheet is opened. The answers themselves are pushed after that. We report how often both give the same answer out of six (does not count, or one of the five kinds), and Cohen's kappa |
| 31 Dec 2026 | how an entry is sorted | from its text alone, so that everyone sees the same. It counts only if the text says or clearly implies that a calculated number was wrong. Crashes, error messages, plots, documentation and wrong labels do not count. If it counts and the text does not say what the mistake was, it is "something else". If it lists several mistakes, the first one that counts decides |
| 31 Dec 2026 | a share of 0% gets an upper limit | drawing the bug sets again gives a range of 0 to 0 when no set shows the effect, which looks too certain. The upper limit is then the exact 95% limit for the number of sets, 1.8% for 200. A share of 100% gets the lower limit the same way, 98.2%. The predictions are judged by the same limits. In the clean control with no other bug left, 0 is certain by construction and has no range |
| 31 Dec 2026 | which pairs of places the paper names | the pairs with the highest share of fixes that look worse once tuned again, among pairs that were drawn in at least 5 of the 200 sets, one place and varied data together |
| 31 Dec 2026 | one name for each thing in the paper | "same settings" for what the design calls straight away, "tuned again" for re-tuned, "synthetic data" for the simulated data of the controls. The numbers in the result tables keep their names |
| 31 Dec 2026 | "twice" means the same words, or one entry being only the start of the other | the same first sentence, as written above, was the wrong test: it took four airGR entries for repeats that start alike and are about different bugs. The counts above are the right ones |
| 31 Dec 2026 | why a fix looks worse becomes four planned numbers (section 6): the other bugs alone are enough, the simulator's own flaws alone are enough, both, neither | the same share on real data and in the clean control does not show that the other bugs are the cause, because only some of the fixes are the same ones. The second is looked up at the version with just that one bug in, so a fix of the last bug that looks worse always has it. All fixes that look worse are taken together, and the ranges are made like all others. Tried on the trial, before the main results are opened |
| 31 Dec 2026 | which pairs of places hide each other is counted on the clean control, not on real data | on real data the simulator's own flaws can be the reason as well. The rule for the pairs the paper names stays, with the share on the clean control: the highest among pairs drawn in at least 5 of the 200 sets, one place and varied data together. The share on real data is given next to it |
| 31 Dec 2026 | the agreement on the 50 entries is reported in two parts, in place of one number over six answers: counts or not, over all 50, and the kind of mistake, over the entries both sides count | if most entries do not count, one number would mostly show that. Both parts come with Cohen's kappa and the number of entries. The two rounds of the main sorting are compared the same way. Logged before the author's sheet is opened and before any entry is sorted |
| 31 Dec 2026 | 8 main sets came out the same from fresh downloads: racing 3, 4 and 397, solar 0, 150 and 468, rivers 10 and 12 | re-run by an AI language model, which compared only "same or not", so the results stay closed. All errors and settings are identical |
| 31 Dec 2026 | the author's 50 answers are fixed by their fingerprint `0d726a192c087a24efb7957c2a3d82e533a6da13bd189eb0cc66858cb93fab13` | sha256 of 50 lines "row,answer", rows 1 to 50 of [real_bugs/author_50.csv](real_bugs/author_50.csv), each ending with a newline. The sheet stays closed until both rounds of the main sorting are finished and their fingerprint is pushed |
| 31 Dec 2026 | each round of the main sorting is done from scratch by an AI language model in a chat of its own, with only the rules and the texts, in its own random order | whoever has seen the first answers cannot do a blind second round. A first round had been finished before this line was written. It is thrown away: its answers are used nowhere and the two chats do not know of it. Where the rounds differ nobody decides, every share is given for both |
| 31 Dec 2026 | "something else" is split into "another kind of mistake" and "the text does not say" | entries that nobody can judge would make the four types look rarer than they are. The share of the four types is given among the entries that name the mistake, next to the share among all that count. In the comparison with the author's sheet, which has six answers, the two parts are one |
| 31 Dec 2026 | one more main set came out the same, river set 358, so 9 in all, and on which machine is written down | a separate cloud machine with 4 cores, Intel Xeon 2.10 GHz, Ubuntu 24.04, the program built there from the frozen commit with rustc 1.94.1. The main runs use the same kind of processor and the same versions, so this shows that another machine and new downloads change nothing. It is no test of another kind of processor |
| 31 Dec 2026 | the tables of the paper show P7 as fixes minus wrong changes, the other way round than section 7 | the prediction says "more fixes than wrong changes", so a positive number should speak for it. Only the sign changes, the test and `runs/*_numbers.csv` stay as they are |
| 31 Dec 2026 | both rounds of the main sorting are finished, their answers have the fingerprint `226c2dece20a72ae5ba76b37682f0ddbc6ef4ac714c91d2d1b841cbe75f05a9d` | sha256 of `real_bugs/answers.csv`, pushed before the author's sheet is opened. The file itself follows with the comparison |
| 31 Dec 2026 | the author's sheet was opened after that push, and its fingerprint is the one given before | the comparison is in [real_bugs/](real_bugs/). The four planted types are 18 to 37% of the real bugs that made a number wrong, which the paper has to say as a limit |
| 31 Dec 2026 | the author knew part of an AI language model's answers before sorting the 50 entries. All 50 rows stay the main number, and the agreement without the known rows is given next to it | the author's AI review chat had filled in its own copy of the sheet. The author knew its totals and its answers to rows 2, 19, 32 and 45, all "does not count", and did not open its file. That copy is used nowhere. Without the four rows the author and each round agree on 41 of 46 whether an entry counts (89%, kappa 0.71) |
| 31 Dec 2026 | this log, the README and the paper say plainly where AI was used | "a reviewer", "the review" and "automated reader" stood for AI language models. The words are changed in the lines above, nothing else in them is |
| 31 Dec 2026 | the paper is started before the results are opened: introduction, related work, methods, limitations and the checklist are in [paper/](paper/) | text written now cannot be shaped by the results. Abstract, results, conclusions and the title come after the opening |
| 31 Dec 2026 | each prediction has three sentences ready, for holds, does not hold and unsettled, and the outcome picks one ([paper/write_numbers.py](paper/write_numbers.py)) | the wording is then the same whichever way it goes. The same script writes every number of the results into the paper, none is typed by hand |
| 31 Dec 2026 | the main results were opened once, at 11:04 UTC, after the 200th river set, from commit 2258605 | all three simulators had their 200 sets, drawn from 398 (racing), 985 (rivers) and 469 (solar). `results.py` and `check_results.py` ran once each and agree on every main number. All seven predictions hold in every setting they are about. No set is added or taken out from here on |
| 31 Dec 2026 | after the opening: how often a wrong change looks worse is added to `results.py` and `check_results.py`, with the same settings and tuned again | without it the paper cannot say what it means when a change makes the match worse. The tables held it already, no other number changes, and the paper says that it was added after seeing the results |
| 31 Dec 2026 | after the opening: the picture of one bug set shows the set whose share is closest to the average, in place of the first one that counts, and moves to the appendix | in the first set no fix looks worse, so the picture showed nothing of what it is about |
| 31 Dec 2026 | after the opening: a few plain counts for the text (sets without any fix that looks worse, loops that fix all five bugs, the strongest pair of places) are taken from the raw tables by [paper/write_numbers.py](paper/write_numbers.py) | they describe the results and decide no prediction |
| 31 Dec 2026 | the paper was reviewed by an AI language model in a separate chat, in 95 points. It worked out all numbers of the result tables again with its own code and compared the references with their entries. No number was wrong | the points below that change what the study says or how it says it are logged here, the rest is wording and layout |
| 31 Dec 2026 | the attempts to break the result that need no rerun are worked out and in the paper: cutoffs of 0.1, 0.5, 2 and 5%, and leaving out each type of mistake, bug, circuit and region ([runs/main_robust.csv](runs/main_robust.csv)). `rebuild.sh` always runs `robust.py` now | the script looked for the reruns under a wrong file name and skipped the whole step without a word |
| 31 Dec 2026 | the reruns use the programs built from scratch in an empty folder | a build on top of older parts ran 4 to 8 times slower. The first six data sets of the slow and the fast build are the same in every number but the time |
| 31 Dec 2026 | after the opening: one more number, the share for which the other bugs are enough minus the share for which the simulator's own flaws are enough, with its range, in `results.py` and `check_results.py` | "the main reason" needs its uncertainty. The difference is 23 to 52 points, and for racing with one place its range reaches just below zero (-0.5). No other number changes |
| 31 Dec 2026 | after the opening: the share when the four types of mistake are weighted as often as they occur among the real bugs (`write_numbers.py`, Appendix C) | the four types are not equally common in real change logs. No share moves by more than 0.9 points. Marked as added later |
| 31 Dec 2026 | the paper lists all numbers that were added after the opening, and marks them in the tables with a dagger | it marked only one of them. The table of the strongest pairs is not one: its rule is in this log since before the opening. Only the strongest pair as a number in the text came later |
| 31 Dec 2026 | the paper says that the timestamp came 23 minutes after the runs began, not before them | freeze pushed 21:52 UTC, runs from 21:56, timestamp 22:19 |
| 31 Dec 2026 | Appendix A says that river sets as drawn fail both tests of the search, not only the second | 197 of 200 known answers were found, 198 were asked for. For racing and solar the first test ran on sets as drawn only, the paper says that too |
| 31 Dec 2026 | the paper says that the reasons test and VIC came between the freeze and the opening, that the trial run was used for testing only, and that the river of Figure 1 comes from the trial | none of this was in the text |
| 31 Dec 2026 | the text gives whole percents, the tables one decimal | the number of decimals jumped inside single sentences. Differences between one place and varied data keep one decimal |
| 31 Dec 2026 | comparison on noisy synthetic data in the text: the share there is 65 to 80% of the share on measured data | the text compared synthetic data without noise to measured data, which carry noise |
| 31 Dec 2026 | Figure 5 has colours of its own (purple for the simulator's own flaws), Figure 3 shows its ranges on top of smaller dots, figures are cropped | orange means "tuned again" in all other figures. The ranges were hidden behind the dots |
| 31 Dec 2026 | "equation" in place of "place" for a spot in the code, in the paper, its tables and figures | "place" is where the data come from. The tables in this repo keep their old names |
| 31 Dec 2026 | the four rows on wrong changes with varied data moved from Table 2 to the appendix | space. They were in the appendix already and say the same as the rows for one place |
| 31 Dec 2026 | the wording about the author's part follows the review: the question came out of discussions with AI language models | "set the question" said too much. The author still has to confirm it before the paper is handed in |
| 31 Dec 2026 | the attempts have a second program too, [runs/check_robust.py](runs/check_robust.py) | only one program had worked them out. All 761 shares of the main tables come out the same. The ranges are not part of it |
| 31 Dec 2026 | the racing reruns run on a second machine, solar and rivers stay on the first. The second one downloads the laps again, and the mean speed of every lap has to be the same as in the main tables before its results count | one machine alone would need about 8 more hours. Three main sets of racing had come out the same on another machine before |
| 31 Dec 2026 | the racing reruns come from the reviewer's computer after all. The second machine is stopped, its 76 of 400 data sets are not used | they were finished there first, with the frozen program. All sets, bugs and laps and the mean speed of every lap are the same as in the main tables. Table 7 gives the same numbers with this repo's script and with the second program |
| 31 Dec 2026 | rivers are run on both computers in opposite order: here the mean absolute error first, there the long search first. Each table is taken whole from one computer | saves time. The two are never mixed within a table |
| 31 Dec 2026 | the search test for plain flow, repeated on 300 other cases before the rerun: a search ten times as long lowers the error by more than 0.5% in 3 | promised above. That is just the 1% the design allows for the mean absolute error, so the rerun goes ahead with the same search |
| 31 Dec 2026 | wording and layout after the review of the second draft: Figure 6 says "ends with a blocked fix" and no longer "looks worse", because the loop uses 0.1% and not 1%. "Looks better" is defined. The example of Figure 1 is named as the one number taken from the trial run. Appendix E says what each rerun does | no number changes |
| 31 Dec 2026 | the 76 racing data sets the second machine had finished before it was stopped are compared with the reviewer's table, mean absolute error | not one of the 6080 judgements after tuning again differs, and 2 of 6080 with the same settings do. The errors themselves are not the same to the last digit: 5.5% of those after tuning differ at all, 16 of 19456 by more than 1%. The processor is not the cause: with the original laps, the first machine (2.80 GHz) gives exactly the reviewer's numbers (2.10 GHz) in the first 4 data sets, all 3584 of them. One lap has another mean speed in the last digit after the new download, but 74 of the 76 data sets differ somewhere and only 8 have that lap. So the newly made laps, or the program as it was built there, must differ a little. That machine is gone, so this stays open |
| 31 Dec 2026 | one more number: loops that end with a fix that raises the error by more than 1%, as everywhere else. 41 to 47% for one place, every range above 25% | the review asked whether P4 hangs on the 0.1% of the loop. Counted after the opening, so it has a dagger. P4 is still judged as planned. Both programs agree, no other number changes |
| 31 Dec 2026 | Limitations: the share with nothing, three and all five settings tuned in racing, side by side | the rerun with three settings answers a part of the question about simulators with more settings. All three numbers were planned, the comparison was made afterwards |
| 31 Dec 2026 | the trial run took about 1 hour, not 2 | both lines of a set hold the time of the whole set, and the script added up both. Found by the third review. The hours of the main runs and the reruns were counted right |
| 31 Dec 2026 | the section on the use of AI is shorter and in the author's words, and "LLM" is the one term for it in the paper. What it said about recomputed tables, repeated sets and reruns on another machine is now under "Verification" in Appendix D. The sorting of real bugs is now called classification, its rounds are runs | the author asked for the usual form of such a statement. What each side did has not changed. The short version no longer says that the question came out of discussions with AI language models. [README.md](README.md) still does, and this log keeps the details |
| 31 Dec 2026 | wording after the third review: "was" and not "fell" for the shares with fewer tuned settings, Appendix E says that plain flow missed the limit of 1% in the first test, slides 9, 12 and 16 | the old sentences could be misread. No result changes |
| 31 Dec 2026 | the river reruns with plain flow and the long search come from the reviewer's computer, the one with the mean absolute error from here. All 16 reruns are in | same sets, bugs, river years and order as in the main tables. The mean of every river year is right too, checked here against the raw flow for all 3200 values |
| 31 Dec 2026 | the search test for plain flow was finished at 19:23 UTC and that rerun began at 19:44 | the test had been promised for before the rerun |
| 31 Dec 2026 | the statement on the use of large language models is now the author's own text, the same in the paper and in the README. It replaces both earlier versions | the author describes their own part. The lines above stay as they were written |
| 31 Dec 2026 | in Appendix D the river reruns are named as the one part of Table 7 that the review has not worked out again | the review saw the table before they were in. The second program here agrees on all 793 shares |
| 31 Dec 2026 | the slides are rebuilt after the author's comments: why the two bugs of the opening example hide each other, the main result on slides 1 and 5, larger labels, how the real bug fixes were classified and what 18 and 37% are shares of, one sentence at the end | the evaporation on slide 3 follows from the equations in the bug list, for the same river and the same eight years. It explains one example and is not a result |
