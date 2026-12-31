# Trial run and freeze

12 bug sets for each simulator, on other places and with other random draws than the main runs. The point was to find
out if everything works, not to get results. None of these numbers go into the main ones.

## Ready to start?

The main runs may start when all six conditions of [section 8 of the design](03-design.md#8-trial-run-and-freeze) hold.

| | Condition | |
|---|---|---|
| 1 | bug-free simulators match their references | met, see [05-simulators.md](05-simulators.md) |
| 2 | every switch equals the second program | met, same page |
| 3 | the search passes both tests | met on bug sets that count. Rivers as drawn fail, accepted by the author with a warning in the paper |
| 4 | enough places | met: 11 circuits, 211 rivers, 145 varied and 38 ten-year solar systems |
| 5 | typical solar fit of 80% | met: 91% |
| 6 | the script that makes the paper's numbers runs on the trial output | met, and a second script gets the same numbers |

## What the trial changed

- **Five bugs are dropped**, by the two rules of the design and on every trial unit. R07-N2, R07-N3, R11-N2 and R11-N3
  cannot run in at least 427 of 432 laps. P04-S1 does nothing. 338 bugs are left: 74 in racing, 135 in rivers, 129 in
  solar. W18-S2 cannot run in 1 of 598 river years and stays.
- **The tuning got a last step.** In a first trial about 1 in 6000 racing comparisons had a higher error after re-tuning
  than with the old settings, once by 5.5%. A perfect search cannot do that, so those were missed fits. Every version now
  also tries the settings of all other versions of its unit at the end. In the second trial, which replaced the first,
  the largest such gap is 0.04% in 195 808 comparisons.
- **The lists of bug sets got longer**, because more of them are thrown out than expected (next section).

## How many bug sets count

A set counts only if the simulator with all five bugs in can still explain half of the data, for one place and for varied
data.

| | Drawn | Count | Draws needed for 200, roughly | Expected in the design |
|---|---:|---:|---:|---:|
| Racing | 21 | 12 | 350 | 560 |
| Rivers | 107 | 12 | 1800 | 1200 |
| Solar | 26 | 12 | 430 | 300 |

In rivers only about one set in nine counts. So the river result will describe a small part of all possible bug sets: the
ones that leave a usable model. The paper has to say this next to the river numbers, not in a footnote.

## The plan is fixed

Every bug set, every unit of data and every unit set aside is written down in advance:
[plan_main_racing.csv](runs/plan_main_racing.csv), [plan_main_rivers.csv](runs/plan_main_rivers.csv) and
[plan_main_solar.csv](runs/plan_main_solar.csv). [check_plan.py](runs/check_plan.py) goes through every row and checks it
against the rules of the design: seven bugs from seven places, none of them dropped, no unit used and set aside at once,
no unit that failed a data rule, and in racing no test circuit that the bug set was tuned on.

## Are the numbers right?

[results.py](runs/results.py) turns the raw tables into every number with its range.
[check_results.py](runs/check_results.py) works out 17 main numbers for each simulator and kind of data again, with
plain loops and no shared code. It plays the keep-if-better loop in random orders, where the first script calculates it.
All 102 agree ([trial_check.txt](runs/trial_check.txt)).

The stored settings of the trial have six digits. That was not enough to get the stored error back in 179 racing and 187
river versions, out of 20 992 and 24 064. The main runs store every digit, and then all of them come back
([settings.txt](sims/checks/settings.txt)). The errors, and so the results, were right all along.

## What the trial shows, for what it is worth

Shares in percent, for one place and for varied data. With 12 sets the ranges are wide, often 20 points or more.

| | Racing | Rivers | Solar |
|---|---|---|---|
| Fix looks worse straight away | 52 and 56 | 64 and 70 | 63 and 67 |
| Fix looks worse after re-tuning | 14 and 17 | 16 and 11 | 17 and 14 |
| Loop ends with a blocked fix | 56 and 64 | 54 and 78 | 58 and 71 |
| Loop ends over 5% worse on unseen data | 0 and 0 | 25 and 17 | 0 and 0 |

This looks like the pilot, which had 55 to 16% in racing, 69 to 14% for one river and 73 to 12% for eight. No prediction
fails. Most are still unsettled, as they should be with 12 sets. All of it is in
[trial_results.txt](runs/trial_results.txt), the raw tables are in [runs/raw/](runs/raw/).

One thing to watch: as long as two or more bugs are left, the clean control gives about the same share as real data (racing
16 and 16% against 14 and 17%, rivers 19 and 17% against 17 and 12%, solar 15 and 13% against 17 and 14%). There the other
bugs are the only thing wrong. So the difference between the two is now a planned number.

Equal shares do not show that the other bugs are the cause, though, because only some of the fixes are the same ones. So
each fix that looks worse on real data after re-tuning is looked up twice more. Does it also look worse in the clean
control? Then the other bugs alone are enough. Does fixing the same bug also look worse on real data when it is the only one
in? Then the simulator's own flaws alone are enough. In percent of the fixes that look worse, for one place and for varied
data, with fixes that have both reasons counted in the first two rows as well:

| | Racing | Rivers | Solar |
|---|---|---|---|
| The other bugs alone are enough | 57.1 and 42.2 | 70.3 and 92.7 | 47.6 and 66.7 |
| The simulator's own flaws alone are enough | 45.1 and 59.6 | 25.2 and 6.4 | 64.5 and 43.2 |
| Both reasons | 13.5 and 9.9 | 2.6 and 0.9 | 17.5 and 20.5 |
| Neither | 11.3 and 8.1 | 7.1 and 1.8 | 5.4 and 10.6 |

In the trial the other bugs are the more common reason in rivers. In racing and solar the two are about equally common, and
which one leads depends on the data. With 12 sets the ranges are wide. All four shares are planned numbers for the main runs.

## Cost of the main runs

A set that counts takes about 75 s in racing and solar and 126 s in rivers on 4 cores. For 200 sets each, plus the first
100 as drawn, that is about 16 hours. The program saves after every set and goes on where it stopped, which was tried out
on the last river set. [save.py](runs/save.py) packs the finished sets after each piece of the runs, and puts the tables
together again on a new machine.
