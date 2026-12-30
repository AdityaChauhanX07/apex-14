# Phase 1: the question, the terms and the predictions

Written on 27 December 2026, before the study design and before any main run. Later changes go in the log at the
bottom, with the reason. Nothing above the log is edited after phase 3.

## The question

> **How often does a correct bug fix make a tuned simulator match real data worse, and how much rarer do re-tuning
> and varied data make it?**

This matters because the match to real data is the usual test of a change to a simulator. A person or an automated
coding loop that keeps a change only when the match improves will throw away every correct fix that fails that test.

The answer is a count. It says how often the test misleads for a list of bugs made by a fixed rule, in three
simulators. It does not say how often real projects contain such bugs, and the paper must not suggest it does.

## Terms

| Term | Meaning in this study |
|---|---|
| Simulator | A program that turns inputs (track shape, rain, sunlight) into a predicted series (speed, river flow, power) |
| Reference | The simulator with no planted bugs. It is not the truth: it leaves out real physics, like every simulator |
| Planted bug | One deliberate mistake in one equation or one step of the reference |
| Bug set | 5 planted bugs, each in a different place in the code |
| Correct fix | Putting the reference equation back for one bug, with the other bugs left in |
| Settings | The numbers that are tuned, such as drag or soil storage. Which ones, and their limits, are fixed in phase 3 |
| Tuning | Finding the settings with the lowest error, using the same search for every version of a simulator |
| Unit | The smallest piece of data that is scored: one lap, one river-year, one fixed period of one solar system |
| Data set | 8 units. Every comparison uses the same number |
| One place | All 8 units come from one circuit, one river or one solar site |
| Varied data | The 8 units come from 8 different places (the racing pilot only had 4 circuits, so 2 laps from each) |
| Error | Root mean square difference between the simulated and measured series, averaged over the 8 units |
| Looks worse | The error rises by more than 1% |
| Looks better | The error falls by more than 1% |
| No clear change | Anything in between |
| Keep-if-better loop | Starts with all 5 bugs, is offered fixes in random order, keeps a fix only if the error falls by more than 0.1%, and stops when no fix on offer is kept |
| Blocked fix | A correct fix still on offer when the loop stops, which raises the error by more than 0.1% |

## What is counted

Take a bug set, and let S be the bugs still in the code. Let T(S) be the settings tuned with those bugs in place, and
E(S, T) the error with bugs S and settings T. Fixing bug b is judged in two ways:

- **straight away:** E(S without b, T(S)) against E(S, T(S)). The old settings stay.
- **after re-tuning:** E(S without b, T(S without b)) against E(S, T(S)). Both versions get their own best settings.

A set of 5 bugs has 31 states with at least one bug left, and 80 pairs of a state and a fix. Each bug set gives one
number: the share of its 80 fixes that look worse. The result for a simulator is the mean over bug sets, with a 95%
range from resampling the bug sets.

Three things follow from these definitions alone, so none of them can be reported as a finding:

1. **Re-tuning can only lower the share.** The best settings are never worse than the old ones on the data they were
   tuned to. Only the size of the drop is a result. That is why the question asks "how much rarer". For the same
   reason re-tuning lets more wrong changes through, which P7 checks.
2. **After re-tuning, "adding a bug looks better" is the same comparison read backwards.** In the pilot both came out
   at 12.0% and 10.2%, to the digit. A test of wrong changes has to use bugs from outside the set.
3. **The share belongs to a bug list.** Another list gives another number, which is why the list comes from a rule.

## How varied data are tuned

Each unit gets its own settings, and the errors are averaged afterwards. That keeps the comparison fair: one place and
varied data then have the same amount of data and the same number of tuned settings.

It could also hide a benefit, because varied data can only pin settings down if places share them. So the pilot was
repeated with one group of settings for the whole data set. It made no difference: in racing, one circuit against four
moved the share by 0.1 points [-0.7, 0.9], and for one river the share was 13% instead of 14%. The main study keeps
separate settings as the main version and runs shared settings as a planned second version wherever sharing makes
physical sense (racing, solar, years of the same river, but not different rivers).

## Predictions

Each one says in advance what would count against it. "Range" is the 95% range.

P1 to P3 answer the question. P4 to P7 explain it and show what it leads to.

| | Prediction | Pilot | What counts against it |
|---|---|---|---|
| P1 | After re-tuning, more than 5% of correct fixes still look worse, in all three simulators | racing 16%, one river 14%, eight rivers 12% | the whole range is under 5% in any simulator |
| P2 | Re-tuning cuts the share by at least half, in all three | 55 to 16%, 69 to 14%, 73 to 12% | a cut of less than half in any simulator |
| P3 | Varied data matter little: they move the re-tuned share by less than 5 points, in all three | rivers 3.8 points [1.8, 5.9], racing -0.4 [-1.4, 0.6] | the whole range is above 5 points in any simulator |
| P4 | On data from one place, the keep-if-better loop ends with a blocked fix in more than a quarter of runs | racing 56%, one river 56% | the whole range is under 25% in any simulator |
| P5 | With one bug left, its fix looks worse more often on real data than on simulated data, where the bug is the only flaw | real 9%, 8% and 2%, simulated 0 of 256 | real data no higher than simulated |
| P6 | Most leftover bugs do little harm: the loop ends more than 5% worse than the bug-free version on unseen data in under a third of runs | one river 13%, eight rivers 3%, racing not tested | more than a third in any simulator |
| P7 | Re-tuning lets more changes of every kind through. The extra wrong ones are fewer, in points, than the extra correct ones | not tested | as many extra wrong changes as correct ones, or more, in any simulator |

P1 and P2 are expected rather than bold: the 2018 climate study points the same way. P3 to P7 are where the new
information is.

P3 is a prediction that a remedy does not work well. The rivers might prove it wrong: their range reaches past 5
points, and solar has not been tried.

If P6 holds, the paper has to say so plainly. The cost of the problem is then wrong equations staying in the code, more
than wrong predictions.

## The contribution, with blanks

> Putting true values back into a tuned climate model is known to make it fit worse, and tuning it again repairs most of
> the damage (Dommenget and Rezny 2018). We count how often this happens to single, correct fixes of wrong code, judged
> against real measurements. Across three simulators, **X%** look worse straight away and **Y%** still do after
> re-tuning. Spreading the same amount of data over different places changes that by **Z** points.

The first sentence stays in every version, short or long. [02-literature.md](02-literature.md) says what that study did
and what is left for this one.

If P1 fails, the rest becomes: "Across three simulators, correct bug fixes rarely look worse once the simulator is
re-tuned, so a keep-if-better rule is mostly safe as long as it re-tunes." That is worth publishing too, because it
tells people what to do.

## Passed on to later phases

- **Phase 3, wrong changes:** use bugs from outside the set. The plan's version ("how often does adding a bug improve
  the match") is the main number read backwards.
- **Phase 3, ranges:** draw different places for each bug set in every simulator. The racing pilot scored every bug set
  on the same 8 laps, so its ranges leave out the choice of circuits.
- **Phase 3, a third way of judging:** score a re-tuned fix on data that was not used for tuning. A first look in rivers
  says this does not solve it either: 14% [11, 17] of correct fixes look worse for one river, 10% [7, 13] for eight.
- **Phase 3, tuning quality:** a missed best fit can pass for a real change at a 1% cutoff. A quick search missed by
  more than 0.5% in 6 of 240 racing cases with 3 settings, and in 10 of 240 with 5.
- **Phase 4, racing:** use laps from several cars. The pilot's laps came mostly from one.
- **Phase 5, rivers:** the `QrLinear` bug makes the flow blow up for some settings. Fix or drop it.

## Log of changes

| Date | Change | Reason |
|---|---|---|
| 27 Dec 2026 | "a simulator" became "a tuned simulator" | the effect comes from settings that were tuned around the bug |
| 27 Dec 2026 | "do re-tuning and varied data make that rarer?" became "how much rarer do re-tuning and varied data make it?" | re-tuning can only lower the share, so a yes/no question had its answer built in |
| 27 Dec 2026 | the contribution now opens with Dommenget and Rezny (2018) and claims only single fixes to code, judged on real measurements | phase 2 found that their Figure 12b already shows a version of the effect |
| 27 Dec 2026 | a note that P1 and P2 are expected | same reason |
| 30 Dec 2026 | a fourth thing follows from the definitions alone: on clean simulated data with one bug left, its fix can never look worse, because it brings the error to zero | P5's simulated half was built in. P5 is now judged on a second control with realistic errors, see [03-design.md](03-design.md) |
| 30 Dec 2026 | each prediction holds, fails or stays unsettled by the rule in section 7 of the design. This replaces the last column of the table above | the column mixed whole ranges and single values |
| 30 Dec 2026 | X% and Y% in the contribution become one number for each simulator, and the lowest and highest in the abstract | an average over unrelated simulators means nothing |
| 30 Dec 2026 | the question covers bug sets whose tuned simulator still explains half of the variance | nobody would trust the others |
| 30 Dec 2026 | P6 in racing is judged on another circuit | laps of the same car in the same session are nearly copies |
