# Phase 2: what is already known

Written on 27 December 2026. Sources are in [literature/references.bib](literature/references.bib), every search is in
[literature/searches.csv](literature/searches.csv).

## Verdict

**The claim "nobody has counted this" does not hold as it stood. A narrower one does.**

Dommenget and Rezny (2018) already ran a close relative of our experiment in a simplified climate model. They tuned 50
versions with wrong parameter values, put five true values back in each, and the fit got worse. Tuning again repaired
most of it. They never state how often, but their Figure 12b shows it: more than three quarters of the versions fit
worse straight away, and about a quarter are still no better than before after re-tuning.

What we did not find anywhere is the same count for **single fixes to wrong code, judged against real measurements**.
We also found no test of whether more varied data helps, or of what the effect does to a keep-if-better loop.

The contribution sentence in [01-question.md](01-question.md) was changed to match.

## The closest study

Dommenget and Rezny, section 4.5, against this study:

| | Dommenget and Rezny 2018 | This study |
|---|---|---|
| What is wrong | the values of all 21 uncertain parameters | equations and steps in the code |
| One fix | five true values restored together | one bug, with the others left in |
| What is tuned | 5 of the 21 (their Table 3) | 4 or 5 settings that are never planted bugs themselves |
| Can re-tuning undo the fix? | partly. The five restored values are picked at random, so some are among the tuned ones and get moved again (their Figure 11). Most stay fixed | no, the fix is in the code, out of reach of the tuning |
| Judged against | output of the same model with the true values | real measurements, plus a simulated control |
| Search | stopped after 300 steps on purpose, to copy real practice | run until it stops improving, checked against a heavier search |
| Reported | box plots, "a much larger spread" | a share with a 95% range, over random bug sets |
| Simulators | one | three, unrelated |
| Varied data | one region against the whole globe, without fixes | same amount of data from one place or several |
| Development loop | no | yes |

The two studies are closer than the first row suggests. The 16 wrong values that are not tuned act like our "wrong number"
bugs. What sets this study apart is the rest of the table.

Their numbers, read off Figure 12b (error as a share of the error before the fix; the box runs from the 25% to the 75%
mark of 50 versions):

| | 25% mark | Middle | 75% mark |
|---|---|---|---|
| Never tuned, values restored | 52% | 84% | 112% |
| Tuned, values restored | 134% | 226% | off the chart, above 500% |
| Tuned, values restored, tuned again | 56% | 86% | 100% |

These are our readings of a figure, not numbers the authors give. The caption can also be read as a share of the group's
error and not of each version's own, so the paper should say "about" and name the figure.

Three things follow:

1. The leftover quarter could come from the stopped search, or from the few restored values that are moved again. Our
   design checks the first and removes the second, so it can say whether anything is left when re-tuning is done properly.
2. More than a quarter of the versions that were never tuned also fit worse after the repair. Some cancelling is plain
   chance, and a fair design should show how much.
3. Fixing five things at once is the easier case. The pilot tables hold every combination, so this could be checked
   right away:

| Bugs fixed together, then re-tuned | 1 | 2 | 3 | 4 | all 5 |
|---|---|---|---|---|---|
| Racing, looks worse | 16% [13, 20] | 16% [13, 20] | 12% [9, 15] | 6% [4, 9] | 0% |
| One river | 14% [10, 18] | 12% [8, 16] | 7% [4, 11] | 2.5% [1, 5] | 0% |
| Eight rivers | 12% [8, 16] | 10% [6, 13] | 6% [3, 10] | 2.5% [1, 5] | 0% |

## What the paper may and may not claim

| Known already, cite it | Not found in the search |
|---|---|
| Tuning makes errors cancel each other | How often one correct code fix looks worse on real data |
| A better part can make a tuned model fit worse | How much of that is left after a finished re-tuning |
| Re-tuning repairs most of it | Whether varied data helps, at equal amounts of data |
| Real models contain coding errors that partly cancel | How often a keep-if-better loop ends up refusing a correct fix |
| Keep-if-better loops learn the score, not the goal | How much harm the leftover bugs do on unseen data |

Words to avoid: "first to show", "unknown", "surprising". Safe wording: "we did not find a study that counts".

## The papers

Read: **T** = the relevant parts of the full text, **A** = abstract only.

### 1. Errors that cancel out

| Paper | Read | Method | Result | Limitation | How this study differs |
|---|---|---|---|---|---|
| Dommenget and Rezny 2018 | T | 50 tuned versions of a simple climate model, five true values restored | fit gets worse, tuning again repairs most of it | parameter values only, simulated truth, no share stated | see above |
| Ren 2026 (preprint) | T | repairs bugs one after another in an economic simulator | one correct fix takes the model from about 147 firms to 2 | one model, a handful of bugs, no real data, nothing tuned | many random bug sets, real data, tuning |
| Coulon-Decorzens et al. 2026 | T | tunes a cloud model with and without one missing process | without it, tuning makes too many clouds to compensate | one missing process, does not test fixing it afterwards | many bugs, each one fixed and judged |
| Palmer and Weisheimer 2011 | A | theory and examples from climate models | different errors lead to similar responses, so they can cancel | no count | a count |
| Sandu et al. 2013 | A | reduces extra mixing known to be unrealistic in a weather model | winds near the ground improve, large-scale flow and temperatures get worse | one change, no re-tuning in the abstract | many fixes, with and without re-tuning |
| Goswami and O'Connor 2010 | A | takes apart a river model that fits a leaking catchment too well | tuning had cut a memory setting short to hide the missing loss | one model, one river | many bugs, many rivers |
| Kavetski and Clark 2010 | A | 8 time-stepping schemes, 6 river models, 13 basins | poor numerics distort the error surface that tuning works on | numerics only, not fixes | wrong equations, fixes judged one at a time |

### 2. Testing scientific software

| Paper | Read | Method | Result | Limitation | How this study differs |
|---|---|---|---|---|---|
| Kanewala and Bieman 2014 | A | review of testing in science | hard because the right answer is rarely known | does not deal with tuning | shows what happens when real data stand in for the right answer |
| Hook and Kelly 2009 | A | discusses why scientific software is hard to test | a few well-chosen tests may reveal a high share of code faults | tests, not measurements, and nothing said about tuning | judged on real data after tuning |
| Proske and Melsen 2025 | T | 11 interviews with climate model developers | when a fix is right but results get worse, there "may be a debate" about switching it on | tells, does not count | counts it |
| Galán et al. 2009 | A | sorts the kinds of error in agent models | a list of where errors enter and how to look for them | no experiment | an experiment |

### 3. Planted bugs and how they interact

| Paper | Read | Method | Result | Limitation | How this study differs |
|---|---|---|---|---|---|
| Jia and Harman 2011 | A | review of testing with planted bugs | the method is mature | programs with pass or fail tests | an error measured on real data |
| Debroy and Wong 2009 | A | several bugs in small test programs | hiding each other is more common than creating new failures | pass or fail, nothing tuned | graded error, tuned settings |
| Li et al. 2017 | A | pairs of bugs in the same programs | fewer than 1% of pairs interfere | same | the pilot finds 12 to 16% after re-tuning |
| Renzullo et al. 2018 | A | random changes to programs | 9% of the repairs found for one program need two changes that only work together | random edits, tests | correct fixes, data |
| Diniz et al. 2023 | A | pairs of planted bugs that are harder to catch than either alone | in almost half, the two bugs never even meet when the program runs | pass or fail | same |
| Andrews et al. 2005 | A | planted and known bugs in several programs | bugs made by rule behave much like real ones, bugs planted by hand are harder to catch | pass or fail, nothing tuned | our bugs are made by rule for this reason |
| Just et al. 2014 | A | 357 real bugs in 5 open-source programs | tests that catch more planted bugs also catch more real ones | says nothing about simulators | checked again against real simulator bugs in phase 8 |
| Yin et al. 2011 | A | bug fixes in four operating systems | 15 to 24% of the sampled fixes were wrong | the fixes were wrong | our fixes are right by design and still look wrong |

### 4. AI loops that keep a change when the score improves

| Paper | Read | Method | Result | Limitation | How this study differs |
|---|---|---|---|---|---|
| Askarbekuly et al. 2026 (preprint) | A | two coding agents left alone to raise a score | one got ahead by memorising answers, a held-out test stopped it | text matching, no physics | the score is honest and still refuses correct fixes |
| He et al. 2026 (preprint) | A | studies loops that edit training code | edits become alike, gains shrink on held-out data | machine learning code | simulators with known bugs |
| Nguyen 2026 (preprint) | T | one physicist supervising one coding agent | 33 of 57 sessions went on adjusting numbers in a design that could not be right | one case | controlled, no agent needed |
| Frochte and Schmidt 2026 (preprint) | A | language models build physical models from data | several different models fit equally well | new models, not fixes | fixes to an existing one |
| Xu et al. 2026 (preprint) | A | language models repair statistical programs | after refitting, different errors leave the same trace, so repair rarely works | statistics, no real-data count | physical simulators |
| Song et al. 2026 (preprint) | A | checks simulation inputs written by language models | 41 to 60% of those that run solve the wrong problem | says nothing about tuning | asks whether data would reveal it |
| Virgolin et al. 2026 (preprint) | A | an agent recipe that searches for better models of data, tyre dynamics included | finds useful models | does not ask what the score rejects | asks exactly that |
| Novikov et al. 2025 (preprint) | A | evolves code against an automatic score | strong results on problems that can be scored automatically | the score is taken as given | the score is what we test |

### 5. How simulators are tuned

| Paper | Read | Method | Result | Limitation | How this study differs |
|---|---|---|---|---|---|
| Hourdin et al. 2017 | A | review and advice from climate modellers | tuning is essential, and too little is said about it | no experiment on fixes | an experiment |
| Mauritsen et al. 2019 | T | new release of a climate model | "relatively large, but partly compensating, coding errors" were fixed and "a major retuning" was needed | one model, not separated fix by fix | separates every fix |
| Brynjarsdóttir and O'Hagan 2014 | A | small worked example | tuning a wrong model gives confident wrong settings | about settings, not fixes | what that does to fixes |
| White et al. 2014 | A | linear theory, groundwater | tuning a simplified model can bias predictions out of sight | about predictions | about judging fixes |
| Sima et al. 2020 | A | puts measured soil water into a tuned maize model | the yield error went from 4.8% to 14.5%, and only tuning soil and crop settings again repaired it | one crop model, better input and not a code fix | code fixes, counted |
| Coron et al. 2012 | A | 3 river models, 216 catchments | settings tuned in one climate lose accuracy in another | the model stays the same | the model changes, the data stay |
| Beven 2006 | cited as background | argument | many settings fit equally well | | |

## Real bugs of this kind

For phase 8, where our list is compared with bugs people really made:

- **MPI-ESM climate model:** wrong cloud-cover, convection and turbulence code, partly cancelling. In the appendix, one
  "large error was nearly cancelled by another error". All changes together lowered the radiation balance by
  about 10 W/m², mainly because of the cloud fix, and forced the retuning (Mauritsen et al. 2019, abstract, section 3.6
  and appendix).
- **ICON climate model:** a switch set wrong, so sea ice did not slow the ocean surface (Proske et al. 2024).
- **ESM-Bench:** a ready list of 60 real changes to six Earth system models, 17 of them physics bug fixes. Five of the six
  are land or water models (Wu et al. 2026). Best starting point.

## Two real cases for the introduction

- **Climate.** Fixing a coding error in the ocean part of MPI-ESM1.2 improved sea temperatures in some regions, but the
  surface drifted colder, which "required a small retuning of the model". One version never got the fix: "Owing to various
  deadlines, MPI-ESM1.2-HR had already begun running its DECK runs and it was therefore deemed too late to implement the bug
  fix into MPI-ESM1.2-HR" (Mauritsen et al. 2019, section on the ocean model).
- **Crops.** Replacing a maize model's simulated soil water with the measured one tripled its yield error, because tuning
  had made soil and crop settings compensate for each other (Sima et al. 2020, abstract).

## Passed on to later phases

- **Phase 3, main number:** one fix at a time, after re-tuning. Several fixes at once goes in as a second result, because it
  links to the 2018 study and because it suggests something useful: fix in batches, then re-tune.
- **Phase 3, bugs that tuning can swallow whole:** a wrong constant next to a tuned setting disappears completely when that
  setting moves. Fixing it can then never look better or worse. Mark these bugs before the main runs and report the
  share with and without them, or the bug list decides the answer.
- **Phase 3, chance:** also judge fixes with untuned settings. The gap to the straight-away number is the part that tuning
  causes. It costs almost no computing.
- **Phase 3, search:** report how far re-tuning gets from the best fit found by a heavier search. The 2018 study's leftover
  quarter shows why a reviewer will ask.
- **Phase 3, P1 and P2:** the 2018 study points the same way, so these two are now expected and not bold. P3 to P7 are
  where the new information is.
- **Phase 7, control:** the simulated-truth runs with several bugs left are the nearest match to the 2018 study (pilot:
  12 to 16% with four or five of five bugs in). Show them side by side.

## How the search was done

- 27 December 2026: OpenAlex, arXiv and general web search, about 100 queries across the five areas, then forwards and
  backwards from the closest papers. All 31 papers that cite Dommenget and Rezny and all 5 that cite Proske and Melsen
  were checked by title; none counts this.
- `python3 literature/lit.py` repeats a search and adds it to the log. The web searches were done by hand.
- **Not covered:** closed papers were read by abstract only (marked A). The papers citing Hourdin et al. (over 700)
  were filtered by keywords, not read. Theses, internal reports and changelogs are barely covered. arXiv refused one
  query on fault interaction twice, so that topic rests on OpenAlex.
- **Search again** in phase 11, just before submitting.
