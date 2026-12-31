# Facts for each slide

Not a script. The words should be the speaker's own. About 4 minutes for the first nine and 5 for the results.

1. **Title.** What the study is about in one sentence.
2. **One bug is fixed.** Grey is the measured flow. Blue: the bug is fixed and the settings stay. Orange: fixed and tuned
   again, better than blue but still worse than with both bugs in. Last panel: both bugs fixed, the best of all.
   The river comes from the trial run and was picked for this. The two bugs: the tilt of the Earth counted twice (this one is
   fixed) and a missing part of the sunlight equation. How often it happens is the question.
3. **In practice.** The climate model is MPI-ESM1.2. The maize case is better input data, not a bug fix.
4. **The question.** What is new is the count: single fixes, in the code, against real measurements.
5. **Simulators.** Small on purpose: a set that counts needs a few thousand fits. The settings are numbers nobody can look up, such
   as tyre grip or the size of the soil store.
6. **Bugs.** The rule goes through every equation and makes the same four mistakes wherever they fit. A set counts only if the
   simulator with all five bugs still explains half of the variance once tuned.
7. **Judged twice.** Five bugs give 32 mixes and 80 single fixes. "Looks worse" means the error rises by more than 1%.
   Tuning again can only help on the same data, so the question is by how much.
8. **Why.** Synthetic data are made by the bug-free simulator, so there the other bugs are the only possible reason.
9. **Predictions.** Written down and frozen before the main runs. Each one can fail.
10. **Main result.** Read the blue row first, then the orange one. The grey rings are synthetic data, come back to them on the
    next slide. Rivers and solar are close to each other, racing is a little lower.
11. **Why.** Dark: the other bugs alone are enough. Purple: the simulator's own flaws alone are enough. Light: it takes both. The synthetic data are the
    key point. A perfect model would have the same problem as long as other bugs are in.
12. **Bugs left.** The grey line starts at zero because nothing else is wrong there. The orange one does not, that is the
    simulator's own flaws.
13. **Loop.** Left: bugs still in when the loop stops. Right: how often at least one of the fixes left raises the error. The harm on
    unseen data is small in most cases, which is also why nobody would notice.
14. **What a worse match means.** With the old settings most correct fixes and most wrong changes fail alike.
15. **Attempts.** All of them were fixed before the main runs. The share depends on where the line is drawn, but it never gets
    near zero.
16. **Limits.** Say them plainly. The river numbers mostly describe mild bug sets.
17. **To take away.** The three points follow from the results, but whether they help in practice was not tested.
