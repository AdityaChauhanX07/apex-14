# Facts for each slide

Not a script. The words should be the speaker's own. In brackets: how long, and the clock when the slide ends. About 9 minutes in all,
so there is one to spare.

1. **Title** (0:10, 0:10). The strip is 100 correct fixes. The orange ones still look worse after tuning again.
2. **One bug is fixed** (0:40, 0:50). Grey is the measured flow. Blue: one bug is fixed and the settings stay, the error is up by a third. Orange:
   fixed and tuned again, better than blue but still worse than with both bugs in. Last panel: both bugs fixed, the best of all.
   The river comes from the trial run and was picked for this. How often it happens is the question.
3. **Why** (0:45, 1:35). One bug leaves out part of the sunlight, so far too little water evaporates. The other doubles the tilt of the Earth. The
   summer sun gets too strong, and that brings some of the evaporation back. Repair the tilt, and 440 mm fall to 199, further away from
   the right 1160. Tuning can move water around in the soil, but it makes up for only part of this.
   An everyday picture, if wanted: a clock runs ten minutes fast, and its owner always leaves ten minutes late. Together they are on
   time. Repair only the clock, and they are late.
4. **In practice** (0:30, 2:05). The climate model is MPI-ESM1.2. The maize case is better input data, not a bug fix.
5. **Question and answer** (0:35, 2:40). Each square is one of 100 correct fixes. Blue: most of them look worse with the old settings. Orange: 13 to 17
   still do after tuning again. What is new is the count: single fixes, in the code, against real measurements. The closest study put
   five true parameter values back at once into a climate model, and judged them against output of the same model.
6. **Simulators** (0:30, 3:10). Small on purpose: a set that counts needs a few thousand fits. The settings are numbers nobody can look up, such
   as tyre grip or the size of the soil store.
7. **Bugs** (0:30, 3:40). The rule goes through every equation and makes the same four mistakes wherever they fit. A set counts only if the
   simulator with all five bugs still explains half of the variance once tuned.
8. **Judged twice** (0:35, 4:15). "Looks worse" means the error rises by more than 1%. Synthetic data are made by the bug-free simulator, so there
   the other bugs are the only possible reason. On measured data the simulator's own flaws can be one too.
9. **Predictions** (0:25, 4:40). Written down and frozen before the main runs. Each one can fail. Two or three are enough to say aloud, such as P1, P2 and P4.
10. **Main result** (0:40, 5:20). Read the blue bars first, then the orange ones. Rivers and solar are close to each other, racing is a little lower.
11. **Reasons** (0:35, 5:55). Dark: the other bugs alone are enough. Purple: the simulator's own flaws alone are enough. Light: it takes both. The
    synthetic data are the key point. A perfect model would have the same problem as long as other bugs are in.
12. **Bugs left** (0:25, 6:20). The grey line starts at zero because nothing else is wrong there. The orange one does not, that is the
    simulator's own flaws.
13. **Loop** (0:35, 6:55). Left: bugs still in when the loop stops. Right: how often at least one of the fixes left raises the error. The harm on
    unseen data is small in most cases, which is also why nobody would notice.
14. **What a worse match means** (0:35, 7:30). With the old settings most correct fixes and most wrong changes fail alike. After tuning again the
    two come apart.
15. **Attempts** (0:25, 7:55). All of them were fixed before the main runs. The share depends on where the line is drawn, but it never gets
    near zero.
16. **Limits** (0:40, 8:35). Say them plainly. Large language models classified the real bug fixes, and the author checked 50 by hand. The two shares
    have different wholes: 18% is of every bug that gave a wrong number, 37% only of those whose text names the mistake. The river
    numbers mostly describe mild bug sets.
17. **To take away** (0:20, 8:55). Say the sentence and stop. Leave the code on the screen for a few seconds. The advice follows from the results, but
    whether it helps in practice was not tested.
