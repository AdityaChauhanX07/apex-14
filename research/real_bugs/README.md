# Are the planted bugs like real ones?

344 entries from the bug-fix logs of pvlib, airGR and VIC ([entries.csv](entries.csv), collected by [collect.py](collect.py)),
classified by their text alone with [these rules](rules.txt), in two separate runs of a large language model (LLM) that did not know
of each other ([answers.csv](answers.csv)). As a human check, the author classified 50 random entries as well ([author_50_answers.csv](author_50_answers.csv)).
Each side's answers were fixed by a fingerprint before the other side's were opened, see the log in
[03-design.md](../03-design.md).

| | pvlib | airGR | VIC |
|---|---|---|---|
| Entries | 223 | 60 | 61 |
| A calculated number was wrong | 79 and 63 | 22 and 21 | 33 and 31 |
| of these, the text names the mistake | 51 and 43 | 19 and 18 | 30 and 27 |
| of these, one of the four planted types | 16 and 16 | 4 and 4 | 7 and 7 |
| Share of the four types where the mistake is named | 31 and 37% | 21 and 22% | 23 and 26% |
| Share of the four types among all that count | 20 and 25% | 18 and 19% | 21 and 23% |

Two numbers are the two LLM runs. So the planted types cover 18 to 37% of the real bugs that made a number wrong, depending on the library and on what
is counted. Most of
the others are of another kind, such as a wrong variable, a wrong condition or a value that was never set. What the
paper finds is about the four types and need not hold for the rest.

**How often they agree.** The two LLM runs agree on 323 of 344 entries about whether an entry counts (94%, kappa 0.87), and
on the kind for 109 of the 114 that both count (96%, kappa 0.93). The author agrees with each run on 42 of 50 about whether an
entry counts (84%, kappa 0.59). Both count only 9 of the 50, and name the same kind for 8 of them (89%, kappa 0.62). The author
counts fewer: 10 of the 50, against 16 in each LLM run.

**Prior exposure.** Before the author classified the entries, a preliminary LLM-assisted review had classified the same 50. The author
knew its totals and its answers to rows 2, 19, 32 and 45, all "does not count", and did not open its file. Those answers are used
nowhere. Without these four rows the author and each run agree on 41 of 46 about whether an entry counts (89%, kappa 0.71). All 50
rows stay the main number.

All of it is in [report.txt](report.txt), made by [rounds.py](rounds.py).
