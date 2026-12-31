# Does fixing a bug make a simulator look worse?

**Result.** With the old settings, 53 to 70% of correct bug fixes make the match to real data look worse. Tuned again, 13 to 17% still do.
[Paper](paper.pdf) · [Slides](slides.pdf) · [Video](https://youtu.be/CQAoYBvYx7s)

When a simulator has been tuned to real data with a bug inside, the settings bend around the bug. Take the bug out and the
match to real data can get worse, even though the code is now right. This study counts how often that happens in three
unrelated simulators.

apex-14's lap simulator is one of the three. The other two are a river-flow model and a solar-panel model.

| Phase | What it settles | Where |
|---|---|---|
| 1 | question, terms, predictions | [01-question.md](01-question.md) |
| 2 | literature, and what is left to claim | [02-literature.md](02-literature.md) |
| 3 | study design and the list of planted bugs, saved before the main runs | [03-design.md](03-design.md), [bugs/list.md](bugs/list.md) |
| 4 | data: sources, licences, what dropped out | [04-data.md](04-data.md), [get_data/](get_data/) |
| 5 | simulators, the bug switches, the tuning, and how each was tested | [05-simulators.md](05-simulators.md), [sims/](sims/) |
| 6 | trial run, what it changed, the frozen plan of the main runs | [06-trial.md](06-trial.md), [runs/](runs/) |
| 7 | main experiments | 200 bug sets in each simulator: [runs/main_results.txt](runs/main_results.txt), checked by a second program. raw tables: [runs/raw/parts/](runs/raw/) |
| 8 | attempts to break the result | [runs/main_robust.txt](runs/main_robust.txt): other cutoffs, leaving things out, and reruns with other measures of error, fewer settings and a longer search. Bug fixes of real simulators: [real_bugs/](real_bugs/) |
| 9 | figures and tables | code: [figures/](figures/), output: [paper/made/](paper/made/) |
| 10 | paper | source: [paper/](paper/). slides: [slides/](slides/). `sh rebuild.sh` builds every number, table and figure again from the stored tables, then both |
| 11 | review of the full draft | what it changed: the log in [03-design.md](03-design.md) |
| 12 | release | [paper.pdf](paper.pdf), [slides.pdf](slides.pdf) |

[pilot/](pilot/) holds the first small test: code, result tables and one script that rebuilds them.

**Use of large language models.** The author conceived and directed the research, formulated the research question, oversaw the
experimental design, made final methodological and editorial decisions, and conducted the human classification check described in
Appendix C of the paper. Large language models (LLMs) were used extensively as assistive tools throughout the research process,
supporting code development, manuscript preparation, literature searches, methodological review, computational verification, and bug
classification. The log in [03-design.md](03-design.md) says where they mattered for the design.

Raw race telemetry, circuit maps, river and solar records are downloaded by the scripts and never committed. The one
exception is a year of measured flow of one river in [figures/example.json](figures/example.json), for the opening picture.
