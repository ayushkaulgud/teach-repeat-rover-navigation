# Final report (IEEE format)

The CS378 FRI final report, due 2026-12-11. IEEE conference template, 6 pages
of the 8 allowed.

| file | what it is |
| --- | --- |
| `paper.pdf` | the built paper |
| `paper.tex` | source |
| `refs.bib` | 10 references |
| `figs/*.pdf` | the three figures, built for print by `src/paper_figures.py` |
| `IEEEtran.cls`, `IEEEtranS.bst` | the IEEE class and bibliography style, vendored so the build needs no network |
| `demo.mp4` | the 60 s demo video, built by `src/demo_video.py` |
| `narration.md` | the narration script, timed to the video's cuts |

## Building

```
cd master_data/deliverables/paper
pdflatex paper && bibtex paper && pdflatex paper && pdflatex paper
```

Expect 6 pages, no errors and no overfull boxes.

## Rebuilding the figures and the video

```
python src/paper_figures.py master_data/deliverables/paper/figs
python src/demo_video.py    master_data/deliverables/paper/demo.mp4
```

Both read the archived CSVs under `master_data/data/` and the simulation in
`src/`, so the figures and the paper cannot drift apart from the results.

## Outstanding

The abstract ends with the literal placeholder `VIDEO_LINK_HERE`. It needs the
hosted URL of `demo.mp4` before submission, per the assignment's requirement
for an accessible demo link at the end of the abstract.

## How the paper maps to the grading rubric

| rubric item | points | where |
| --- | --- | --- |
| Paper completeness | 100 | all six required sections present |
| Demo video | 50 | `demo.mp4`, linked from the abstract once hosted |
| Introduction, clarity of main claim | 30 | Section I, claim in bold |
| Related work | 10 | Section II, 9 cited works |
| Methods | 30 | Section III |
| Experiments | 30 | Section IV, nine subsections, 8 tables, 3 figures |
