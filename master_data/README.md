# master_data

The complete record of the teach-and-repeat crevice navigation project: every
result that survived checking, every figure, the deliverables, and an honest
account of what was retracted and why.

Written so that someone who has never seen this project, agent or person, can
understand the work in full, reproduce any number in it, and avoid the mistakes
it already made.

Consolidated 2026-12-06 against commit `d944e10` on branch
`experiments/disturbance-study`. Full test suite at that commit: **99 passed**.

---

## Start here

| if you want | read |
| --- | --- |
| the finished work | `deliverables/final_report.md`, then the deck |
| what the project established, in five claims | `ROADMAP.md` section 0 |
| what every file does and how each number was produced | `ROADMAP.md` |
| what was retracted, excluded, and got wrong | **`WITHDRAWN.md`** |
| how the project got here, commit by commit | `TIMELINE.md` |
| to pick the work up and continue | `WITHDRAWN.md` section 7 |

**Read `WITHDRAWN.md` before trusting any figure that is not in `data/`.** Four
published claims were retracted and one whole experiment was withdrawn. Three
further documentation slips were found at consolidation and corrected on
2026-12-06 in the published report, the published deck and every copy here.
Everything is listed there with the corrected figure and the check that found
it.

---

## File tree

```
master_data/
├── README.md                     this file
├── ROADMAP.md                    every file, why it exists, how every result was produced
├── TIMELINE.md                   the detailed, commit-anchored history
├── WITHDRAWN.md                  retractions, exclusions, mistakes, and what to check
│
├── deliverables/
│   ├── README.md
│   ├── final_report.md           the full report (Claude Doc export)
│   ├── how_did_we_get_here_original.md   the original narrative timeline, unchanged
│   └── presentation/
│       ├── README.md             live link, slide-by-slide map
│       └── project/
│           ├── deck.json         slide order, sections, fonts
│           ├── deck.css          the visual system
│           └── slides/*.html     16 slides, one file each, speaker notes in <aside>
│
├── data/
│   ├── crevice/                  23 CSVs, the crevice studies
│   └── disturbance/              trials.csv and summary.json, the earlier phase
│
├── figures/
│   ├── crevice/                  9 files, including the belief GIF
│   └── disturbance/              5 files
│
└── code_snapshot/                8 design and audit documents from docs/
```

---

## data/crevice

Every CSV is the unmodified output of a study script. `ROADMAP.md` section 3.2
gives the exact command that produced each one, and section 5 is the data
dictionary.

| file | rows | what it answers |
| --- | --- | --- |
| `autonomy_probe.csv` | 300 | Does a convex slit need a demonstration? No, 300/300 unaided. |
| `transfer_v2.csv` | 2214 | Does a single-opening crack? No, guidance worth 0.000. |
| **`transfer_branching.csv`** | **2106** | **The main comparison.** Nine methods x 234 perturbed branching layouts. |
| `transfer_branching_corrected_hoffmann.csv` | 234 | The Hoffmann arm re-measured after the obstacle-sampling bug. 224/234. |
| `transfer_singleneck_corrected_hoffmann.csv` | 103 | The same correction on single-neck cracks. |
| `transfer_branching_geometry_stress.csv` | 356 | Where coupling earns its keep: 133/160 against 84/160 on perturbed layouts. |
| `branching_transfer_synthetic.csv` | 702 | The synthetic-layout version of the main sweep. |
| **`ablation.csv`** | **576** | **Causality.** None 123/144, correct 144/144, inverted 37/144, foreign 71/144, zero collisions. |
| `branching.csv` | 180 | Does a longer sensor fix it? No. Pocket rate flat at 50, 60, 46% across 3, 5, 8 m. |
| `localisation.csv` | 600 | Pose drift, single-neck family. |
| **`localisation_branching.csv`** | **486** | **The one regime where guidance prevents a loss.** 22 collisions against 3. |
| `displaced_starts.csv` | 1315 | A displaced start is not the hard part. |
| **`retrieval.csv`** | **480** | **The boundary, and the substitution curve.** 50% is a provable ceiling. |
| `matched_gap.csv` | 144 | The paired-world construction on its own. |
| `matched_gap_pilot.csv` | 12 | The smoke run that checked the generator first. |
| `guide_diagnostic.csv` | 100 | Three stored forms, same opening on 100/100. |
| `dmp_positive_control.csv` | 270 | What the DMP does earn: goal convergence. 54/90 against 90/90. |
| `planner_comparison.csv` | 712 | Planner cost and timing. |
| `planner_comparison_seed2.csv` | 284 | The independent-seed repeat of it. |
| **`terrain_ladder.csv`** | **120** | **An orbital map closes 88% of the gap.** 7, 22, 13, 24, 24 of 24. |
| **`terrain_quality.csv`** | **720** | **No cell size makes a keep-out map work.** 0/48 at 0.25 m. |
| `terrain_offset.csv` | 400 | Registration error erodes the map to worthless by 4 m. |
| `terrain_horizon.csv` | 320 | A longer sensor barely helps against a hazard that is not a shape. |

## data/disturbance

| file | what it is |
| --- | --- |
| `trials.csv` | 540 attempts. Five executors x seven disturbance levels x three mined routes x three trials, on the Freiburg Campus 2004-07-14 raw CARMEN log. |
| `summary.json` | Per level per method: completion with Wilson 95% intervals, route deviation, steering effort, bending energy, planning time. Carries the disturbance model as explicit parameters, plus its own fairness and limitations notes. |

## figures/crevice

| file | what it shows |
| --- | --- |
| `slide_crevice_paths.png` | The driven paths of each method through a branching hazard. |
| `slide_crevice_crossing.png` | Crossing positions against the human repeatability floor. |
| `slide_crevice_transfer.png` | The main sweep, by method. |
| `slide_crevice_branching.png` | The branching hazard family and the pocket. |
| `slide_crevice_localisation.png` | Crossings and collisions against pose drift. |
| **`slide_belief_paths.png`** | **What the rover believes, not what is there.** The figure that replaced the misleading full-map version. |
| `slide_belief_horizons.png` | The believed map at each horizon through one drive. |
| **`crevice_belief.gif`** | The belief grid filling in as the rover drives, with the dead end staying hidden until it is entered. |
| `slide_terrain.png` | Four panels: the soft ground, the orbital map's view of it, the soft-cost drive, the keep-out drive. |

The two belief figures exist because an earlier figure drew the full map and so
implied knowledge the rover never had. `TIMELINE.md` phase 6 has the story and
the two bugs found while fixing it.

## figures/disturbance

| file | what it shows |
| --- | --- |
| `slide_disturbance.png` | Completion by executor and disturbance level. |
| `slide_shape.png` | Path shape and bending energy. |
| `slide_localisation.png` | Pose error through the drive. |
| `slide_route_mining.png` | The mined route windows out of the Freiburg log. |
| `slide_executor_attempts.png` | What each online-DMP executor design cost. |

## code_snapshot

The project's own design and audit documents, copied from `docs/`. These are
the contemporaneous record and were **not** rewritten at consolidation, so where
they disagree with `ROADMAP.md` the roadmap is the checked version.

| file | what it is |
| --- | --- |
| `project_scope.md` | The original scope. |
| `dmp_method.md` | The DMP formulation as implemented. |
| `crevice_study.md` | The main study document, 13 sections. Section 5 was rewritten as a bug report after the Hoffmann withdrawal. Sections 10 and 11 are "Similarity is not identity" and "When is a human worth calling?". |
| `crevice_audit.md`, `crevice_audit_2.md` | The two audit passes that caught the obstacle-sampling bug and the pooled-rate error. |
| `crevice_planner_comparison.md` | Planner cost and timing. |
| `closed_loop_icp.md` | The closed-loop ICP study. |
| `disturbance_study.md` | The disturbance study design and its limitations. |

One row of `crevice_study.md` carried a mean in a column of medians. It was
corrected on 2026-12-06, here and in `docs/crevice_study.md`, along with two
other documentation slips. `WITHDRAWN.md` section 5.

---

## Reproducing anything here

```
cd <repo root>
git checkout experiments/disturbance-study      # d944e10
pip install --break-system-packages pybullet    # only for the disturbance phase
python -m pytest -q                             # expect 99 passed
```

Then run the command given for that result in `ROADMAP.md` section 3.2. Every
study is seeded with an explicit `--seed` whose default is the date of the
original run, so a rerun with the same arguments reproduces the same CSV.

Outputs land in `results/<area>/`. The copies here are those outputs unchanged.

---

## The five things most worth knowing before you change anything

1. **Soft ground must stay out of `Layout.clearance`.** The whole terrain
   family depends on a hazard no laser can report. Folding it into clearance
   makes every terrain result silently trivial. Guarded by test.
2. **Guide cost is additive and only on already-passable cells.** If guidance
   is ever allowed to open a blocked cell, the zero-collision safety result is
   void.
3. **A turnaround is a failed opening choice, not a success.** Every retrieval
   arm reaches the goal 24 of 24 because a rover that takes the dead end comes
   back. Pinned by test.
4. **One orbital map realisation per world, shared by every arm.** Realising it
   per arm lets an arm win on luck and already produced one retracted claim.
5. **The strongest-scoring arms are oracles.** Every arm at 100 percent is
   handed the viable side by the world generator. They bound what is
   achievable. They are not methods. The only mechanism here that needs no
   oracle is `src/crevice_ignorance.py`.

`ROADMAP.md` section 6 has the full list.
