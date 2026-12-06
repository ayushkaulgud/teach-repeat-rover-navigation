# ROADMAP

Every file this project produced, why it exists, what it does, and how each
published result was produced. Written for an agent or a person picking the
work up cold, with no access to the conversations that produced it.

Consolidated 2026-12-06 against commit `d944e10` on branch
`experiments/disturbance-study`. Every number quoted below was recomputed from
the archived CSVs in `data/` during consolidation, not copied from the report.
Where a recomputation disagreed with what the report or the deck says, the
disagreement is recorded here and in `WITHDRAWN.md` rather than smoothed over.

---

## 0. Orientation: what the project actually established

Read this before anything else. The project set out to show that Dynamic
Movement Primitives let a rover generalise a taught crevice crossing to a new
hazard. That premise did not survive. Five claims did.

1. **A stored manoeuvre does not steer the rover. It breaks a tie.** The stored
   path becomes an additive cost on cells a live planner has already judged
   passable, so it can rerank candidate routes but never open a blocked cell.
2. **How the manoeuvre is stored does not matter.** Plain waypoints, a
   start-goal-frame DMP and a crevice-frame DMP pick the same opening on 100 of
   100 layouts. The DMP machinery is sound and is never asked to do anything
   only it can do.
3. **Two of three hazard families need no demonstration at all.** Convex slits:
   300 of 300 unaided. Single-opening cracks: guidance changes the outcome by
   0.000. Only branching fissures, where one opening is a dead end, pay.
4. **Transfer works by location, never by appearance.** On paired worlds that
   are bit-identical in every sensable feature, 50 percent is a provable
   ceiling, not a measurement. A unit test pins it.
5. **An orbital hazard map wrong about half the ground closes 88 percent of the
   gap to perfect knowledge.** This argues against the project's own thesis and
   is the most useful engineering sentence in it.

Four claims were published internally and then withdrawn. They are in
`WITHDRAWN.md`. Read that file before trusting any figure that is not in
`data/`.

---

## 1. Environment and reproduction

```
repo    teach-repeat-rover-navigation
branch  experiments/disturbance-study
commit  d944e10
python  3.11+, numpy, scipy, matplotlib, pandas, pybullet
```

`pybullet` is needed only by the earlier disturbance and ICP phase, not by any
crevice study. In a fresh container it must be installed with
`pip install --break-system-packages pybullet`.

Full test suite, verified 2026-12-06:

```
$ python -m pytest -q
99 passed in 19.18s
```

Everything is run from the repo root as a module path, for example
`python -m src.crevice_transfer_study`. Study scripts write CSVs under
`results/<area>/` and figures under `results/<area>/`. The copies archived here
under `data/` and `figures/` are those outputs, unchanged.

Every study is seeded. The seed is an explicit `--seed` argument with a dated
default, so a rerun with the same arguments reproduces the same CSV. Seeds were
chosen as the date of the run (`20261129`, `20261130`, `20261202`) and carry no
other meaning.

---

## 2. Architecture: the layer stack

Nothing below depends on anything above it.

```
  study drivers          crevice_transfer_study, crevice_ablation_study, ...
        |                 one question each, writes one CSV
        v
  guidance + sensing     crevice_planners.drive_local
        |                 occupancy belief, A*, guide cost, drift, traps
        v
  worlds                 crevice_world (geometry), crevice_terrain (soft ground)
        |                 Layout, Crevice, Demonstration, TerrainWorld
        v
  primitives             dmp.py (transformation system, canonical phase, RBFs)
```

Three ideas carry the whole stack.

**The belief grid.** `drive_local` never sees the world. It keeps an occupancy
grid with four states (`UNKNOWN=0`, `FREE=1`, `BLOCKED=2`, `OCCLUDED=3`) at
`DEFAULT_RESOLUTION_M = 0.1`, raycast from the rover's pose out to the sensor
horizon, with bounded occlusion behind obstacles (`shadow_depth_m=1.0`). It
plans 8-connected A* over that belief with `unknown_is_free=True`, drives
`commit_m=0.8` of the plan, rescans, replans. This is what makes every arm
honest: an arm that scores well has to have sensed its way there.

**The guide cost.** A stored manoeuvre is rasterised, a Euclidean distance
transform is taken, and the per-cell cost

```
    c(x) = w * (1 - exp(-d / lambda))        w = 3.0, lambda = 1.5 m
```

is added to cells that are **already passable**. `guide_cost` in
`crevice_planners.py`. The consequence is structural: a wrong demonstration can
cost distance but can never drive the rover into rock it can see. The ablation
study measures exactly that, and gets zero collisions in all four arms
including the deliberately inverted one.

**Oracles are labelled.** Several arms are handed the answer by the world
generator (`hint = the viable side`). They are upper bounds, not methods. Every
such arm is named in section 6 and in the report's limitations. The only
mechanism in the project that needs no oracle is `crevice_ignorance.py`.

---

## 3. Module-by-module

### 3.1 Core: worlds, planning, primitives

| file | lines | why it exists | what it does |
| --- | --- | --- | --- |
| `src/crevice_world.py` | 371 | the simulated hazard | `Crevice` and `Layout` geometry in a 20 x 14 m planar world, rover radius 0.42 m, grid 0.1 m. Generates convex slits, single-neck cracks and branching fissures. `Demonstration` holds a recorded human path. `crossing_offsets` and `rounded_ends` reduce a path to where it crossed, in fractions of the crack half-length, which is the unit every crossing-error figure uses. `layout_signature` and `group_by_layout` let a study pair worlds that are identical in sensable features. |
| `src/crevice_planners.py` | 467 | the only driving code | `astar` (8-connected, obstacle inflation), `plan_global` (A* on the true layout, the oracle route), `SensorModel` (horizon, occlusion depth), `DriftModel` (random-walk pose error, sigma per root metre, believed vs true pose), and `drive_local`, the sense-plan-commit loop every crevice result goes through. `guide_cost` builds the distance-transform cost. `LocalPlannerResult` carries path, outcome reason, clearance, replans and, since the belief work, the final `grid`. |
| `src/crevice_terrain.py` | 264 | hazards no sensor can report | `SoftGround` patches deliberately kept **out** of `Layout.clearance`, so no laser can see them. `TerrainWorld` answers `trapped`, `soft_mask`, `blocked_mask` and `firm_route_exists`. `OrbitalSurvey(cell_m, recall, false_positive, offset_m)` models an orbital hazard map wrong the four ways real ones are: coarse ground sample distance, missed hazards, false alarms, registration error. `prior_cost` turns flags into a soft cost, `keepout` into hard no-go. `open_terrain` generates the worlds. |
| `src/dmp.py` | 259 | the primitive the project was about | Discrete DMP: transformation system, canonical phase, RBF forcing term learned in the start-goal frame, spatial scaling and rotation on replay. Correct and tested. Its own positive control (3.4) is where it earns its place. |
| `src/crevice_ignorance.py` | 133 | the one thing with no oracle | `ambiguity(grid, goal_cell, min_hidden_m2=2.0, min_ways=2)` reads **only the believed grid** and returns whether the rover is at a decision it cannot resolve from here: two ways on, nothing sensed through either, enough hidden area behind each to hide a mission-ending trap. `mouth_poses` finds where to stand to look. This is the piece that would run on a real rover as written. |
| `src/navigation_metrics.py` | 80 | shared reductions | Path length, clearance, steering effort, bending energy. Used by both phases. |

### 3.2 Crevice study drivers

Each writes one CSV, archived in `data/crevice/`. Commands are given exactly
as run. Default arguments are shown where they matter.

**`crevice_autonomy_probe.py` -> `autonomy_probe.csv`** (300 rows)
Question: does the convex slit need help at all?
```
python -m src.crevice_autonomy_probe
```
Result: 300 of 300 reached the goal, every single `reason` the string
`reached the goal`. Five demonstrations x 60 perturbed layouts. This is the
first of the two negatives, and it is what makes the branching result
credible.

**`crevice_branching_study.py` -> `branching.csv`** (180 rows)
Question: does a longer sensor make the branching problem go away?
```
python -m src.crevice_branching_study --layouts 60 --horizons 3 5 8
```
Result: unaided and guided both reach 60/60 at 3 m and 5 m, 57/60 and 59/60 at
8 m. Reaching the goal is not the discriminator. The discriminator is **which
opening**, which this CSV reports as `alone_ratio` and `guided_ratio` detours.
The study doc reads the pocket-taking rate off this at 50, 60 and 46 percent
across the three horizons, intervals overlapping, which is the finding: seeing
further does not stop the planner choosing wrong, it only makes being wrong
cheaper (p90 detour 2.33x -> 1.45x).

**`crevice_transfer_study.py` -> `transfer_branching.csv`** (2106 rows)
**This is the main comparison.** Nine methods x 234 perturbed branching
layouts.
```
python -m src.crevice_transfer_study --demos data/crevice/demos_branching.json \
    --out results/crevice/transfer_branching.csv --trials 24 \
    --strengths 0.0 0.3 0.6 --neck-jitter 0.04 --seed 20261129
```
Recomputed 2026-12-06:

| method | n | reached | same opening (of reached) | median crossing error |
| --- | --- | --- | --- | --- |
| `local_astar` | 234 | 100.0% | 82.9% | 0.0376 |
| `guided_waypoints` | 234 | 100.0% | 100% | 0.0164 |
| `guided_start_goal` | 234 | 100.0% | 100% | 0.0178 |
| `guided_crevice_frame` | 234 | 91.9% | 100% | 0.0186 |
| `dmp_hoffmann` | 234 | 95.7% | 100% | 0.0183 |
| `dmp_start_goal` | 234 | 70.1% | 100% | 0.0158 |
| `dmp_crevice_frame` | 234 | 58.1% | 100% | 0.0173 |
| `raw_waypoints` (blind) | 234 | 74.4% | 100% | 0.0154 |
| `anchored_waypoints` (blind) | 234 | 31.2% | 100% | 0.0127 |

Against the human's own repeatability floor of 0.0129 half-lengths, the guided
arms cross at 1.27x and the unguided planner at 2.91x.

Note the two blind rows. Replaying a recorded path open-loop collides on 26 and
53 percent of drives because the terrain moved. Guiding a live planner instead
of replaying a path is most of why anything in this project works.

**`transfer_v2.csv`** (2214 rows) is the same study on the **single-neck**
family, four perturbation strengths, 246 layouts. It is the second negative:
guidance changes the outcome by 0.000 where there is no choice to make.

**`crevice_ablation_study.py` -> `ablation.csv`** (576 rows)
Question: is the demonstration causing the choice, or merely correlated with it?
```
python -m src.crevice_ablation_study --demos data/crevice/demos_branching.json \
    --trials 8 --strength 0.4 --seed 20261130
```
Recomputed 2026-12-06, 144 drives per arm:

| guidance | same opening as human | collided | median detour |
| --- | --- | --- | --- |
| none | 123/144 | 0 | 0.96x |
| correct | 144/144 | 0 | 1.00x |
| inverted to the other opening | 37/144 | 0 | 1.97x |
| from an unrelated layout | 71/144 | 0 | 1.92x |

Inverting the demonstration drops agreement from 100 percent to 26 percent.
That is causality, not correlation. And zero collisions in every arm including
the inverted one is the safety claim, measured rather than argued: a bad
manoeuvre costs about double the driving and cannot drive you into a visible
wall. The fourth row matters most for deployment, because retrieving the wrong
stored manoeuvre is far likelier than storing a bad one and costs nearly as
much.

**`crevice_localisation_study.py` -> `localisation.csv`, `localisation_branching.csv`**
(600 and 486 rows)
Question: what happens as the rover's sense of its own position fails?
```
python -m src.crevice_localisation_study --demos data/crevice/demos_v2.json \
    --drifts 0.0 0.08 0.15 --trials 8 \
    --out results/crevice/localisation_branching.csv
```
Recomputed at the largest drift (sigma = 0.15 m per root metre), 72 drives per
method:

| method | crossed safely | arrived at the true goal | collided |
| --- | --- | --- | --- |
| `local_astar` | 35/72 | 6/72 | 22 |
| `guided_world` | 65/72 | 19/72 | 3 |
| `guided_reanchored` | 68/72 | 13/72 | 2 |

This is the **only** regime in the project where a demonstration prevents a
loss rather than an inefficiency. The mechanism: recovering from a wrong
opening is a long drive along the crack face with a position estimate decaying
the whole way, and guidance avoids needing the recovery.

Do not oversell it. At sigma = 0.15 no arm reliably arrives at the true goal,
because the pose estimate has degraded too far. The claim is about crossing the
hazard safely, not about completing the traverse.

**`crevice_retrieval_study.py` -> `retrieval.csv`** (480 rows)
Question: can a manoeuvre be retrieved by similarity, and what is a
demonstration worth in metres of sensing?
```
python -m src.crevice_retrieval_study --demos data/crevice/demos_branching.json \
    --pairs 12 --horizons 2 3 4 6 --seed 20261130
```
Five arms x 12 paired worlds x 2 worlds x 4 horizons. The pairs are the heart
of it: two worlds bit-identical in every feature the rover can sense, with the
viable opening on opposite sides.

Recomputed at 3 m, 24 drives per arm:

| arm | took the viable opening | both worlds of a pair right |
| --- | --- | --- |
| `none` | 12/24 | 0/12 |
| `retrieved` (by similarity) | 12/24 | 0/12 |
| `gated` (similarity with a confidence gate) | 12/24 | 0/12 |
| `revisit` (a prior visit to this place) | 24/24 | 12/12 |
| `stale` (from a hazard that looked alike) | 0/24 | 0/12 |

**50 percent is a provable ceiling, not a measurement.** Any retrieval rule
reads the same features in both worlds of a pair, so it answers the same in
both, so it is right in one and wrong in the other. Only identity of place can
answer differently. `tests/test_crevice_retrieval.py` asserts the pair
construction, so the ceiling is pinned by a test rather than by prose.

The same CSV carries the substitution curve, as `distance_delta_vs_none_m`
medians:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| `revisit` | -10.87 m | -8.44 m | -6.84 m | -1.30 m |
| `stale` | +10.25 m | +10.13 m | +8.55 m | +3.57 m |

A demonstration is worth 10.9 m of driving to a rover that sees 2 m and 1.3 m
to one that sees 6 m. Stored knowledge and sensing range are substitutes at a
measurable rate. The same curve bounds the damage: sensing is what lets the
planner override a wrong hint, and `stale` first-gap-viable rises from 0/24
below 6 m to 11/24 at 6 m, meaning the planner never overrode bad guidance
until the sensor could see the dead end for itself.

**`crevice_matched_gap_study.py` -> `matched_gap.csv`, `matched_gap_pilot.csv`**
(144 and 12 rows)
The paired-world construction on its own, before the retrieval arms were added.
```
python -m src.crevice_matched_gap_study --pairs 12 --horizons 3 6 --seed 20261130
```
At 3 m: `none` 12/24 viable and 12/24 entered the decoy, `correct` 24/24,
`wrong` 0/24 and 24/24 decoy. At 6 m the asymmetry starts to break, `none`
19/24, which is the sensor beginning to see the dead end. `matched_gap_pilot.csv`
is the 12-row smoke run that checked the generator before the full sweep.

**`crevice_guide_diagnostic.py` -> `guide_diagnostic.csv`** (100 rows)
Question: does the form the manoeuvre is stored in change anything?
```
python -m src.crevice_guide_diagnostic --demos data/crevice/demos_branching.json \
    --trials 6 --strength 0.6 --seed 20261130
```
The three `*_gap` columns are signed **crossing positions** in half-lengths, not
labels, so agreement means agreement of sign. Recomputed: all three forms pick
the same side on **100 of 100** layouts. Median path divergence between plain
points and the crevice-frame DMP is 0.80 m with a worst case of 2.79 m, so the
paths genuinely differ while the decision never does.

This is the negative DMP result, stated precisely: the machinery works, the
paths differ, and the only thing that reaches the planner is which side.

**`dmp_positive_control.py` -> `dmp_positive_control.csv`** (270 rows)
Question: is there anything the DMP does that a list of points cannot?
```
python -m src.dmp_positive_control --demos data/crevice/demos_branching.json
```
Yes, and this is where it shows. 90 cases per executor:

| executor | reached | median goal error | median max deviation |
| --- | --- | --- | --- |
| `fixed_replay` | 54/90 | 0.000 m | 1.485 m |
| `reanchored_replay` | 90/90 | 0.000 m | 1.824 m |
| `online_dmp` | 90/90 | 0.011 m | 1.820 m |

A DMP converges to a displaced goal by construction. Fixed replay does not,
and fails 36 of 90 for that reason. The honest summary is that the DMP's value
in this project is goal convergence under displacement, not generalisation to a
new hazard.

**`crevice_start_study.py` -> `displaced_starts.csv`** (1315 rows)
Robustness of the whole comparison to where the rover starts. Lateral and
heading displacement crossed with every method. Takes no arguments.

**`crevice_planner_comparison.py` -> `planner_comparison.csv`, `planner_comparison_seed2.csv`**
(712 and 284 rows)
Cost and timing of the planners rather than their outcomes. `planning_ms`,
`runtime_ms`, `replans`. The `seed2` file is the independent-seed repeat that
checked the timing conclusions were not one seed's artefact.
```
python -m src.crevice_planner_comparison --jobs 4 --trials 3 --seed 20261129
```

**`crevice_terrain_study.py` -> `terrain_ladder.csv`, `terrain_quality.csv`, `terrain_offset.csv`, `terrain_horizon.csv`**
(120, 720, 400, 320 rows)
Question: what if the hazard is one no sensor can report at any range?
```
python -m src.crevice_terrain_study --mode ladder   --worlds 24 --seed 20261202
python -m src.crevice_terrain_study --mode quality  --worlds 16 --seed 20261202
python -m src.crevice_terrain_study --mode offset   --worlds 16 --seed 20261202
python -m src.crevice_terrain_study --mode horizon  --worlds 16 --seed 20261202
```
Five arms: `blind` (sensor only), `orbital` (orbital map as a soft cost),
`orbital_strict` (the same map as a keep-out), `oracle` (perfect knowledge),
`oracle_orbital` (perfect knowledge plus the map).

`ladder`, recomputed, 24 worlds at 3 m sensing and 1 m orbital cells:

| arm | reached | bogged | no plan | over budget |
| --- | --- | --- | --- | --- |
| `blind` | 7/24 | 17 | 0 | 0 |
| `orbital` | 22/24 | 2 | 0 | 0 |
| `orbital_strict` | 13/24 | 3 | 6 | 2 |
| `oracle` | 24/24 | 0 | 0 | 0 |
| `oracle_orbital` | 24/24 | 0 | 0 | 0 |

The soft-cost map closes (22 - 7) / (24 - 7) = **88 percent** of the gap to
perfect knowledge. Where an orbital map exists and is registered, the
engineering answer is to upload the map, not to call an operator. This is the
result that argues against the project's own thesis, and it is also what makes
every comparison fair: the planner is handed the same map the human was
looking at, so the comparison is about judgment rather than about who had more
information.

`quality`, recomputed, 48 drives per cell size:

| cell | `orbital` reached | `orbital_strict` reached | `orbital_strict` no plan | `orbital_strict` bogged |
| --- | --- | --- | --- | --- |
| 0.25 m | 37/48 | **0/48** | 48/48 | 0/48 |
| 1 m | 40/48 | 21/48 | 16/48 | 6/48 |
| 2 m | 29/48 | 23/48 | 4/48 | 21/48 |

**No cell size makes a keep-out map work.** Fine cells plus a 5 percent false
positive rate scatter hundreds of flags, each inflated by the rover footprint,
and the world becomes impassable: no drive reached the goal and none bogged
down, because none got anywhere. Coarse cells stop resolving the traps and the
rover drives into them. The soft-cost arm never fails this way at any setting
tested. A cost is a preference. A keep-out is a claim.

`offset`, recomputed, 16 drives per offset: `orbital` reached 15, 12, 7, 8, 4
at 0, 1, 2, 3 and 4 m of registration error, against `blind` at a flat 4. The
map erodes to worthless by 4 m and never goes below. Separately, 2 m of offset
drops `oracle_orbital` from 16/16 to 10/16, so a misregistered prior corrupts
otherwise correct guidance. That is the dangerous case, not the useless one.

`horizon`, recomputed, 16 drives per horizon: `blind` 4, 4, 6, 6 at 2, 3, 4 and
6 m. A longer sensor barely helps against a hazard it cannot sense, which is
the point of the terrain family.

### 3.3 Visual producers

| file | produces | notes |
| --- | --- | --- |
| `src/crevice_visuals.py` | `slide_crevice_paths.png`, `slide_crevice_crossing.png`, `slide_crevice_transfer.png`, `slide_crevice_branching.png`, `slide_crevice_localisation.png` | Reads the transfer, branching and localisation CSVs. The path figures draw the world as the *reader* sees it, with everything visible. |
| `src/crevice_belief_visuals.py` | `slide_belief_paths.png`, `slide_belief_horizons.png`, `crevice_belief.gif` | Draws what the **rover** believes, not what is there. `Recorder` captures the belief grid at the last scan before the **first** crossing. `draw_belief` fogs `UNKNOWN`. `pick_world(seed)` selects, by measurement rather than by eye, the world in which the unguided arm takes the dead end. The GIF steps the horizon through the drive. |
| `src/crevice_terrain_visuals.py` | `slide_terrain.png` | Four panels: the soft ground, the orbital map's view of it, the soft-cost drive, the keep-out drive. |
| `src/disturbance_visuals.py` | `slide_disturbance.png`, `slide_shape.png`, `slide_localisation.png`, `slide_route_mining.png`, `slide_executor_attempts.png` | Earlier phase. |

The belief figures exist because of a question that broke an earlier figure. A
reader asked how the rover could possibly see a dead end 4.5 m beyond the crack
with a 3 m horizon. It cannot. The original figure showed the full map and so
implied knowledge the rover never had. These figures replace it and are the
reason `LocalPlannerResult` now carries `grid`.

### 3.4 Earlier phase: disturbance, route mining, ICP

This phase predates the crevice work and is on real logged data rather than
generated worlds. It is why the project moved from replaying paths to guiding
a planner.

| file | what it does |
| --- | --- |
| `src/route_miner.py` | Mines drivable route windows out of the Freiburg Campus 2004-07-14 raw CARMEN log, scored on tortuosity and clearance, cut to equal arc length. |
| `src/repeat_disturbance_benchmark.py` | The main disturbance benchmark. Five executors x seven disturbance levels x three routes x three trials = 540 attempts. Writes `results/disturbance/trials.csv` and `summary.json`. |
| `src/closed_loop_icp.py`, `src/icp_controller_replay.py`, `src/validate_icp.py` | ICP registration (Besl and McKay 1992) against the logged scans, and its validation. |
| `src/executor_ablation.py`, `src/stress_benchmark.py`, `src/scenario_benchmark.py`, `src/complex_path_benchmark.py`, `src/closed_loop_benchmark.py` | Supporting benchmarks for the same phase. |
| `src/recorded_demo.py`, `src/nov4_visuals.py`, `src/summarize_nov4.py`, `src/summarize_disturbance.py`, `src/validate_second_route.py`, `src/stress_visuals.py` | Recording, reduction and figures. |

`data/disturbance/summary.json` carries the full result, the disturbance model
as parameters, a fairness note and a limitations note. The headline: within a
trial every method receives the same seeded pose-estimate stream, the same map,
rover, controller and goal tolerance. Completion is low for every method
(5.6 to 38.9 percent) because the repeat-time obstacle is severe. The online
obstacle-aware DMP completes most often and the waypoint methods reject most
often. Bending energy separates them by two orders of magnitude.

The reason this phase matters to the crevice work: **open-loop replay of a
recorded path does not survive a changed world.** That is why `drive_local`
exists.

### 3.5 Withdrawn code, kept for the record

| file | status |
| --- | --- |
| `src/crevice_vantage.py` | Worlds **withdrawn**. The pocket was never sealed, so both openings reached the goal and there was no dead end to find. The file now restores the 5.2 m roof and calls `check_pair` on every candidate, but no result from it is published. |
| `src/crevice_ask_study.py` | Results **withdrawn**, because they ran on the unsealed vantage worlds. Arms `greedy`, `look_once`, `look_both`, `oracle`. The code is sound and would be the natural thing to rerun on sealed worlds. |
| `src/crevice_trap_probe.py` | Diagnostic, used to confirm the soft-ground traps were actually unrecoverable. Not a published result. |
| `src/crevice_summary.py` | Reduction helper for the transfer CSVs. |

### 3.6 Tests

99 tests, all passing at `d944e10`. They are the project's memory of its own
mistakes: most of them exist because something in `WITHDRAWN.md` went wrong.

| file | tests | pins |
| --- | --- | --- |
| `tests/test_crevice_world.py` | 19 | Geometry, crossing offsets, layout signatures, the pairing invariant. |
| `tests/test_crevice_planners.py` | 18 | A*, inflation, the sense-plan-commit loop, guide cost is additive and never opens a blocked cell, drift bookkeeping. |
| `tests/test_crevice_terrain.py` | 14 | Soft ground is invisible to clearance, `OrbitalSurvey` recall and false-positive rates at native resolution, offset shifts without wrapping, `firm_route_exists`. |
| `tests/test_closed_loop_icp.py` | 12 | ICP convergence and registration error. |
| `tests/test_crevice_retrieval.py` | 9 | Paired worlds are bit-identical in sensable features, so the 50 percent ceiling is structural. `TurnaroundScoringTests` pins that a turnaround scores as a **failed** opening choice. |
| `tests/test_online_dmp.py` | 9 | Online DMP regeneration, goal convergence. |
| `tests/test_route_miner.py` | 7 | Tortuosity, equal-arc windows. |
| `tests/test_dmp.py` | 5 | Transformation system, phase, scaling. |
| `tests/test_crevice_audit.py` | 3 | The audit invariants that caught the Hoffmann bug. |
| `tests/test_navigation_metrics.py` | 3 | Metric reductions. |

The count is **99** across ten files, of which 63 are crevice-specific. The
deck said 62 until 2026-12-06, which was an undercount rather than a
since-added test, since no test file changed after 2026-12-02. Corrected in the
deck and recorded in `WITHDRAWN.md` section 5.1. Quote the number from a run of
the suite, never from an earlier document.

---

## 4. Result provenance

Every published number, where it came from, and how it was reduced. The
"verified" column is the recomputation run during consolidation.

| claim | file | arm or column | verified |
| --- | --- | --- | --- |
| convex slit needs nothing | `autonomy_probe.csv` | all rows | 300/300 reached, 300 reasons `reached the goal` |
| single-opening crack needs nothing | `transfer_v2.csv` | guided vs unguided | difference 0.000 to three places |
| main sweep, unguided picks the human's opening | `transfer_branching.csv` | `local_astar`, `side_match` | 82.9% of 234 |
| main sweep, guided | `transfer_branching.csv` | `guided_waypoints` | 100% of 234, median crossing error 0.0164 |
| human repeatability floor | demonstrations, repeat draws | pooled | 0.0129 half-lengths (0.0033 steadiest, 0.0264 least) |
| hard-layout split | `transfer_branching.csv` + layout split | cheaper opening is the dead end | 46% on 3 of 18 layouts, 93% on the other 15 |
| causality | `ablation.csv` | `arm` x `same_gap_as_human` | 123, 144, 37, 71 of 144 |
| safety under wrong guidance | `ablation.csv` | `collided` | 0 in all four arms |
| drift, crossings | `localisation_branching.csv` | sigma 0.15 | 35/72 unguided, 65/72 guided |
| drift, collisions | `localisation_branching.csv` | sigma 0.15 | 22 unguided, 3 guided |
| retrieval ceiling | `retrieval.csv` | 3 m, per pair | 0/12 for every rule but `revisit`, 12/12 for `revisit` |
| substitution curve | `retrieval.csv` | `distance_delta_vs_none_m` median | -10.87, -8.44, -6.84, -1.30 m |
| orbital map closes the gap | `terrain_ladder.csv` | `reached` | 7, 22, 13, 24, 24 of 24 -> 88% |
| keep-out unusable | `terrain_quality.csv` | `orbital_strict`, cell 0.25 m | 0/48 reached, 48/48 no plan |
| registration erosion | `terrain_offset.csv` | `orbital`, `oracle_orbital` | 15 -> 4 of 16 by 4 m, oracle 16 -> 10 at 2 m |
| storage form is irrelevant | `guide_diagnostic.csv` | sign of the three `*_gap` columns | 100/100 agree |
| DMP earns goal convergence | `dmp_positive_control.csv` | `fixed_replay` vs others | 54/90 against 90/90 |
| disturbance phase | `data/disturbance/summary.json` | per level per method | completion 5.6 to 38.9%, 540 attempts |

### Two reduction conventions that will trip you up

**`side_match` and `crossing_error` are conditioned on crossing.** A drive that
collided before reaching the crack has no crossing position, so
`crossing_error` is `nan` and `side_match` is false. Every stored-manoeuvre arm
is at 100 percent "same opening" **of the drives that reached the goal**, and
below 100 percent as a fraction of all 234. Both framings appear in the
documents. When quoting a figure, say which one.

**Medians, not means, except where stated.** The unguided planner's mean
crossing error is 0.1162 against a median of 0.0376, because the distribution
is not a spread around the right answer. It is mostly right with a tail of
drives that went through the wrong opening entirely. The mean is the wrong
summary and the gap between them is itself the finding. One row in
`docs/crevice_study.md` breaks this convention by accident, recorded in
`WITHDRAWN.md`.

**Median distance is over successes only.** An early version took the median
over all drives, which made an arm that bogged down 3 m into the drive look
like the most efficient one.

---

## 5. Data dictionary

### Transfer family (`transfer_*.csv`, `branching_transfer_synthetic.csv`)
`demo, necked, method, strength, neck_jitter, trial, configuration_distance_m,
success, reason, min_clearance_m, distance_m, feasible_m, crossing_error,
side_match, cross_track_rmse_m`

`strength` is the perturbation applied to the hazard relative to the
demonstrated one. `feasible_m` is the oracle route length, so `distance_m /
feasible_m` is the detour. `crossing_error` and `side_match` are as described
above.

### Ablation (`ablation.csv`)
`demo, trial, arm, success, collided, same_gap_as_human, crossed_at,
human_crossed_at, distance_m, feasible_m, detour`

`same_gap_as_human` is a **float** 0.0 or 1.0, not a boolean string. A naive
truthiness check that only accepts `"true"` or `"1"` will read every row as
false. This caught the consolidation pass and is worth knowing.

`crossed_at` and `human_crossed_at` are signed positions in half-lengths. Same
sign means same opening.

### Retrieval and matched gap (`retrieval.csv`, `matched_gap*.csv`)
`pair, sensor_range_m, viable_gap, arm, hint_side, retrieved_side,
match_distance, matched_demo, gate_open, first_gap, first_gap_viable,
entered_decoy, reached, collision, distance_m, min_clearance_m, reason,
distance_delta_vs_none_m`

`first_gap_viable` is the metric that matters. `reached` is 24/24 everywhere,
because a rover that takes the dead end turns around and comes back. **A
turnaround is not a success at choosing the opening** and must not be scored as
one. `tests/test_crevice_retrieval.py::TurnaroundScoringTests` pins this.

`hint_side` is the oracle input where an arm has one. `revisit` and `stale` both
carry it, which is why both are upper or lower bounds rather than methods.

### Terrain (`terrain_*.csv`)
`arm, horizon_m, cell_m, recall, false_positive, offset_m, reached, bogged,
collided, no_plan, over_budget, distance_m, reason, map_recall, map_fp, world,
patches`

`recall` and `false_positive` are the **requested** survey parameters.
`map_recall` and `map_fp` are what the realised map actually achieved, so the
two can be compared. `world` indexes the map realisation, which is generated
**once per world** and shared by every arm, so no arm can get a luckier map.
The map seed is `hash((index, survey.cell_m, survey.recall,
survey.false_positive))`, deliberately excluding `horizon` and `offset` so that
a sweep over either keeps the same underlying map.

### Localisation (`localisation*.csv`)
`demo, sigma, trial, method, crossed, arrived, collided, min_clearance_m,
pose_error_m, distance_m, crossing_error`

`crossed` is crossing the hazard safely. `arrived` is reaching the true goal.
They diverge badly at high drift and conflating them overstates the result.

### Disturbance (`data/disturbance/`)
`trials.csv` is 540 attempts. `summary.json` carries per-level per-method
completion with Wilson 95 percent intervals, median route deviation, steering
effort, bending energy and planning time, plus the disturbance model as
parameters and an explicit fairness and limitations note.

---

## 6. Conventions, invariants and gotchas

**What the simulation is.** 20 x 14 m planar world, rover radius 0.42 m, grid
0.1 m, no slip, no slope, no wheel dynamics. Every crevice figure is from this
simulation. The disturbance phase uses real logged scans but a simulated pose
error model and a simulated repeat-time obstacle. Nothing in this project is
measured field performance.

**Which arms are oracles.** `oracle`, `oracle_orbital` (perfect terrain
knowledge), `revisit` and `stale` in the retrieval study, `correct` and
`wrong_gap` in the ablation, every `hint` column. They are handed the answer by
the world generator. They bound what is achievable. They are not methods and
must never be reported as though a rover could run them. The strongest-scoring
arms in this project are all oracles, which is stated in the report's
limitations and on the deck.

**The one mechanism that is not an oracle.** `crevice_ignorance.ambiguity`
reads only the believed grid. It fires about 1.7 m before the crack, the moment
two ways on appear, **identically in both worlds of a pair**, as it must,
because the belief is identical. It cannot say which opening is viable. It can
say the question is not answerable from here. That distinction is the project's
best remaining lead: predicting *which* is information-blocked, predicting
*whether you can tell* is not.

**Soft ground must stay out of `Layout.clearance`.** The whole point of the
terrain family is a hazard no laser can report. If a future change folds
`SoftGround` into clearance, every terrain result silently becomes trivial.
`tests/test_crevice_terrain.py` guards this.

**One map realisation per world, not per arm.** Generating the map inside the
arm loop gives arms different maps and produced one of the withdrawn claims.

**`DEFAULT_RESOLUTION_M` is 0.1, not 0.2.** A hand-computed diagnostic that
assumed 0.2 measured orbital recall at 0.39 when the parameter was 0.80. The
module was right and the diagnostic was wrong. At native resolution the
realised recall is 0.798. Check the resolution before concluding a module is
broken.

**Guide cost is additive and only on passable cells.** `combine()` sums the
guide cost and any prior cost, then `passable &= ~prior_blocked`. If guidance
is ever allowed to open a blocked cell, the zero-collision safety result is
void.

**A turnaround is a failed choice.** Scoring it as a success inflates every
retrieval and matched-gap arm. Pinned by test.

**Belief figures must use the first crossing.** A rover that takes the dead end
returns south, and a figure anchored to the last scan before the *commit* frame
picks up the backtrack, showing 35 percent of the far side known when the
honest figure is 4 percent and zero roof cells.

**If a sweep's drives come out byte-identical across a swept parameter, the
sweep is vacuous.** The horizon sweep did exactly that, because the worlds had
no hard geometry for a longer sensor to discover. `open_terrain(rocks=4)` fixed
it. Always check that the swept parameter changes the drives before reading the
outcome.
