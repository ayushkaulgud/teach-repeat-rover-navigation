# TIMELINE

How the project got from "replay a taught manoeuvre" to "a stored human
manoeuvre is worth keeping only where the deciding fact is hidden from the
rover and recoverable by nobody else".

This is the detailed version, anchored to commits and dates. The shorter
narrative written for the project update is preserved unchanged at
`deliverables/how_did_we_get_here_original.md`. This file is not a replacement
for it. It adds the commit-level record, the things that were tried and
abandoned, the order in which beliefs changed, and what each change cost.

Every date below is a commit date in `experiments/disturbance-study`. Where a
whole phase landed in one day, that is because the work was done in long
sessions and committed as it finished, not because it took a day.

---

## Phase 0: the plan. 2026-09-16 to 2026-10-06

`d00317f` initial commit, `62ef80b` project structure.

The premise, as written at the start: a Mars rover meets a crevice its autonomy
cannot handle. A human teleoperates it through once. Next time it meets a
similar hazard, it should re-use the stored manoeuvre instead of waiting a sol
for a human. Dynamic Movement Primitives would be the representation, because
they generalise a trajectory to new start and goal positions by construction.

`3415993` through `3dd3f9d` on 2026-10-06 built the first project update and
the first rover simulations, and benchmarked teach-and-repeat on recorded
Freiburg data (`920ea3e`). `docs/Teach_and_Repeat_Project_Update_Oct_7_2026.pdf`
is that deliverable and is kept for the record.

**What was assumed at this point and later turned out to be wrong:** that the
representation was the research question.

---

## Phase 1: a simulated rover on real recorded routes. 2026-11-04

`055638f` implemented the spatially scaled DMP and the objective benchmarks.
`5877f65`, `5772b5f`, `b662c36` added the recorded-route results, the November
timeline figures and real-scan ICP poses fed to the replay controller.
`1672e58`, `706dd6c`, `4f10f54`, `43228e4` added a configurable scenario
benchmark, a 100-trial obstacle-near route benchmark, and the stress results.
`e2d0a04` and `29b4137` added the first unit tests and fixed clearance
reporting on rejected paths.

The setup: routes mined from the Freiburg Campus 2004-07-14 raw CARMEN log,
ICP registration (Besl and McKay 1992) against the logged scans, a simulated
rover replaying the taught route.

Everything in `results/nov4/` and `results/recorded/` comes from this phase. It
is an **unscaled prototype** and its numbers are not comparable to anything
published later. Both directories are deliberately excluded from `data/` here
for that reason.

**First real finding, and it set the direction of everything after:** replaying
a recorded path open-loop does not survive a world that has changed. It is not
a tuning problem. The path is a commitment made in the past.

---

## Phase 2: making life hard on purpose, and leaving Freiburg. 2026-11-29

`dc40858` added route mining and the repeat-time disturbance study. `62ea835`
pinned the online DMP executor behaviour with regression tests before relying
on it, which was the first time the project tested a component before trusting
a result from it.

Then the study itself: `a3c8fdc` documented the design and its known
limitations, `adba731` added a plain-table summary, `961d4a1` measured what
each online-DMP executor design cost, `24baa24` added the sweep results and the
headline figure, `b5bc9a2` the route-mining and executor-attempt figures.

In parallel the ICP work was tightened: `64426d2` moved scan registration
**inside** the drive instead of replaying it offline, which is the honest
version. `a831151` documented the closed-loop study. `04e225e` and `64c9014`
made the sweep crash-safe and checkpointed every batch, after a long run was
lost. `58fd975` measured registration error instead of assuming it. `229e612`
merged the better half of each route miner and disturbance benchmark.

Two re-runs mattered. `9ceb738` re-ran the disturbance study on the merged
code, which is why `data/disturbance/` is valid against the current code.
`cefa1e7` re-ran closed-loop ICP and found that **the bimodality in the earlier
results was mostly a route-selection artefact**, not a property of ICP. That is
the first instance of the pattern that recurs through the whole project: a
striking result turned out to be a property of how the experiment was set up.

`cb668db` re-ran the executor ablation, refreshed the figures, and stopped
Freiburg work.

### Why Freiburg was left

The disturbance results are in `data/disturbance/summary.json`. 540 attempts,
five executors, seven disturbance levels, three routes. Completion is low for
everything: 16.7 percent for direct waypoints, 11.1 for local A*, 27.8 for the
online DMP, 38.9 for the obstacle-aware online DMP, on the undisturbed level.
Bending energy separates the methods by two orders of magnitude.

The reason to stop was not that the numbers were bad. It was that **the
environment could not pose the question the project was about**. A campus log
has no hazard where a human's judgment is the only thing that gets you
through. Everything is either drivable or not. The methods were being separated
on smoothness and on how they handled a simulated pose error, which is a
control question, not a teach-and-repeat question.

---

## Phase 3: the crevice world, and five hypotheses. 2026-11-29

`4f300e9` added a 2D crevice demonstration recorder, so a human could draw a
crossing with a mouse and have it stored as a `Demonstration`. `105a8a6` fixed
the recorder extending a finished drag on every mouse move. `6deb33a` fixed the
crossing metric to record which **end** of the crevice the path rounded rather
than which side of its axis, which is the metric every later crossing figure
depends on.

Then five hypotheses were tested in order. Each has its commit and its verdict.

### Hypothesis 1: local autonomy gets stuck on a crack

**Commits:** `0b55a65`, `6f6ec29`.

**Verdict: false, and the world had to be fixed before it could even be
tested.** `0b55a65`'s message says it: "Measure whether local autonomy ever
fails on these layouts, and fix the world so it can". The first crevice world
was crossable by a local planner every time. The probe that settled it is
`crevice_autonomy_probe.py`, archived as `data/crevice/autonomy_probe.csv`:
**300 of 300 reached the goal**, every single `reason` the string
`reached the goal`.

A convex hazard needs no demonstration. This is the first of the two negatives
and it is what makes the eventual positive result credible.

### Hypothesis 2: make a crack you cannot walk around

**Commits:** `08d0568` made the hazard a radio choice and gave the layout
generator real randomness.

**Verdict: achievable, and it changes nothing on its own.** A crack long enough
to force a crossing produces a single-neck hazard. `data/crevice/transfer_v2.csv`
(2214 rows, 246 layouts, four perturbation strengths) is that family. Guidance
changes the outcome by **0.000 to three decimal places**. There is no decision
to make, so there is nothing for a demonstration to carry. Second negative.

### Hypothesis 3: replaying the saved path should beat planning fresh

**Commits:** `b6c04fa`, whose message is the pivot: "Let the stored manoeuvre
guide a planner that can see, instead of replaying it blind".

**Verdict: false, and its failure is the project's method.** Blind replay
collides. In the main sweep, `raw_waypoints` reaches the goal on 74.4 percent
of drives and `anchored_waypoints` on 31.2, with collisions on 25.6 and 52.6
percent. The terrain has moved out from under the stored path.

The fix was not a better replay. It was to stop replaying. The stored path
became an additive cost on cells a live planner had already judged passable,
which is the `guide_cost` mechanism and the reason the project has a safety
result at all. A guide can rerank candidate routes. It cannot open a blocked
cell.

### Hypothesis 4: how the path is stored should matter

**Commits:** `adbf8cf` ("The frame null was an insensitive test, and a positive
control says so"), `1692fc6` (retract the frame hypothesis).

**Verdict: false, twice over, and the second time was the honest one.**

The first measurement found the three guided arms indistinguishable and the
project nearly reported that as a finding about representations. `adbf8cf`
stopped it, on the grounds that **a null result from an insensitive test is not
a finding**. The test was insensitive for an arithmetic reason: every guided arm
rolls its stored form out to a polyline once, before the drive, and hands that
frozen curve to the planner as a distance-based cost. The DMP's state is
consulted at generation time and discarded. So the three arms differ only in the
shape of a curve, and the planner only sees distance to that curve.

`data/crevice/guide_diagnostic.csv` measures it directly on 100 perturbed
layouts. All three forms cross at the **same opening on 100 of 100**, while the
curves themselves sit 0.16 to 0.34 m apart on average in a cost field whose
falloff is 1.5 m. Total turning differs by a factor of four (1506, 353 and 767
degrees), because plain points carry the raw mouse jitter and a DMP smooths it,
and a distance-keyed cost field cannot see that difference at all.

So the honest claim is narrower than the null: **at the level of decision this
task requires, which opening, all three forms carry the same information.**

Then `dmp_positive_control.py` asked the question the null could not: is there
anything the DMP does that a list of points cannot? `data/crevice/dmp_positive_control.csv`:
`fixed_replay` reaches 54 of 90, `reanchored_replay` and `online_dmp` 90 of 90.
A moved goal breaks fixed replay completely and the DMP absorbs it to within a
centimetre. **The implementation is sound and its dynamics do something
measurable, and the crevice task does not require any of it.**

### Hypothesis 5: a crack with two openings, one of which is a trap

**Commits:** `735207e` ("Add branching fissures, the first hazard on which a
demonstration can say anything"), `9e475be`, `14e60f8`, `7c505a6`, `8cb6294`.

**Verdict: true, and this is the project's one positive hazard family.** A
branching fissure has two openings and one of them is a pocketed dead end,
about 4.5 m beyond the barrier, outside every sensing horizon tested. The
deciding fact is hidden.

`7c505a6` is worth noting on its own: "Measure the pocket rate on sixty layouts
instead of ten". The first estimate came from ten layouts and was not stable.

---

## Phase 4: the main result, and proving it is causal. 2026-11-29 to 11-30

### The sensor objection, answered first

`25a7da1`, `62a9d67`, `b696e42`. The obvious objection to the whole project is
"buy a better LiDAR". The same 60 layouts at three horizons, archived as
`data/crevice/branching.csv`: the pocket-taking rate is 50, 60 and 46 percent
at 3, 5 and 8 m, intervals overlapping. **Seeing further does not stop the
planner choosing wrong.** What falls is the price of being wrong, p90 detour
2.33x to 1.45x, because the rover discovers its mistake sooner.

That told the project what kind of error it was studying. Taking the pocket is a
**decision error, not a perception error**. What the rover needs at the moment
it commits is not more range. It is the knowledge that this opening leads
nowhere, and that knowledge is not in the scan from where it stands at any
range.

### Separating the two things that could move

`8e3c955`, `5318e22`. Moving the start and moving the hazard had been varied
together. Separated, a displaced start is not the hard part:
`data/crevice/displaced_starts.csv`, 1315 rows.

### Pose uncertainty

`ea09823`, `1692fc6`. `data/crevice/localisation_branching.csv`. At the largest
drift tested, 72 drives per method: unguided crosses safely 35 of 72 with 22
collisions, guided 65 of 72 with 3. **The only regime in the project where a
demonstration prevents a loss rather than an inefficiency.** The mechanism is
that recovering from a wrong opening is a long drive along the crack face with
the position estimate decaying the whole way, and guidance avoids needing the
recovery. Stated carefully, because at that drift level no arm reliably arrives
at the true goal.

### The main sweep

`91b96db` added the branching demonstrations and, importantly, **a human
repeatability floor**: drawn two or three times on the same layout, a person's
crossing point varies by 0.0129 half-lengths pooled. Every crossing error after
this is read against that number, because an absolute crossing error means
nothing without knowing how close two runs of the same person are.

`d257a43`: "The result on real demonstrations: the planner takes the wrong gap
9% of the time". `data/crevice/transfer_branching.csv`, 2106 rows, nine methods
x 234 perturbed layouts. Local A* takes the human's opening on 82.9 percent of
drives and every arm holding the demonstration on 100 percent of the drives
that reach the goal. Guided arms cross at 1.27x the human floor, the unguided
planner at 2.91x.

### The ablation, which turned correlation into cause

`25f22a8` ("Add the wrong-demonstration ablation, and fix the gap-match metric
it exposed") and `6771f1c` ("Ablation result: inverting the demonstration
inverts the behaviour").

`data/crevice/ablation.csv`, 144 drives per arm. None 123/144, correct 144/144,
inverted **37/144**, from an unrelated layout 71/144. Zero collisions in all
four arms including the deliberately inverted one, median detour 1.97x when
inverted.

This is the single most important experiment in the project. It establishes
that the guide supplies the decision, and that the cost of a wrong decision is
distance rather than damage, measured rather than argued. The fourth row is the
one that matters for deployment: retrieving the wrong stored manoeuvre is far
likelier than storing a bad one and costs nearly as much.

Note that this commit also **fixed the metric it exposed**. An ablation that
inverts the input and sees no change in the output is either a null result or a
broken metric, and it was the metric.

### Reconciling three numbers that looked contradictory

`f9236ba` ("Reconcile the three rates, and retract the 50 percent as a general
figure") and `1b6e301` ("Record why the unguided planner sits at 83 percent
rather than 50").

Three different unguided rates had been measured in three places: about 50
percent, 83 percent, and 93 percent. They are all correct and they measure
different things. A planner with nothing stored ought to be guessing at 50
percent. It is not guessing. It takes whichever opening lies nearer the
straight line from start to goal, deterministically, because unknown is assumed
free. That is right most of the time **for a reason external to the planner**:
the human could see the whole layout and picked a sensible route, and a sensible
route is usually a short one, so the human's opening and the cheaper-looking
opening coincide on most layouts.

Splitting the eighteen layouts on which opening looks cheaper separates the
cases completely. Where the cheaper-looking opening is the human's, 15 layouts,
the planner is at 93 percent. Where the trap sits behind the attractive
opening, 3 layouts, it is at **46 percent**, the coin flip it should always have
been.

**So the headline comparison is 46 against 100 on the layouts where the question
is hard, not 83 against 100.** The demonstration's value is concentrated
entirely in that minority and is near zero outside it. This is withdrawn claim
1.2 in `WITHDRAWN.md` and it was retracted by the project itself.

The uncomfortable corollary, which the report states: the rate at which a
generator places the pocket behind the cheaper-looking opening **is** the
benefit being reported. Any future version of this benchmark has to state that
rate explicitly.

### The Hoffmann withdrawal

`279bdcc` ("Correct crevice obstacle geometry and add matched gap experiment"),
`fc7df8f`, `4585f27` ("Withdraw the coupling-is-harmful claim and regenerate
what it touched").

The project had reported that the Hoffmann et al. (2009) velocity-dependent
obstacle coupling broke the task, reaching the goal on 50 of 234 drives. It
reaches 224 of 234. `Layout.obstacle_points()` had been sampling each crack as
an unbroken rectangle, which painted phantom walls straight across the openings
and omitted the side faces at their edges. The analytical signed-distance field
was correct throughout, so the collision checker, A* and every guided arm were
unaffected. The point cloud had exactly one consumer and it was the coupling
term.

What was caught, and how: the failure mode was too clean. A method that
collides at the lip of every opening is not generalising badly, it is being
lied to.

`4585f27` regenerated everything the claim had touched, which is why
`data/crevice/transfer_branching_corrected_hoffmann.csv` and
`transfer_singleneck_corrected_hoffmann.csv` exist as separate single-method
files rather than as a rerun of the whole sweep.

`data/crevice/transfer_branching_geometry_stress.csv` then measured the
coupling where it should earn its keep, on perturbed layouts where the geometry
has moved out from under the stored path: 133 of 160 configurations against 84
uncoupled, with 50 configurations only coupling completed and 1 only the
uncoupled arm. Two reasons it stays out of the contribution anyway. The
coupling is reactive repulsion from geometry already sensed, so it never decides
which opening to enter, and both sweeps hand it the complete ground-truth
obstacle cloud rather than anything a rover could sense at a novel hazard.

`2a7788f` documented the crevice results and the Mars benchmark limits.

---

## Phase 5: making the rover retrieve the manoeuvre itself. 2026-11-30

`7b79cd8` ("Make the rover retrieve the manoeuvre instead of being told which
one applies"), `b97432d`, `08081b4` (a mid-flight checkpoint at 5 of 12 pairs),
`3602f45` ("Retrieval by similarity is worth nothing here, and it cannot be
otherwise").

This is the phase where the project found its boundary rather than its result.

Every guided arm up to here had received a manoeuvre chosen with knowledge of
which opening was viable. That measures what the information is worth. It does
not measure teach-and-repeat, because nobody on Mars is standing by to say
which stored manoeuvre applies.

**The construction.** Paired worlds. The two worlds in a pair share the start,
the goal, the barrier, both openings and the divider, and differ only in which
side carries the pocket roof 4.5 m beyond the barrier. Both openings are the
same width, because a width difference would be an observable cue to viability.
Each pair passes an independent footprint-inflated connectivity check for
exactly one viable opening per world. The demonstrations were drawn on different
layouts, so the worlds are held out with respect to the library.

**The result**, `data/crevice/retrieval.csv`, at 3 m sensing, 24 drives per arm:
`none` 12/24, `retrieved` 12/24, `gated` 12/24, `revisit` 24/24, `stale` 0/24.
Per pair, getting **both** worlds right: 0 of 12 for every rule but `revisit`,
which is 12 of 12.

**50 percent is a provable ceiling, not a measurement.** Paired worlds are
bit-identical in every feature the rover can sense, so any retrieval rule
answers the same in both, so it is right in one and wrong in the other. Only
identity of place can answer differently in two worlds that look the same. No
amount of feature engineering would have helped. This closes a route rather
than failing to find one, which is why it is the sharpest intellectual result in
the project.

`tests/test_crevice_retrieval.py` asserts the pair construction, so the ceiling
is pinned by a test rather than by prose.

The same CSV gave the substitution curve, which answers the better-LiDAR
objection with a number instead of an argument: `revisit` is worth 10.87 m of
driving at 2 m of sensing and 1.30 m at 6 m. Stored knowledge and sensing range
are substitutes at a measurable rate. And the same curve bounds the damage,
because sensing is what lets the planner override a wrong hint: `stale` takes
the viable opening on 0 of 24 drives below 6 m and 11 of 24 at 6 m, meaning the
planner never overrode bad guidance until the sensor could see the dead end for
itself.

### Two scoring errors caught in this phase

`9a43901` ("Pin that a turnaround scores as a failed gap choice"). `reached` is
24 of 24 in every arm of the retrieval study, because a rover that takes the
dead end turns around and comes back. Counting that as a success at choosing
the opening inflated every arm. This was caught by a direct challenge to the
metric, verified three ways, and pinned by
`tests/test_crevice_retrieval.py::TurnaroundScoringTests`.

The oracle labelling. An arm named `revisit` was reading
`hint = float(viable)` straight from the world generator. The name implied place
recognition and there was none. Renamed and documented, and every oracle arm is
now listed explicitly in `ROADMAP.md`.

---

## Phase 6: drawing what the rover knows. 2026-11-30

`6175498` ("Draw what the rover knows, not what is there").

A reader asked how the rover could possibly see a dead end 4.5 m beyond the
crack with a 3 m horizon. It cannot. The figures up to this point drew the full
map and so implied knowledge the rover never had, which undercut the project's
own central claim in its own illustrations.

`crevice_belief_visuals.py` replaced them. It draws the believed occupancy grid
with `UNKNOWN` fogged, which required `LocalPlannerResult` to start carrying the
final `grid`. `pick_world(seed)` selects, by measurement rather than by eye, a
world in which the unguided arm actually takes the dead end, so the figure is
not cherry-picked by hand. Outputs: `figures/crevice/slide_belief_paths.png`,
`slide_belief_horizons.png`, `crevice_belief.gif`.

Two bugs in this work, both in `WITHDRAWN.md` section 4. The belief snapshot was
anchored to the last scan before the **commit** frame, and a rover that takes
the dead end returns south, so the figure picked up the backtrack and showed
35 percent of the far side known. Anchored to the first crossing instead, it is
4 percent and zero roof cells. And the GIF reported 31.9 m for a drive the
figure reported as 33.2, because it built its polyline scan-to-scan and cut
corners. Fixed with `walk()`.

---

## Phase 7: ground you cannot see. 2026-12-02

This phase came from a direct question: what hazards can a human demonstrator
see that a LiDAR cannot? Soft ground. Dust-filled hollows. Terrain a rover bogs
down in and never leaves. A geometric sensor reports them as flat and drivable.

`d4b8543` gave the local planner a terrain prior and a trap check, as four inert
hooks on `drive_local` (`prior_cost`, `prior_blocked`, `trap`, `stop_when`), so
nothing existing changed behaviour. `11f6c54` added `SoftGround`, deliberately
kept **out** of `Layout.clearance` so no laser can see it, and `OrbitalSurvey`,
an orbital hazard map wrong the four ways real ones are: coarse ground sample
distance, missed hazards, false alarms, registration error.

`0db98eb` ran the information ladder. `4031981` is a mid-flight checkpoint at 3
of 24 worlds, because the run was long enough to be worth crash-proofing.

`2ce76c1` fixed two things at once, both of which had produced wrong results.
**Rock was put into the terrain worlds**, because the horizon sweep had been
vacuous: with no hard geometry a longer sensor had nothing to discover and the
drives came out byte-identical at 3, 4 and 6 m. And **the map stopped being
reseeded per sweep point**, because regenerating it at each offset mixed
registration error with map-to-map variance and had produced the withdrawn
claim that a misregistered map is worse than no map. The map seed became
`hash((index, cell_m, recall, false_positive))`, deliberately excluding horizon
and offset.

`8d2706d` recorded the result, and its commit message is the honest one: **"An
orbital map closes 88% of the gap, which argues against our own thesis"**.

`data/crevice/terrain_ladder.csv`, 24 worlds: blind 7/24, orbital-as-cost
22/24, orbital-as-keepout 13/24, oracle 24/24. The soft-cost map closes
(22-7)/(24-7) = 88 percent of the gap to perfect knowledge. Where an orbital
map exists and is registered, the engineering answer is to upload the map, not
to call an operator.

This is also what made every comparison in the project fair. Giving plain A*
the same orbital map the human was looking at turns "human beats planner" into
"judgment beats judgment" rather than "more information beats less".

Three sweeps followed, all in `data/crevice/`:

**`terrain_quality.csv`, the most surprising result in the project.** No cell
size makes a keep-out map work. At 0.25 m cells the keep-out arm reached the
goal on **0 of 48** drives and found no plan on 48 of 48, because a 5 percent
false-positive rate scatters hundreds of flags, each inflated by the rover
footprint, and the world becomes impassable. At 2 m cells the flags stop
resolving the traps and the rover bogs down on 21 of 48. The soft-cost arm never
fails this way at any setting tested. A cost is a preference. A keep-out is a
claim.

**`terrain_offset.csv`.** The map erodes to the blind arm's level by 4 m of
registration error and never below, which retracted a claim. What survives is
worse news: 2 m of offset drops `oracle_orbital` from 16/16 to 10/16, so a
misregistered prior corrupts otherwise correct guidance. An unregistered map is
the dangerous case, not the useless one.

**`terrain_horizon.csv`.** Blind reaches 4, 4, 6, 6 of 16 at 2, 3, 4 and 6 m. A
longer sensor barely helps against a hazard that is not a shape.

---

## Phase 8: the vantage worlds, and the one thing that needs no oracle. 2026-12-02

`a73d215`, whose message already says it: **"Build the vantage worlds and the
ignorance detector; the worlds do not hold up"**. Then `d944e10`, "Withdraw the
vantage worlds and the depth sweep: the pocket was never sealed".

### The vantage worlds, withdrawn

The idea was the project's best remaining shot at a non-oracle mechanism with a
measured benefit: a rover that drives to a vantage point and looks before
committing should beat one that does not. `crevice_vantage.py` built the worlds
and `crevice_ask_study.py` the arms (`greedy`, `look_once`, `look_both`,
`oracle`).

The worlds were never sealed. The pocket roof had been shortened from a 5.2 m
half-length to 2.1 m, which left both openings leading to the goal. There was no
dead end to find. `reached goal` came out 24 of 24 in **every arm including the
blind one**, which is the giveaway and is the kind of result that should stop a
project rather than be written up.

The part worth remembering: `check_pair`, the function that verifies exactly one
opening is viable, already existed. It had simply never been called on the
vantage candidates. The code to catch this was written, present and unused.
Both files now call it. Neither produces a published number.

### The ignorance detector, which survives

`crevice_ignorance.py`. `ambiguity(grid, goal_cell, min_hidden_m2=2.0,
min_ways=2)` reads **only the believed occupancy grid** and answers whether the
rover is at a decision it cannot resolve from where it stands: two ways on,
nothing sensed through either, and enough hidden area behind each to hide
something that ends the mission.

This is the distinction the whole project had been missing. Predicting **which**
opening is viable is information-blocked, because the belief is identical in both
worlds of a pair and no rule can separate them. Predicting **whether the question
is answerable from here** is not blocked, because it is a property of the rover's
own map.

The detector fires about 1.7 m before the crack, the moment two ways on appear,
**identically in both worlds of a pair**, as it must. It cannot say which
opening is viable. It can say the question is not answerable from here. That is
exactly what a rover needs in order to decide to ask.

Every other arm in this project that scores perfectly is handed the answer by
the world generator. This is the only piece that would run on a real rover as
written, and it is the thing to build on next.

---

## Phase 9: consolidation. 2026-12-03 to 2026-12-06

The report, the deck and this archive. No new experiments.

The deck is 16 slides and its order is deliberate: the scenario, then what a
stored manoeuvre mechanically does, then the two negatives before the positive,
then causality, then the boundary, then the two results that argue against the
project's own thesis, then the withdrawals, then the rule. The withdrawals slide
is near the end and is not rushed, because in a research setting it buys more
credibility than any of the positive results.

Checks run at consolidation, 2026-12-06:

- Full test suite re-run on a fresh container after reinstalling pybullet:
  **99 passed**. The deck said 62, which was an undercount. Corrected in the
  deck, and recorded with its check in `WITHDRAWN.md` section 5.1.
- Every headline number recomputed from the archived CSVs rather than copied
  from the report. All matched except three documentation slips: an undercounted
  test total, a mean sitting in a column of medians, and a section heading still
  asserting a claim its own body retracts. All three were corrected on
  2026-12-06 in the published report, the published deck and every archived
  copy, and each is recorded with the check that found it in `WITHDRAWN.md`
  section 5.
- Every CSV checked for currency against the current code by last-commit date.
  All crevice CSVs are 2026-11-29 to 12-02 on ancestors of `d944e10`, and
  `results/disturbance/` was regenerated on 11-29 after the merge.
- Historical and withdrawn data deliberately excluded, listed in
  `WITHDRAWN.md` section 3.

---

## Appendix A: every hypothesis, with its verdict

| # | hypothesis | verdict | evidence |
| --- | --- | --- | --- |
| 0 | The representation is the research question | **false** | `guide_diagnostic.csv`, 100/100 agreement across three forms |
| 1 | Local autonomy gets stuck on a crack | **false** | `autonomy_probe.csv`, 300/300 |
| 2 | A crack you cannot walk around is enough | **false** | `transfer_v2.csv`, guidance worth 0.000 |
| 3 | Replaying the saved path beats planning fresh | **false** | `transfer_branching.csv`, blind replay collides on 26 to 53% |
| 4 | How the path is stored matters | **false** | `guide_diagnostic.csv`, and `dmp_positive_control.csv` for what the DMP does earn |
| 5 | A branching fissure with a hidden dead end needs a demonstration | **true** | `transfer_branching.csv`, `ablation.csv` |
| 6 | A better sensor makes this moot | **false, with a caveat** | `branching.csv` flat across horizon, but `retrieval.csv` shows the benefit decaying 10.87 m to 1.30 m |
| 7 | The demonstration is causing the choice | **true** | `ablation.csv`, inverted drops 100% to 26% |
| 8 | Guidance matters more as localisation fails | **true** | `localisation_branching.csv`, 22 collisions against 3 |
| 9 | A manoeuvre can be retrieved by similarity | **false, provably** | `retrieval.csv`, 0/12 pairs for every similarity rule |
| 10 | Hoffmann coupling breaks the task | **false, our own bug** | `transfer_branching_corrected_hoffmann.csv`, 224/234 |
| 11 | An orbital map cannot substitute for a human | **false** | `terrain_ladder.csv`, 88% of the gap closed |
| 12 | A keep-out map is the safe way to use a prior | **false at every resolution** | `terrain_quality.csv`, 0/48 at 0.25 m cells |
| 13 | A misregistered map is worse than no map | **false** | `terrain_offset.csv`, decays to the blind level, never below |
| 14 | Going to look beats not looking | **untested** | vantage worlds withdrawn, never sealed |
| 15 | A rover can know it needs help without knowing what it will be told | **true** | `crevice_ignorance.py`, reads only the belief grid |

## Appendix B: how the question changed, four times

1. **"Do DMPs let a rover generalise a taught manoeuvre?"** Answered by
   hypothesis 4: the machinery is interchangeable with a list of points for
   anything this task requires.
2. **"Does a stored manoeuvre help a rover cross a hazard?"** Answered by
   hypotheses 1 and 2: on two of three hazard families there is nothing to
   help with.
3. **"When is a stored manoeuvre worth keeping?"** Answered by hypotheses 5,
   7, 8 and 9: only where the deciding fact is hidden from the rover, and only
   by identity of place rather than resemblance.
4. **"When is a human worth calling at all?"** Answered by hypotheses 11 to 13
   and by the ignorance detector: let autonomy run when a wrong guess costs
   distance, call a human when a wrong guess cannot be undone, give autonomy a
   cost surface and never a keep-out map, and let the rover say when it cannot
   tell.

The narrowing is the contribution. The final claim is one sentence: **a stored
human manoeuvre is worth keeping only where the deciding fact is hidden from the
rover and recoverable by nobody else.**

## Appendix C: things tried that did not make it in

| what | why not |
| --- | --- |
| Freiburg campus log as the testbed | Cannot pose the question. Nothing there needs human judgment to get through. |
| Open-loop replay of a recorded path | Collides when the world has changed. Became the motivation for guiding a planner instead. |
| A crevice-frame DMP as the "right" representation | Indistinguishable from plain points at the level of decision the task requires. |
| Retrieval by similarity, and a confidence-gated version of it | Provably capped at 50 percent on paired worlds. |
| Keep-out maps from an orbital prior | Unusable at every resolution tested. |
| The vantage worlds and the ask study | Worlds were never sealed. Code is ready, results withdrawn. |
| `depth_sweep.csv` | Produced on the unsealed vantage worlds. Deleted at `d944e10`. |
| `results/nov4/`, `results/recorded/` | Unscaled prototype, not comparable to anything published. |
