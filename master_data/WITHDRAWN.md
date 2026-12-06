# WITHDRAWN

Claims this project made to itself and then retracted, data deliberately
excluded, and every mistake found along the way with the thing to check so it
does not recur.

Read this before trusting any figure that is not in `data/`. A project that
never retracts anything is not being checked.

Consolidated 2026-12-06 against commit `d944e10`.

---

## 1. Retracted claims

Each of these was believed, written down, and in two cases nearly presented.
Each is false. The correction is the published figure.

### 1.1 "Hoffmann coupling breaks this task, failing 79 percent of drives"

**Claimed:** the velocity-dependent obstacle coupling of Hoffmann et al. (2009)
reached the goal on only 50 of 234 drives, so reactive repulsion is harmful on
a hazard with a choice.

**Actual:** 224 of 234. Verified in
`data/crevice/transfer_branching_corrected_hoffmann.csv`: 234 rows, 224
reached, 224 same opening, 10 collisions, median crossing error 0.0183.

**Cause:** our own bug, in the code that described obstacles to the coupling,
not in the coupling. `obstacle_points()` sampled the crevice boundary in a way
that drew 72 phantom points straight across the openings. The coupling was
being told the gaps were walls and was faithfully avoiding them.

**How it was caught:** the failure mode was too clean. A method that fails by
colliding at the lip of every opening is not a method that generalises badly,
it is a method being lied to. Reconstructing the old sampler and plotting its
points showed the phantom wall.

**Check to prevent it:** before concluding a method is bad, plot what the
method was actually given. `tests/test_crevice_audit.py` pins the obstacle
sampler's invariants.

### 1.2 "The planner already gets it right 85 percent of the time unaided"

**Claimed:** `local_astar` takes the human's opening on 83 to 85 percent of
drives, so the demonstration is worth about 15 points and the whole premise is
marginal.

**Actual:** 82.9 percent is correct **as an average over layouts**, and it is
the wrong average. Splitting the eighteen layouts on which opening looks
cheaper separates the cases completely: where the cheaper-looking opening is
the human's (15 layouts) the planner is at 93 percent, and where the trap sits
behind the attractive opening (3 layouts) it is at **46 percent**, the coin flip
it should always have been.

The headline comparison is **46 percent against 100 percent on the layouts
where the question is hard**, not 83 against 100.

**Cause:** pooling over layouts that never posed the question. The planner does
not detect pockets. It takes whichever opening lies nearer the straight line
from start to goal, deterministically, because unknown is assumed free. That is
right most of the time here only because the human could see the whole layout
and a sensible route is usually a short one, so the two coincide.

**The deeper consequence, and it undercuts the benchmark itself:** the rate at
which a generator places the pocket behind the cheaper-looking opening *is* the
benefit being reported. A generator that does it more often produces a higher
apparent benefit. Any future version of this benchmark has to state that rate
explicitly, or it is reporting a property of its own generator.

**Check to prevent it:** before reporting a success rate, report how many trials
actually posed the question the method is supposed to answer.

### 1.3 "A misregistered orbital map is worse than no map at all"

**Claimed:** past about 2 m of registration error the orbital map drops
`reached` below the blind arm, so a bad prior is actively worse than ignorance.

**Actual:** it decays to the blind arm's level and stops. Verified in
`data/crevice/terrain_offset.csv`: `orbital` reached 15, 12, 7, 8 and 4 of 16
at offsets 0, 1, 2, 3 and 4 m, against `blind` at a flat 4 of 16. The map
becomes worthless. It does not become harmful.

**Cause:** the sweep regenerated the map at each offset instead of shifting one
map. Each offset therefore got a differently realised map, and the comparison
mixed registration error with map-to-map variance.

**Fix:** one realisation per world, shifted. The map seed is
`hash((index, survey.cell_m, survey.recall, survey.false_positive))`, which
deliberately excludes `offset` and `horizon` so a sweep over either keeps the
same underlying map.

**What survives, and it is the more useful claim:** a misregistered map
corrupts guidance that is otherwise correct. At 2 m of offset `oracle_orbital`
drops from 16/16 to 10/16. An unregistered map is the dangerous case, not the
useless one.

**Check to prevent it:** when sweeping a parameter, confirm that only that
parameter changed between points. Hash the inputs if necessary.

### 1.4 "A stored manoeuvre keeps its value as the sensor grows"

**Claimed:** the benefit of a demonstration is flat across sensing horizon, so
better hardware does not make the approach moot.

**Actual:** the claim holds but weakly, and the first test of it was vacuous.
`data/crevice/retrieval.csv` gives the honest version: a demonstration is worth
10.87 m of driving at 2 m of sensing and 1.30 m at 6 m. It decays by a factor
of eight.

**Cause:** the first horizon sweep ran on worlds with no hard geometry, so a
longer sensor had nothing to discover. The drives came out **byte-identical** at
3, 4 and 6 m. A sweep whose outputs do not change is not evidence of
insensitivity, it is evidence of a broken sweep.

**Fix:** `open_terrain` rebuilt with `rocks=4` so there is something for a
longer sensor to find.

**Check to prevent it:** diff the per-drive outputs across adjacent sweep
points before reading the aggregate. If they are identical, the sweep is
vacuous.

---

## 2. Withdrawn experiment: the vantage worlds

**What it was meant to show:** that a rover which drives to a vantage point and
looks before committing beats one that does not, which would have given the
project a non-oracle mechanism with a measurable benefit.

**Why it is withdrawn:** the worlds were never sealed. The pocket's roof had
been shortened from a 5.2 m half-length to 2.1 m at some point, which left both
openings leading to the goal. There was no dead end. `reached goal` came out
24/24 in **every arm including the blind one**, which is the giveaway.

**The part that is worth remembering:** `check_pair`, the function that verifies
exactly one opening is viable, already existed. It had simply never been called
on the vantage candidates. The code to catch this was written, present, and
unused.

**Current state:** `src/crevice_vantage.py` restores the 5.2 m roof and now
calls `check_pair` on every candidate. `src/crevice_ask_study.py` (arms
`greedy`, `look_once`, `look_both`, `oracle`) is sound code with withdrawn
results, because it ran on the unsealed worlds. Neither produces a published
number. Rerunning the ask study on sealed worlds is the single most promising
unfinished experiment in the project.

**Check to prevent it:** run the validity check on every generated world, not
on a sample, and treat a uniform result across a baseline and a method as a
construction failure until proven otherwise.

**Final validation follow-up:** the sealed-world check is documented in
[`docs/crevice_ask_validation.md`](../docs/crevice_ask_validation.md). The new
CSV is a separate generated simulation with corrected inspection logic. The
original unsealed experiments remain withdrawn.

---

## 3. Data deliberately excluded from `data/`

| excluded | why |
| --- | --- |
| `results/nov4/` | The repo's own README labels this an unscaled prototype, kept for history. Its numbers are not comparable to anything published. |
| `results/recorded/` | Same, the early recorded-demo prototype. |
| `depth_sweep.csv` | Deleted at `d944e10`. It was produced on the unsealed vantage worlds. |
| vantage and ask-study outputs | Section 2. |
| `results/crevice/ask.csv` | Produced on the unsealed worlds. |

Everything in `data/` was checked at consolidation for currency: every crevice
CSV was last written between 2026-11-29 and 2026-12-02 on code that is an
ancestor of `d944e10`, and `results/disturbance/` was regenerated on
2026-11-29 after the merge, so it is valid against the current code.

---

## 4. Mistakes found and fixed before they became claims

These never reached a document, but each one produced a figure or a number that
looked plausible and was wrong.

### 4.1 The belief figure showed the backtrack

The belief snapshot was anchored to the last scan before the **commit** frame.
A rover that takes the dead end drives in, turns around and comes back south,
and that return pass is a later scan, so the figure showed the rover knowing 35
percent of the far side of the crack and several roof cells. It looked like the
rover could see the pocket, which was exactly the thing being argued against.

Fixed to the last scan before the **first** crossing. The honest figure is 4
percent of the far side and zero roof cells.

**Check:** when snapshotting belief, define the anchor in terms of the event
being illustrated, and verify the snapshot against an independent count (roof
cells known should be zero).

### 4.2 The GIF and the figure disagreed on distance

The GIF reported 31.9 m for a drive the figure reported as 33.2 m. The GIF was
building its polyline scan-to-scan, which cuts corners between commits.

Fixed with `walk()`, mapping scans to path indices so the polyline follows the
driven path.

**Check:** any two renderings of the same drive must report the same length.

### 4.3 "Measured orbital recall is 0.39 when the parameter is 0.80"

This looked like a broken survey model. **The diagnostic was wrong, not the
model.** The hand-computed check coarsened at block = 1 while the module used
block = 2, because `DEFAULT_RESOLUTION_M` is 0.1 and the diagnostic assumed 0.2.
At native resolution the realised recall is 0.798 against a requested 0.80.

**Check:** before concluding a module is broken, confirm the diagnostic's
assumptions against the module's constants. This is why `map_recall` and
`map_fp` are now written into every terrain row beside the requested `recall`
and `false_positive`, so the realised and requested values can always be
compared without a separate script.

### 4.4 Median distance over all drives

An arm that bogged down 3 m into the drive came out as the most efficient one,
because its short failed drives dragged the median down.

Fixed to successes only. Stated in `ROADMAP.md` section 4.

**Check:** any efficiency metric must be conditioned on the outcome it is
describing.

### 4.5 The gap-closed column came out blank

Rates were being computed in one pass while printing in arm order, so the
reference arm had not been computed yet when the derived column was printed.
Fixed to two passes.

**Check:** derived columns need their inputs complete before the first row is
emitted.

### 4.6 The map was being realised per arm

Generating the orbital map inside the arm loop gave each arm a differently
realised map, so an arm could win on luck. Fixed to one realisation per world,
shared by every arm. This is the same class of error as 1.3.

### 4.7 Oracle arms were not labelled as oracles

An arm named `revisit` was reading `hint = float(viable)` straight from the
world generator. The name implied place recognition. There was none. The arm
was renamed, documented, and every oracle arm is now listed explicitly in
`ROADMAP.md` section 6 and in the report's limitations.

**Check:** an arm's name must not imply a capability it does not have. If it
reads a `hint`, say so in the name or in the table caption.

---

## 5. Documentation discrepancies found at consolidation, and fixed

Three slips were found by recomputing every published number from the archived
CSVs rather than copying it from the report. None of them changed a conclusion.
All three were corrected on 2026-12-06, in the published report, the published
deck and every archived copy, so no document in this repository still carries
them. They are kept here because the check that found each one is worth
repeating.

### 5.1 The test count was 62, and is 99 **[fixed]**

Slide 15 of the deck said "62 regression tests now pin the invariants each of
these depended on". The verified count at `d944e10` is **99** across ten files,
of which 63 are crevice-specific. No test file changed after 2026-12-02, so 62
was an undercount at the time of writing rather than a since-added test.

Corrected in `deliverables/presentation/project/slides/withdrawn.html` and in
the published deck.

The written report never quoted a test count, so it needed no change. An
earlier version of this file said the report said 62 as well. It did not, and
that overstatement is itself corrected here.

**The check:** run the suite and read the number off it. Do not quote a test
count from an earlier document.

### 5.2 One mean in a column of medians **[fixed]**

The main comparison table gave the blind-replay crossing error as 0.019 and
1.5x the human repeatability floor, in a table whose other rows are medians.
The median is **0.0154**, which is **1.2x**. 0.0185 is the mean, which rounds to
the 0.019 that was printed, and 0.019 / 0.0129 rounds to the 1.5x.

Note that `crossing_error` is `nan` on drives that never crossed, so that row's
median is over 180 of 234 rows, not 234. That is the correct denominator: a
drive that never reached the crack has no crossing position.

Corrected to `| replay, blind | 74% | 100% | 0.015 | 1.2x |` in
`deliverables/final_report.md`, `code_snapshot/crevice_study.md`,
`docs/crevice_study.md` and the published report. The deck's main slide already
said 0.015 and was correct.

**The check:** when a table mixes statistics, every cell in a column has to be
the same statistic. Recompute the whole column from the CSV rather than
spot-checking one cell.

### 5.3 A heading that contradicted its own body **[fixed]**

The report carried the section heading "The frame does not matter, and the
coupling term hurts". The second half of that heading is withdrawn claim 1.1.
The body of the same section corrects it explicitly ("That was backwards") and
reports the corrected measurement, so the heading was a leftover from the
version written before the bug was found. A reader skimming headings would have
taken away the withdrawn claim.

Corrected to **"The frame does not matter, and the coupling term was our own
bug"** in `deliverables/final_report.md` and in the published report.
`docs/crevice_study.md` section 5 was already correct, titled "The obstacle
coupling is fine, and an earlier version of this section was a bug report".

For the record, the corrected coupling measurement in that section is right.
Verified from `data/crevice/transfer_branching_geometry_stress.csv`, perturbed
configurations only (`strength` > 0, 160 of 178 rows per arm): coupling reached
the goal on 133 of 160 against 84 of 160 uncoupled, with 50 configurations only
coupling completed and 1 only the uncoupled arm completed. The two reasons it
stays out of the contribution are also correct: the coupling is reactive
repulsion from geometry already sensed, so it never decides which opening to
enter, and both sweeps hand it the complete ground-truth obstacle cloud rather
than anything a rover could sense at a novel hazard.

**The check:** when a claim is withdrawn, grep the whole repository for it.
Headings, figure captions, slide footers and abstracts are where a retracted
claim survives, because the correction usually gets written into body text
only.

---

## 6. The compromises, stated plainly

Not mistakes. Choices made under a deadline that a reader is entitled to know
about.

**The strongest arms are oracles.** Every arm that scores 100 percent is handed
the viable side by the world generator. The project measures what a perfect
retrieval would be worth, not what a rover could achieve. Replacing the oracle
with place recognition against a prior traverse is the binding problem the
project ended on.

**The world is planar.** No slip, no slope, no wheel dynamics, no rock
climbing. A real crevice crossing is a three-dimensional traversability problem
and this is a two-dimensional route-choice problem.

**The orbital map is a model, not HiRISE.** Four parameters chosen to be the
four ways real orbital maps are wrong, with values chosen to be plausible
rather than measured. The 88 percent figure is a property of that model.

**Sample sizes are modest.** 12 to 24 worlds in the terrain and retrieval
families. Wilson intervals are reported in the disturbance phase and should be
read on the crevice results too: 7 of 24 against 22 of 24 is a real difference,
but 15 of 16 against 12 of 16 in the offset sweep is not much of one.

**The human demonstrations are simulated teleoperation**, drawn with the full
layout visible, not a human driving through a real latency budget. The
repeatability floor of 0.0129 half-lengths comes from repeat draws on the same
layout and is the right denominator for crossing error, but it is not an
operator's real variability.

**The disturbance phase uses real logged scans and a simulated pose error
model.** `data/disturbance/summary.json` carries that limitation in its own
`limitations` field, as written at the time.

---

## 7. If you are picking this up, in priority order

1. **Rerun `crevice_ask_study.py` on sealed vantage worlds.** The code is
   ready, `check_pair` now runs on every candidate, and this is the one
   experiment that could give the project a non-oracle mechanism with a
   measured benefit.
2. **Replace the oracle with place recognition.** Match the believed grid
   against a stored prior traverse. This is the binding problem and everything
   that scores 100 percent depends on it.
3. **Build on `crevice_ignorance.ambiguity`.** It needs no oracle, it fires
   identically in both worlds of a pair as it must, and it answers the
   answerable question ("can I tell from here?") rather than the
   information-blocked one ("which opening?").
4. **State the generator's hard-layout rate** in any revision of the main
   benchmark, per section 1.2. Without it the headline number is a property of
   the generator.
5. **Grep for any withdrawn claim before publishing anything new.** Section 5
   is closed, but all three slips in it were the same kind of thing: a
   retracted claim or a stale figure surviving in a heading, a footer or a
   table column that nobody re-derived. The three checks at the end of 5.1,
   5.2 and 5.3 are the ones to repeat.
