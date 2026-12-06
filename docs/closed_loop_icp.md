# Scan registration inside a moving drive

> **December 6, 2026 correction.** The mined-route results in the historical
> writeup below came from an earlier route selector that cut by scan count and
> overrepresented slow, tight turns. The archived rerun in
> [`results/closed_loop/trials.csv`](../results/closed_loop/trials.csv) uses three
> approximately 40 m route windows selected by arc length. It has 300 simulation
> attempts across five localization settings, including 60 attempts each for
> odometry alone and closed-loop ICP. Both settings recorded position error on
> 34 drives. The median of the per-drive median XY errors relative to the true
> simulated pose fell from **0.3837 m to 0.1259 m**. The number of drives with a
> median XY error below 0.25 m rose from **8/34 to 32/34**. The median of the
> per-drive 95th-percentile errors fell from **3.2729 m to 1.0625 m**. Both
> settings had zero completions, 26 planning rejections, and 34 stops recorded as
> `collision` (physical contact in Bullet or modeled clearance under 0.08 m).
> Route geometry came from the Freiburg recording. The Husky drives, wheel
> encoder bias, and repeat laser scans were simulated. See the
> [correction commit](https://github.com/ayushkaulgud/teach-repeat-rover-navigation/commit/cefa1e7262e5a6416ac6c20b10b994c68c026bdb)
> and the [final validation rerun](../results/final_validation/README.md).

## Historical writeup

## What was missing

Two separate gaps, closed by one mechanism.

`src/icp_controller_replay.py` registers held-out recorded scans and measures
what the repeat controller *would* have commanded. Nothing it computes ever
reaches a rover. Its own docstring says so.

`src/repeat_disturbance_benchmark.py` drives the planners under a
`PoseEstimator` that adds Gaussian noise and a linear drift term to the true
pose, at levels chosen by hand. Those levels are an input to the experiment, not
a finding, and the figure caption admits it.

`src/closed_loop_icp.py` replaces both. The rover propagates its pose from
encoder readings and corrects it twice a second by registering a simulated
planar scan against the map stored during the teach pass. Pose error stops being
a distribution anyone chose and becomes whatever registration produces, from
this rover position, against this map, with this much accumulated drift.

## Result

On the original hand-picked route window, closed-loop ICP holds 0.138 m median
pose error against 0.802 m for uncorrected odometry. The offline validation
reported 0.149 m across 68 held-out registrations, so the two agree, which
matters: the offline number was not an artifact of replaying scans the map was
built from.

On the three mined routes, which carry roughly three times the turning demand,
that picture changes and the change is the finding.

| Localisation mode | Median | p95 | Drives under 0.25 m |
| --- | --- | --- | --- |
| Dead reckoning | 1.816 m | 3.701 m | 16% |
| Closed-loop ICP | 0.722 m | 2.955 m | 39% |
| Assumed 0.12 m / 3 degrees | 0.142 m | 0.287 m | 100% |
| Assumed 0.20 m / 5 degrees | 0.236 m | 0.480 m | 100% |

## Registration is bimodal, and the assumed model is not

The median hides the shape. Sorted, the 44 closed-loop drives run 0.08, 0.08,
0.09 ... 0.13, then jump to 0.44 and climb to 7.06. Thirty-nine percent land
under 0.25 m and forty-eight percent past 1 m, with little in between.

Splitting on how often registration was accepted during the drive separates the
two branches cleanly:

| Registration acceptance | Drives | Median pose error |
| --- | --- | --- |
| 40% or higher | 10 | 0.106 m |
| Below 40% | 34 | 1.564 m |

So registration does not jitter around the truth. It either holds lock, at
about 0.10 m, which is the quantisation floor and matches both the offline and
the legacy-route figures, or it loses lock and the estimate is worth nothing.

This is the part that matters for the earlier study. The assumed error model is
Gaussian noise about the true pose: every one of its drives lands under 0.25 m,
because it has no failure branch at all. It is not merely optimistic in
magnitude, it is the wrong shape. It describes the locked case and nothing else,
and on these routes the locked case is a minority of drives.

Acceptance rate also varies sharply by route, from 53% on one mined window down
to 10% on another, and pose error tracks it: 0.101 m against 2.147 m.

## What this does not establish

Causation is not separated. A drive that fails for planner reasons, colliding
early or turning hard against a wall, presents degraded geometry to
registration, so losing lock may be a consequence of a failing drive rather than
its cause. Exact-pose planning completes only 42% on these mined routes, so they
break planners independently of localisation. Separating the two needs
registration measured along a trajectory that is held fixed regardless of what
the estimate says, which this benchmark does not do.

## Registration limits worth stating

Measured directly on this map by seeding ICP at known offsets:

| Initial error | Converges to | Trimmed residual |
| --- | --- | --- |
| 0.00 to 0.47 m | 0.101 m | 0.094 |
| 0.70 m and beyond | 0.675 m | 0.147 |

Two things follow. The capture radius is roughly 0.5 m, so the estimate has to
be corrected often enough that drift never exceeds it. And the residual
separates a converged fit from a wrong minimum, which is what makes a run-time
quality screen possible at all, since the rover cannot see its own error.

The 0.101 m floor at zero initial error is map quantisation: the stored map is a
0.25 m occupancy grid, so cell centres sit up to 0.125 m from the surface that
produced the return.

## Four defects, and why each one looked fine

Each of these produced drives that completed and plotted plausibly.

**A mean-square residual refused every correction near an unmapped object.**
Points the stored map does not contain are matched far away and dominate the
mean square, so the quality screen fired exactly when the rover most needed to
localise. With a trimmed residual the repeat-time obstacle leaves the residual
unchanged at 0.094, and registration proceeds.

**Unbounded corrections let a wrong minimum teleport the estimate.** Drives that
accepted one finished with 6 m and 13 m of pose error, having wandered for twice
their normal duration. Corrections are now bounded by what drift could plausibly
have accumulated since the last update.

**Odometry integrated controller commands rather than encoder readings.** A
command is what the controller asked for. Under Bullet's wheel dynamics the
rover does not achieve it, least of all accelerating from rest or turning hard.
This was diagnosed as the main cause of dead-reckoning drift and was not: fixing
it moved the baseline only from 0.816 m to 0.802 m. It is still the correct
model, and the misdiagnosis is recorded here rather than quietly dropped.

**The dead-reckoning baseline performed one registration at t=0.** It was
supposed to be uncorrected odometry and was not. Found by a test, not by
inspection.

One attempted improvement is also recorded because it failed. Blending each
correction in at gain 0.35, rather than writing it over the estimate, raised
median error from 0.138 m to 0.422 m: the estimate lags the drift it is meant to
cancel. The parameter remains, defaulting to 1.0.

## The completion metric does not discriminate

Driving the same route on an exact pose and on closed-loop ICP, the closest the
rover ever came to the goal was:

| Mode | Closest approach | Completed |
| --- | --- | --- |
| Exact pose | 0.244 m | yes |
| Closed-loop ICP | 0.246 m | yes |

The goal tolerance is 0.25 m. Both drives cleared it by about five millimetres.
On this route, completion is not measuring localisation quality, it is measuring
whether a drive happened to land inside a threshold it was always going to land
within millimetres of, and any perturbation flips it either way.

`closest_approach_m` is now recorded on every trial so the margin is visible
rather than inferred. Where that margin is small, completion percentages should
be read with it alongside, including the ones already reported in the
disturbance study.

## What is simulated

The laser is raycast against the same Bullet triangle mesh the rover collides
with, so returns come from the geometry the rover actually drives through,
including the repeat-time obstacle. Range noise and a maximum range are applied.

Not modelled: beam divergence, mixed pixels, incidence-angle dropout, moving
scatterers, and the vertical structure a planar scan cannot see. A real outdoor
lidar on this terrain would register worse than this does.

## Reproducing

```bash
python src/closed_loop_benchmark.py --routes mined --trials 3
python src/disturbance_visuals.py
```

## References

1. P. J. Besl and N. D. McKay, "A method for registration of 3-D shapes," *IEEE
   Transactions on Pattern Analysis and Machine Intelligence*, vol. 14, no. 2,
   pp. 239-256, 1992.
2. P. Furgale and T. D. Barfoot, "Visual teach and repeat for long-range rover
   autonomy," *Journal of Field Robotics*, vol. 27, no. 5, pp. 534-560, 2010.
3. M. Maimone, Y. Cheng, and L. Matthies, "Two years of visual odometry on the
   Mars Exploration Rovers," *Journal of Field Robotics*, vol. 24, no. 3, 2007.
