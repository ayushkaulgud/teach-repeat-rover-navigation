# Scan registration inside a moving drive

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

Measured on the original route window, median pose error per drive:

| Localisation mode | Median | p95 |
| --- | --- | --- |
| Dead reckoning, wheel odometry with slip | 0.802 m | 1.129 m |
| Closed-loop ICP, registering twice a second | 0.138 m | 0.333 m |
| Exact pose | 0 | 0 |

The offline validation reported 0.149 m median across 68 held-out
registrations. The closed-loop figure of 0.138 m is consistent with it, which
matters: it means the offline number was not an artifact of replaying scans the
map was built from.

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
