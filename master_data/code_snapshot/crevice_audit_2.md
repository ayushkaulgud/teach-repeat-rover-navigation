# crevice_audit_2

## Findings and scope

The project started with a rover that encounters a hazard, receives a human
demonstration, and later tries to reuse that experience. The experiments now
answer three distinct questions:

1. **Can a saved route hint improve a choice under limited sensing?** Yes,
   when it points to the viable opening in the paired 2D benchmark. A stale
   hint can send the rover down the wrong passage and add substantial travel.
2. **Does obstacle coupling help the DMP?** Yes, after correcting the obstacle
   geometry, on the tested branching fixtures.
3. **Does the coupled DMP beat adaptive alternatives?** The measured
   full-map spline and replanner had higher completion and fewer collisions on
   static crevices with changed initial poses. Online execution with equal
   partial sensing remains a separate test.

## Where the earlier experiments fell short

The early Freiburg benchmarks replayed routes derived from recorded laser and
odometry data. The repeat drives were simulated. Static maps and exact
simulator localization made dense waypoint replay a strong baseline for a
known route. The early comparisons did show planner-dependent rejections and
safety outcomes, so “all methods tied and had the same crashes” is inaccurate.
The harder repeat experiments introduced changes and disturbances. Their
fixed replay baseline still had less ability to adapt than the obstacle-aware
method, which made an advantage over fixed replay difficult to interpret.
See the [disturbance study](disturbance_study.md) and the [repository overview](../README.md).

In the first crevice study, the local planner reached the goal on 300/300
free-ended fixture trials with a 3 m sensing horizon. Single-opening cases
could incur extra search distance. The branching layouts created a choice
between a viable opening and a pocket. In an early generated set, the
unguided planner entered the pocket on 30/60 layouts. That rate depends on
which opening looks attractive from the approach and how the generator places
the pocket. It is specific to that test population. See the [original study](crevice_study.md).

The first guidance ablation counted whether a trace's first centerline
crossing was on the human's side. The archived counts were 123/144 with no
guide, 144/144 with the human guide, 37/144 with an alternate-gap guide, and
71/144 with a guide taken from another drawing. Every arm reached the goal in
all 144 runs and recorded zero collisions. The 21 unguided disagreements came
from just three of the ten distinct source layouts. Alternate guidance also
changed the shape and extent of the supplied path. The other-drawing arm could
reuse a source layout. Those issues limit what the intervention isolates.
Treat the old row-level confidence intervals as descriptive because repeat
drawings and perturbations share source geometry. See the [ablation CSV](../results/crevice/ablation.csv).

The original representation comparison passed each stored format to the
planner as a static polyline. All three forms aimed at the same gap on
100/100 guide-diagnostic layouts. This supports agreement on the route choice
under that pipeline. The planner never used a DMP's internal state during
execution. The later positive control did demonstrate online retargeting.
Both the DMP and re-anchored replay reached the moved goal. Its simulated
vehicle was a speed-limited point. The recovery metric measured closeness to
the old time-indexed path, and its trace-angle metrics included the injected
teleport segment. Those scores cannot establish a physical steering or
recovery advantage. See the [guide diagnostics](../results/crevice/guide_diagnostic.csv)
and [positive control](../results/crevice/dmp_positive_control.csv).

## Corrected obstacle coupling

The analytical collision checker represented the gaps correctly. The point
cloud supplied to Hoffmann coupling sampled the perimeter of an unbroken
slit, so the DMP reacted to phantom obstacle points across the gap. Sampling
the actual solid spans removed those points and added the opening's side faces.

| Comparison | Completion |
| --- | ---: |
| Old cloud, original branching drawings | 4/18 |
| Corrected cloud, original branching drawings | 18/18 |
| Old cloud, archived branching sweep | 50/234 |
| Corrected cloud, matched rerun | 224/234 |
| Corrected coupled DMP, harder perturbed cases | 133/160 |
| Uncoupled DMP, same harder perturbed cases | 84/160 |

The matched rerun agreed with the archive on case IDs, configuration
distances, and feasibility reference distances. The fix recovered 175 old
failures, lost one prior success, and left ten collisions. In the harder
paired sweep, 50 cases completed with coupling alone and one completed without
coupling alone. The timeline's earlier claim that Hoffmann coupling inherently
breaks this task should be withdrawn. These results establish a benefit of
coupling within this DMP implementation. See the [matched rerun](../results/crevice/transfer_branching_corrected_hoffmann.csv)
and [harder paired sweep](../results/crevice/transfer_branching_geometry_stress.csv).

## Gap choice when the exit is hidden

The paired benchmark kept the start, goal, openings, and divider fixed and
swapped which side had the hidden pocket roof. Each of the 12 pairs passed a
footprint-inflated connectivity check for exactly one viable opening per world.
At 3 m, the approach inputs matched within each pair for a fixed hint. Each
guided arm received one waypoint, placed at either opening.

| Guidance | Viable gap first at 3 m | Viable gap first at 6 m | Median travel change vs. unguided at 3 m |
| --- | ---: | ---: | ---: |
| None | 12/24 | 19/24 | 0 m |
| Correct gap | 24/24 | 24/24 | −8.44 m |
| Wrong gap | 0/24 | 11/24 | +10.13 m |

All 144 drives arrived and recorded zero collisions at these settings. The
measured benefit was avoiding the wrong opening and the resulting backtrack.
The 6 m condition changed what the planner could observe before crossing.
Correct hints were selected using the known viable opening. The experiment
therefore measures the value and cost of supplied information. The rover's
ability to recognize a genuinely new hazard, retrieve a relevant demonstration,
and judge whether its hint still applies remains unmeasured. Legacy transfer
perturbations can also open both exits. Those cases can stress trajectory
tracking, while a hidden-exit study needs the independent topology check.
See the [paired trials](../results/crevice/matched_gap.csv).

## DMP versus a stronger spline and replanner

All four methods used the same heading-aware, bounded-curvature follower,
disk footprint, goal tolerance, and travel budget. The coupled DMP and spline
received the same drawing and complete current obstacle geometry. The spline
realigned the drawing to the new endpoints, considered cubic curves from
both the drawing and map-based routes, and screened them for clearance.
The full-map replanner used a clearance cost and updated its route every
1.6 m. The scan-only replanner used 3 m simulated scans and the same replanning
interval. The main and second sweeps evaluated 178/180 and 71/72 generated
cases. Eligibility was common to all arms. The sweeps share the 18 original
drawings on ten source layouts and use different perturbations.

| Method | Main completion | Main collisions | Second completion | Second collisions | Median main planning |
| --- | ---: | ---: | ---: | ---: | ---: |
| Coupled DMP | 151/178 | 27 | 58/71 | 13 | 111.08 ms |
| Adaptive spline | 178/178 | 0 | 71/71 | 0 | 39.89 ms |
| Full-map replanner | 178/178 | 0 | 71/71 | 0 | 66.92 ms |
| Scan-only replanner | 154/178 | 24 | 64/71 | 7 | 40.66 ms |

On the 131 main-sweep cases completed by all four methods, median minimum
clearance was 0.505 m for DMP, 0.509 m for spline, 0.572 m for full-map
replanning, and 0.349 m for scan-only replanning. Median travel distances on
that same subset were 13.45, 13.30, 13.50, and 13.30 m. Against the scan-only
planner on all 178 cases, the DMP alone completed 20 and scan-only alone
completed 23. This relative performance is descriptive because the two
methods had different map access. Planning time is a parallel-batch
measurement and excludes simulated sensor time and offline DMP fitting.
See the [comparison methods](crevice_planner_comparison.md), [main sweep](../results/crevice/planner_comparison.csv),
and [second sweep](../results/crevice/planner_comparison_seed2.csv).

## What the rover could have under the Mars assumptions

| Capability | Onboard feasibility and information needed |
| --- | --- |
| Adaptive spline | A rover can compute a local spline from its estimated pose, a target, and a stored maneuver or observed corridor. The spline can be fitted with an initial tangent aligned to the estimated heading. Clearance and curvature still need checking against the observations and vehicle limits. |
| Full-map replanning | Onboard search is feasible given a detailed, relevant map. A prior traverse could provide one for a known hazard, subject to registration and map staleness. At a novel crevice with only short-range sensing, the hidden exit remains unknown. Full-map results give a reference for the known-map condition. |
| Local replanning | The rover can build a map from its own observations, plan within it, and gather information by moving to a better viewpoint. Its treatment of unknown space and its stopping policy affect safety and travel. |
| DMP | The rover can execute a learned reference with obstacle coupling. Under the same sensing constraint, coupling must use available obstacle evidence. The full-map comparison provided the DMP with the complete obstacle cloud. |

**Changed pose and pose-estimation error are different.** The comparison
changed the true start position and heading and supplied the follower with
that true pose. The tested spline did not enforce the heading in the spline
fit, and A* searched XY. Their handling of the tested heading offsets came
through the shared follower. Large approach angles may require a
heading-constrained spline, a pose-space search, or another feasible
maneuver. Earlier grid-step crevice experiments did not use heading in
execution at all.

The separate drift study gives historical evidence under a noisy position
estimate. At its largest drift setting, the unguided and world-frame-guided
arms crossed safely in 35/72 and 65/72 runs, respectively, but arrived at
the true goal in only 6/72 and 19/72. Errors grew with distance driven, so
shortcutting can also reduce the accumulated disturbance. The experiment
does not identify tolerance to matched pose errors or heading drift. The
kinematic disc tests also leave terrain slope, deformable soil, slip,
vehicle geometry, uncertain traversability, and braking outside the
measured envelope. See the [localization trials](../results/crevice/localisation_branching.csv).

## Experiments still needed

1. **Test transfer with equal information.** Compare scan-only replanning,
   a single retrieved gap hint, and a full stored demonstration. Use
   held-out source layouts, identical sensing and localization inputs, and
   the same registration allowance. Include an active-look baseline and
   correct, stale, and absent guidance. Treat source layouts or paired worlds
   as the units of replication.
2. **Test execution with the gap held fixed.** Compare an online DMP and a
   heading-constrained adaptive spline using the same observed geometry,
   known target opening, controller, rate limits, and safety policy.
   Inject matched disturbances during a tight approach and crossing.
   Measure arrival, collision, minimum clearance, time to resume stable
   progress, angular commands, and computation. Apply realistic pose and
   heading error as a separate factor from true start-pose variation.

The current evidence supports preserving a route-choice hint when observations
are ambiguous and using the measured spline or replanner as a strong baseline
for known static geometry. Whether an online DMP adds value under equal
Mars-style sensing and rover constraints remains open.
