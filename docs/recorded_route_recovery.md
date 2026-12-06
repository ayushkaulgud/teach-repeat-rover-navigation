# Recovering a recorded route after a displaced start

[Final presentation (PowerPoint)](FRI_Final_Project_Presentation_Revised.pptx) ·
[PDF](FRI_Final_Project_Presentation_Revised.pdf)

The earlier Freiburg repeat experiment improved the median pose estimate but
completed zero routes with either wheel odometry or ICP, across 30 attempts
per mode. Here we separated map feasibility, route following, and localization
so we could test each bottleneck under the same start conditions.

## What failed in the earlier pipeline

The route miner selected approximately 40 m windows from 15,683 laser scans
recorded outdoors at Freiburg Campus. It screened candidates with 0.10 m
occupancy cells. The driving benchmark rebuilt the map with 0.25 m cells and
sampled the scan window at a different phase on some routes. On window
13200–13561, the minimum footprint clearance along the taught line went
from 0.163 m in the miner to −0.420 m in the original driving map. A negative
clearance is an overlap under the circular footprint model. The 0.08 m drive
cutoff and 0.15 m planning margin were kept for the revised benchmark.

The old repeat benchmark also hides a localization failure behind an
aggregate. For the 17 ICP drives that passed planning, the median of each
drive's median position error was 0.151 m. The median of each drive's 95th
percentile was 6.330 m. For odometry alone those values were 0.594 and 6.569 m.
This means there were stretches with large error even on drives with good
typical localization. Archived exact pose controls completed 11 of 30 matched
attempts and rejected 13 in planning. Exact pose is supplied by the simulator
in this control.

See [map audit](../results/recovery/map_audit.csv) and
[localization audit](../results/recovery/localization_audit.csv). The two
audit tables use the original driving maps and results.

## What changed

- The occupancy resolution is shared by path planning, the clearance check,
  and the box geometry used for physics and simulated sensing.
- The original A* finds a short connection to the taught route and appends
  the rest of that route. The revised planner searches all the way to the
  goal. The taught route adds a soft cost when a candidate strays, and the
  clearance rule still excludes cells that are too close to obstacles.
- The revised follower limits how far ahead it looks when the path bends or
  passes an obstacle, advances through the route in order, and slows down for
  turns. Trials report simulator contact, clearance stop, planning rejection,
  and timeout separately.

## Matched driving results

The main comparison is five recorded windows, two starts at ±0.8 m on each,
and a 0.25 m goal tolerance. Each row below uses the same ten starts. Both
grids use the same recorded laser endpoints. The legacy map audit above
compares the original miner and driver, which differed in scan phase too.

| Driving system | Goals on original three routes | Goals on two additional routes | Contacts |
| --- | ---: | ---: | ---: |
| Original A*, original ICP, 25 cm grid | 0/6 | 0/4 | 3 |
| Original A*, original ICP, 10 cm grid | 0/6 | 0/4 | 4 |
| Original A*, calibrated ICP, 10 cm grid | 4/6 | 2/4 | 0 |
| Fallback A*, calibrated ICP, 10 cm grid | 4/6 | 4/4 | 0 |
| Fallback A*, calibrated ICP with a residual floor, 10 cm grid | 6/6 | 4/4 | 0 |

The controller and whole-route planner tested as one replacement completed
10/10 at 10 cm with exact simulator pose, but 2/10 with calibrated ICP. We
kept the original follower and taught path when their path clearance passed.
The new search supplies a route only when the original A* would reject the
path. Three previously rejected starts reached the goal with the fallback.
One start that previously finished timed out on rerun, for a net gain of
two completions. Both approaches kept the same planning clearance rule.

## Calibrating and keeping scan matching active

In 85 separate flat-floor PyBullet maneuvers, median actual forward speed
was 1.082 times the wheel formula during straight driving. Median actual
yaw rate was 0.417 times the wheel formula over the selected 0.35 to 0.8
rad/s turn band. We used multipliers of 1.08 and 0.425, and tested updates
at 1 Hz and 2 Hz. With original A* on the same 10 cm map, the calibrated
wheel model completed 4/10 at 1 Hz and 6/10 at 2 Hz. Both used the same
simulated encoder and laser interfaces during repeats. The calibration
used simulator truth only while measuring the flat-floor relationship.

Both fallback timeouts were on route 11000. In each run, nearly all scan
matches after the initial segment were rejected. The quality gate used
1.3 times the median of the accepted residuals, so the early fits left
a very low limit. We tested a 0.10 m floor on that limit, equal to one
map cell. The 0.60 m bound on translation corrections remained active.
The last row in the table is a follow-up after examining those timeouts.
For that row, median per-drive median position error was 0.040 m and
median per-drive 95th-percentile error was 0.073 m. The worst drive had
a 95th-percentile error of 0.537 m. The floor can admit poorer matches,
which is why the independent route check matters.

## Confirmation on three additional route windows

With settings fixed, we selected the next three feasible, nonoverlapping
windows from the archived difficulty ranking, skipping the five used above.
Those windows start at scans 6700, 10400, and 1700. Both variants ran on the
same 10 cm maps at both offsets. The original A* and ICP reached 0/6 goals
with six simulator contacts. The revised system reached 5/6 goals with zero
contacts or clearance stops. The remaining drive timed out, coming within
1.021 m of the goal on route 6700 from the −0.8 m start. Its 95th-percentile
position error was 2.014 m. This exposes a remaining localization limit.

For the presentation, we reproduced this timeout and ran an exact pose
control on the same map and start with the same fallback planner and
controller. The exact pose run reached the goal in 63.942 s, with a
closest approach of 0.244 m. The timeout rerun matched the archived
closest approach and position error. These diagnostic reruns are separate
from the six confirmation starts. See the [trial rows](../results/recovery/timeout_control.csv).

These three windows were unused during tuning. All eight routes come from
the same Freiburg log, with a static map and a known starting pose. The
simulator generates the repeat scans and wheel readings.

## What the dataset supports

The taught paths and obstacle returns come from a real recording. The
Husky, offset starts, laser reobservations, and wheel dynamics are simulated.
The two additional routes come from the same recording. They test transfer
between route windows under one simulator and map procedure. Physical rover
performance, measured slip, real obstruction changes, and transfer to a
different site require separate validation.

## Reproduce

Run from the repository root after installing `requirements.txt`.

```powershell
python src/audit_recorded_repeat.py
python src/calibrate_recovery_wheels.py
python src/recovery_benchmark.py --split development --out results/recovery/development.csv --traces results/recovery/development_traces.csv
python src/recovery_benchmark.py --split holdout --out results/recovery/holdout.csv
python src/recovery_benchmark.py --resolutions 0.1 --modes 'calibrated ICP' --out results/recovery/calibrated.csv
python src/recovery_benchmark.py --resolutions 0.1 --modes 'calibrated ICP 1 Hz' --methods 'Local A*' --out results/recovery/calibration_1hz.csv
python src/recovery_benchmark.py --resolutions 0.1 --modes 'calibrated ICP' --methods 'Fallback A*' --out results/recovery/fallback.csv --traces results/recovery/fallback_traces.csv
python src/recovery_benchmark.py --resolutions 0.1 --modes 'calibrated ICP with residual floor' --methods 'Fallback A*' --out results/recovery/residual_floor.csv
python src/recovery_benchmark.py --route-file results/recovery/confirmation_routes.json --ranks 6 7 8 --resolutions 0.1 --modes 'closed-loop ICP' --methods 'Local A*' --out results/recovery/confirmation_baseline.csv
python src/recovery_benchmark.py --route-file results/recovery/confirmation_routes.json --ranks 6 7 8 --resolutions 0.1 --modes 'calibrated ICP with residual floor' --methods 'Fallback A*' --out results/recovery/confirmation_revised.csv
python src/recovery_benchmark.py --route-file results/recovery/confirmation_routes.json --ranks 6 --resolutions 0.1 --modes 'calibrated ICP with residual floor' --methods 'Fallback A*' --out results/recovery/timeout_replay.csv
python src/recovery_benchmark.py --route-file results/recovery/confirmation_routes.json --ranks 6 --offsets -0.8 --resolutions 0.1 --modes exact --methods 'Fallback A*' --out results/recovery/timeout_exact_pose.csv
python src/plot_repeat_recovery.py
```
