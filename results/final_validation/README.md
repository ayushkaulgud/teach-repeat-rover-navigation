# Freiburg final validation

The inputs came from the July 14, 2004 Freiburg Campus outdoor robot log. The
recording contains 15,683 front laser scans and robot odometry. See the
[dataset provenance and checksum](../../data/freiburg_campus/README.md).

## Recorded inputs

Route mining rescored 153 fixed-length candidate windows. Of those, 104 met the
clearance rule. The top three selected windows are 11000–11371 (39.962 m),
7700–8109 (39.977 m), and 13200–13561 (39.963 m), matching the archived output.
See [candidate scores](route_candidates.csv) and [route selection](route_selection.json).

The offline registration test aligned 34 held-out scans after injecting two
starting errors per scan. Over 68 alignments, median XY distance from logged
odometry decreased from 0.640 m to 0.149 m. All 68 improved. Logged odometry
provides the comparison pose. See the [summary](recorded_icp_summary.json) and
[trial rows](recorded_icp_trials.csv).

## Simulated repeat drives on recorded geometry

The rerun used the three routes above, lateral starts at +0.8 m and −0.8 m,
five planner configurations, and two localization modes, for 60 attempts.
Both modes start at their true simulated pose and use simulated wheel encoder
readings. Closed-loop ICP aligns simulated laser scans to the recorded map once
per second and passes the corrected pose to the moving rover's controller.
The setup uses recorded map geometry without any added repeat obstacle.

| Localization mode | Attempts | Reached goal | Rejected | Contact or clearance stop | Timeout | Median pose error | Drives below 0.25 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Wheel odometry | 30 | 0 | 13 | 17 | 0 | 0.5938 m | 3/17 |
| Wheel odometry and ICP | 30 | 0 | 13 | 16 | 1 | 0.1513 m | 16/17 |

The error columns use each drive's median XY distance between the estimated
and true simulated positions, then summarize the 17 drives per mode. Planning
rejections contribute to the outcome counts and have no pose error value.
The stopping status `collision` combines Bullet contacts with clearance under
0.08 m in the screening model. Reaching the goal requires coming within 0.25 m
of its coordinate, a separate measure from pose error.

The archived counterpart for these exact 60 cases gives medians of 0.5939 m and
0.1512 m. Terminal statuses matched in 59 of 60 cases on the local rerun; one
archived ICP contact or clearance stop ran to the time limit. Physics and timing
can vary across platforms. The large gap in pose error persisted, while neither
localization mode completed these routes at the tested starts.

## Reproduce

Install `requirements.txt` and run the commands from the repository root. The
first two commands refresh the corresponding route mining and offline ICP output
folders. The last writes the selected simulation subset to a separate folder.

```powershell
python src/route_miner.py --length 40 --start-stride 100 --top 5
python src/validate_icp.py
python src/closed_loop_benchmark.py --routes mined --trials 2 --offset 0.8 --modes 'dead reckoning' 'closed-loop ICP' --no-repeat-obstacle --out results/final_validation/reproduced
```

The local repeat used Python 3.12.10, PyBullet 3.2.7, NumPy 2.5.3, and
SciPy 1.18.1 on Windows. The [full archived benchmark](../closed_loop/trials.csv)
contains other settings, including runs with an added simulated obstacle.
