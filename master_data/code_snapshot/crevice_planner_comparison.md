# Coupled DMP, adaptive spline, and replanning

This study compares reference generators on the branching demonstrations.
Four methods share the same disk footprint, initial heading, bounded-curvature
follower, 0.30 m goal tolerance, and distance budget of four times the straight
start-to-goal distance.

| Method | Inputs and adaptation |
| --- | --- |
| Coupled DMP | Same drawing as the spline, current start/goal, and complete current obstacle point cloud. Generates the coupled reference before motion. |
| Adaptive spline | Same drawing and current start/goal, plus the complete current map. Fits cubic references to the realigned drawing and to map-based alternatives, choosing a clearance-screened candidate with a length and bending penalty. Fits once per case. |
| Full-map replanner | Complete current map. Replans with a footprint-clearance preference every 1.6 m and falls back to the available lower-margin grid when needed. |
| Scan-only replanner | A 3 m sensor, accumulated occupancy, and the same replanning interval. Unknown space is treated optimistically and frontiers are fallback targets. |

The first three arms have full-map access in different representations. The
scan-only arm measures performance under limited sensing. Static geometry and
pose differ between trials. No obstacles or goals move during an individual
drive. The simulation uses a disk hull and kinematic steering.

## Reproduce

```bash
python src/crevice_planner_comparison.py --trials 3 --seed 20261129 --jobs 4
python src/crevice_planner_comparison.py --trials 1 --seed 20261130 --jobs 4 --out results/crevice/planner_comparison_seed2.csv
```

The first sweep evaluated 178 of 180 generated cases. The second evaluated
71 of 72. Eligibility required a clear start and a complete-map A* route on
the 0.20 m grid. Cases were excluded for all arms together. The sweeps share
the 18 original unperturbed demonstrations but use different perturbations.
The 18 drawings come from 10 source layouts, so pooled counts describe the
tested cases. Planner times are wall-clock measurements from a parallel batch,
exclude offline DMP fitting and sensor simulation, and include summed replan
time. End-to-end runtime includes simulated sensing and following.

## Results

| Method | Main sweep completed | Main sweep collisions | Second sweep completed | Median main-sweep planning |
| --- | ---: | ---: | ---: | ---: |
| Coupled DMP | 151/178 | 27 | 58/71 | 111.08 ms |
| Adaptive spline | 178/178 | 0 | 71/71 | 39.89 ms |
| Full-map replanner | 178/178 | 0 | 71/71 | 66.92 ms |
| Scan-only replanner | 154/178 | 24 | 64/71 | 40.66 ms |

On the 131 main-sweep cases completed by all four methods, median minimum
clearance was 0.505, 0.509, 0.572 and 0.349 m, respectively. Median distance
was 13.45, 13.30, 13.50 and 13.30 m. Against the scan-only replanner in that
entire sweep, the DMP alone completed 20 cases, the replanner alone completed
23, and both failed four. At the largest perturbation level the spline and
full-map replanner each completed 53/53, the DMP completed 37/53, and the
scan-only replanner completed 46/53.

The spline and full-map planner were more reliable than the coupled DMP on
these static, map-given tests. A separate trial with time-varying observations,
the same online information for all methods, and mid-drive perturbations
would address a different question.

Trial tables: [main sweep](../results/crevice/planner_comparison.csv) and
[second seed](../results/crevice/planner_comparison_seed2.csv).
