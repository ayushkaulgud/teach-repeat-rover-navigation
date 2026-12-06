# Crevice benchmark audit

Historical snapshot: `1b6e301b5998caed90c4f1d9d122c606bdf080b1`.

## Obstacle points and the DMP

The signed-distance world represents the openings correctly. The obstacle
point cloud passed to Hoffmann coupling sampled the perimeter of an unbroken
rectangle, including the two long edges across each opening. It omitted the
vertical faces at the edges of the opening. The corrected cloud samples the
solid spans used by the collision checker.

On the 18 original branching drawings, holding the layout and reference
executor fixed, the Hoffmann arm changed from 4/18 goal arrivals and 14/18
collisions with the old cloud to 18/18 goal arrivals with the corrected cloud.
These are 18 drawings on 10 layouts. This retest covers the demonstrated
layouts without geometry perturbations. The old full-sweep failure rates do
not measure coupling against the corrected geometry.

The complete archived branching Hoffmann sweep was then repeated. All 234
case keys, configuration distances and feasibility reference distances
matched. The corrected arm reached 224/234 goals (96%), versus 50/234 (21%)
in the archive. It recovered 175 prior failures and lost one previous success.
The remaining ten failures were collisions. See
[`transfer_branching_corrected_hoffmann.csv`](../results/crevice/transfer_branching_corrected_hoffmann.csv).

Reproduce the zero-perturbation transfer slice with:

```bash
python src/crevice_transfer_study.py --demos data/crevice/demos_branching.json --trials 1 --strengths 0 --out results/crevice/transfer_corrected_original.csv
```

For the matched archived sweep, use `--trials 6 --strengths 0 0.3 0.6
--methods dmp_hoffmann`. For a broader paired comparison against uncoupled
DMP, use `--trials 3 --strengths 0 0.5 1 1.5 --methods dmp_hoffmann
dmp_start_goal`. On 160 perturbed configurations at those broader settings,
the coupled arm reached 133 goals and the uncoupled arm reached 84.
There were 50 cases only the coupled arm completed and one case only the
uncoupled arm completed. See
[`transfer_branching_geometry_stress.csv`](../results/crevice/transfer_branching_geometry_stress.csv).

## What the archived results measure

- Ablation: 123, 144, 37, and 71 of 144 first centerline crossings agreed
  with the demonstration for no, correct, alternate, and foreign guidance
  respectively. All four arms had 144 arrivals and zero collisions. The
  21 unguided disagreements came from three of ten distinct source layouts.
- The old crossing classifier uses which side of the centre a trace crossed.
  A side classification alone does not establish pocket entry or escape.
  The alternate and foreign guide construction changes geometry as well as
  intended gap. Treat the row-level Wilson intervals as descriptive because
  repeated drawings and perturbations share source layouts.
- The archived positive-control CSV reproduces. The executor moves a point
  toward its target and the recovery metric measures closeness to the old
  time-indexed reference. The travel heading proxies include the artificial
  push segment. These measures do not establish differential-drive steering,
  recovery after retargeting, or a physical rover clearance advantage.
- At the highest archived localization drift, safe crossing is 35/72 versus
  65/72 for unguided versus world-frame guidance. True goal arrival is 6/72
  versus 19/72. Distance-driven drift accumulation couples the disturbance
  magnitude to how much each method drives.
- The legacy transfer perturbation moves crevices independently. A check of
  the footprint-inflated connectivity found examples where both openings
  lead to the goal after a perturbation. Keep these cases in geometric
  stress tests, but require an independent topology check for any experiment
  that claims exactly one exit is viable.

## Paired hidden-exit experiment

```bash
python src/crevice_matched_gap_study.py --pairs 12 --horizons 3 6
```

The two worlds in a pair share the start, goal, openings and divider. Only the
side of the pocket roof changes. Each pair passes an independent topological
check of the footprint-inflated grid. The local planner gets a scan-built map
and either no guide or a single point at a gap entrance. Both points are
tested in both worlds. The correct point is selected with knowledge of the
viable gap, so it measures the value of that information. Transfer or
retrieval from prior demonstrations remains a separate experiment.

The CSV records whether the approaches had identical planner inputs through
their last pre-crossing scans, which opening the rover crossed first, whether
that opening led into the pocket, whether it eventually arrived or collided,
and its distance difference from the unguided run of the same world. Each
generated pair is a unit of replication. Compare the 3 m limited-observation
condition and the 6 m condition using the recorded observation agreement.

The default run used 12 generated pairs. At 3 m, all pairs had identical
pre-crossing planner inputs for each fixed hint. The viable gap was taken
first in 12/24 unguided worlds, 24/24 with the correct hint, and 0/24 with
the wrong hint. Median paired distance changes versus unguided were
-8.44 m with the correct hint and +10.13 m with the wrong hint. At 6 m,
unguided rose to 19/24, correct guidance stayed at 24/24, and wrong guidance
rose to 11/24. All 144 drives arrived, with zero observed collisions under
these settings. See [`matched_gap.csv`](../results/crevice/matched_gap.csv).

The next comparisons are full demonstration versus single-point hint with
matched registration, followed by online DMP versus adaptive spline on a
heading-aware rover with the gap choice held fixed.
