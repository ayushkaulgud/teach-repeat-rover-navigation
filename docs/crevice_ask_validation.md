# Inspecting a sealed crevice before crossing

This follow-up uses generated planar layouts and simulated range scans. It
does not use the Freiburg recording. Each paired fixture holds the approach,
start, and two openings fixed and moves the sealed pocket to the opposite
side. These are controlled simulation trials, not outdoor observations.

The original run was withdrawn because the roof failed to seal the pocket.
The generator now checks connectivity for each candidate with the rover
footprint included. It also checks that the start cannot see the roof, the
closed passage produces obstacle returns from its mouth, and the open
passage does not produce those returns at its mouth.

The corrected inspection code checks direct returns inside the opening's
central strip beyond the barrier. The previous count included nearby divider
and occluded cells and could mark both openings blocked. The two-look policy
can now visit the second opening after an inconclusive first scan. The
inspection poses come from the known approach geometry shared by the paired
layouts. The inspection policies do not use the hidden pocket side.

| Policy | Decision |
| --- | --- |
| Local A* | Plan and replan toward the goal without a separate inspection. |
| Inspect once | Check the near opening, then commit to it if the scan has no blocking return or favor the other opening if it does. |
| Inspect as needed | Check the near opening and, if inconclusive, check the far one before committing. |
| Known viable opening | Give the correct opening to the planner as a guide. This is an upper bound on route information. |

The first crossing is scored separately from eventual arrival. The rover
can realize that an opening leads into a pocket and backtrack to the other
opening. In this case a completion rate alone hides the cost of the detour.

## Results

The seeded sweep ran four policies on each of 32 layouts from 16 fixture
pairs, for 128 simulated drives. Every policy eventually reached the goal.

| Policy | Viable opening first | Median distance | Median distance change vs. local A* on the same layout |
| --- | ---: | ---: | ---: |
| Local A* | 31/32 | 16.50 m | Reference |
| Inspect once | 32/32 | 16.64 m | +0.75 m |
| Inspect as needed | 32/32 | 22.69 m | +5.92 m |
| Known viable opening | 32/32 | 13.85 m | -2.38 m |

The first inspection corrected one initial opening choice. It also added
distance in enough cases that the median change was an increase. Inspection
as needed visited the far mouth on 16 of 32 layouts and added more travel.
The known-opening policy shows the value of having that information before
driving. These measurements are specific to the selected fixture geometry.

[Trial data](../results/crevice/ask_sealed.csv) includes both inspection count
and first opening for each drive.

## Reproduce

```powershell
python src/crevice_ask_study.py --pairs 16 --horizons 3 --seed 20261202 --out results/crevice/ask_sealed.csv
python -m pytest -q tests/test_crevice_audit.py
```

The regression tests check that both fixtures have exactly one viable opening,
the blocked passage gives a distinctive mouth scan, and the two-look policy
really visits the far mouth when the near one is open.

The fixture intentionally makes the hidden difference visible from a known
inspection position. These trials do not validate automatic recognition of
new openings, active perception on outdoor terrain, or a general policy for
deciding whether to ask for human help.
