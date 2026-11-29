# Re-using a human crevice manoeuvre

## The premise, and whether it holds

The study rests on a claim that had never been measured: that a rover meets a
hazard its own autonomy cannot handle, so a human is called in, and the
manoeuvre they drive is worth storing.

On the hazards recorded so far, the claim is false.

A local planner that sees only 3 m ahead reached the goal in **300 of 300
trials** across all five demonstrated layouts, five lateral start offsets and
three heading offsets each, at 0.91 to 1.15 times the distance of a planner
handed the entire map. Seeing further changed nothing because there was nothing
to discover.

The reason is geometric rather than incidental. A straight slit with free ends
is a convex obstacle, and a convex obstacle can always be rounded: there is no
local minimum for a limited-horizon planner to fall into. No human was ever
needed, so nothing was worth storing, and a method comparison on these layouts
would have put every method near 100% and separated nothing — the same tie the
earlier Freiburg disturbance study ran into, for the same underlying reason.

This is reported first because it is the result that reshaped the study.

## What the same run did show

The human and the planner do not agree about which way to go around.

| Demonstration | Human | Planner | Agree |
| --- | --- | --- | --- |
| 1 | R, L | R, R | 1/2 |
| 2 | L, L, L | R, R, R | 0/3 |
| 3 | L, L | R, L | 1/2 |
| 4 | R, L | R, L | 2/2 |
| 5 | R | R | 1/1 |

Five of ten. The planner also drives closer to the hazard than the human did:
0.13 m median clearance against 0.13 to 0.73 m.

So the demonstration carries a choice the map does not justify. If that choice
encodes something the sensor cannot see — loose regolith on one flank, a slope
limit, a comms line of sight — then a planner that reaches the goal around the
other end has not done the task, however good its success rate looks.

## A hazard that autonomy cannot simply round

A crack that runs past both walls cannot be rounded, only crossed at its neck.
Finding that neck is a search whose cost scales with the crack's length rather
than with the sensing horizon, which is the property free-ended slits lack.

Measured on necked cracks, 2.4 m neck, three start offsets, travel budget four
times the straight-line distance:

| Layout | Horizon | Optimistic | Conservative |
| --- | --- | --- | --- |
| one crack, neck at 25% | 3 m | 3/3 at 1.89x | 3/3 at 1.56x |
| one crack, neck at 70% | 3 m | 3/3 at 1.23x | 3/3 at 1.32x |
| one tilted crack, neck at 25% | 3 m | 3/3 at 1.93x | 1/3 |
| two cracks, necks 25% / 70% | 3 m | 3/3 at 1.50x | 1/3 |
| **two cracks, both necks at 22%** | **3 m** | **0/3** | **0/3** |
| two cracks, both necks at 22% | 5 m | 0/3 | 1/3 |

Two readings, and both belong in the report.

For most of these layouts it is a cost curve rather than a cliff. Autonomy
still arrives; it pays 1.2 to 1.9 times the distance to do it. On a rover,
distance is energy and sols, so a repeated 1.9x is a real cost even where it is
not a failure.

The last layout is the cliff. Two cracks whose necks sit on the same side
defeat both frontier assumptions at both horizons, every one of them running
out of travel budget rather than finding the second neck, while a planner
holding the whole map crosses in 22.7 m at 0.56 m clearance. Nothing is wrong
with the layout; the information to solve it simply is not available within the
sensing horizon. That is the regime a stored manoeuvre exists for, and it is
the one to record demonstrations on.

An earlier version of this table showed outright failure almost everywhere.
Those numbers came from a planner that gave up when occlusion sealed the goal
off instead of driving to a frontier to see more. Once it explores properly,
most of those failures become detours. The weaker claim is the true one.

## Methods under comparison

| Method | What it stores |
| --- | --- |
| `raw_waypoints` | the demonstrated coordinates, replayed as recorded |
| `anchored_waypoints` | the same path, rigidly placed at the new start pose |
| `local_astar` | nothing; plans from what the sensor has seen |
| `dmp_start_goal` | one DMP in the start-to-goal frame, Hoffmann coupling |
| `dmp_obstacle_frame` | one DMP per crevice, in that crevice's own frame |

`local_astar` is the control that answers whether the human was needed at all.
`dmp_obstacle_frame` exists because the Hoffmann coupling is symmetric in the
obstacle's normal: it pushes away from a crack but holds no opinion about where
along it to cross. The human's choice is not symmetric.

## Metrics

**Crossing offset.** Where the path crossed each crevice, in that crevice's own
frame, as a fraction of half-length. On a necked crack this is the entire task.
On a free-ended slit its sign is the side the human chose.

**Configuration distance.** How far a test layout sits from the demonstrated
one, combining start pose, crevice position, length and angle in metres. A
method that holds up as this grows is the only kind worth storing.

**Minimum clearance** and **distance driven against a planner with the full
map**, which bounds what any method could have achieved on that layout.

## Defects found and fixed

Each of these made a baseline look worse than it is, which is the direction of
error that flatters the thing being proposed.

**A necked crack modelled as a notch subtracted from one rectangle** gives a
signed distance that is wrong at the reflex corner where the cut meets the slit
face. A* routed through that corner and reported 0.03 m of clearance it did not
have. Two exact rectangles replace the subtraction, in the recorder as well, so
the geometry drawn is the geometry scored.

**The local planner tunnelled through thin obstacles.** Space behind a return
was unknown, unknown was free, and the inflated footprint of the near face did
not reach the far side of a 0.7 m slit. Marking that space occupied fixed it
and introduced something worse: one scan condemned the whole far field, so a
20 m sensor solved nothing while a 3 m sensor solved everything. The occlusion
band is now bounded at 1 m, and a test fails if a longer horizon ever loses a
solved case.

**The planner gave up instead of exploring** when occlusion sealed the goal off
from where it stood. It now drives to a frontier first and fails only when no
frontier remains. This is what turned most of the apparent outright failures
above into detours.

## What this does not establish

The world is planar, the rover is a disk, and the demonstrations are mouse
drags rather than driven trajectories, so nothing here speaks to wheel slip,
tip-over limits, or the difference between a path and a drivable path.

Localisation is exact. The earlier closed-loop ICP work measured what pose
error actually looks like under registration, and none of that is wired in
here yet; adding it can only make transfer harder.

The hazard family is one shape with a few parameters. A method tuned to
rectangular slits with a rectangular neck is not thereby a method for crevices.

## Reproducing

```bash
python src/crevice_autonomy_probe.py     # is a demonstration ever needed
python src/crevice_trap_probe.py         # on necked cracks, is it needed there
python src/crevice_transfer_study.py     # the five-method sweep
```
