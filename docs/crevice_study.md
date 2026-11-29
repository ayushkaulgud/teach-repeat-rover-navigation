# Re-using a human crevice manoeuvre

A rover driving itself meets a hazard its autonomy cannot handle. A human
teleoperates it through. The next time it meets something similar, it should
re-use what the human did instead of calling for another human.

Every clause of that sentence turned out to be a claim worth measuring, and
three of them failed. What follows is in the order the measurements happened,
because the order is the argument.

## 1. Is a demonstration ever needed?

A local planner seeing 3 m ahead reached the goal in **300 of 300 trials**
across five demonstrated layouts, five lateral start offsets and three heading
offsets each, at 0.91 to 1.15 times the distance of a planner handed the whole
map. Seeing 20 m ahead changed nothing, because there was nothing to discover.

A straight slit with free ends is convex, and a convex obstacle can always be
rounded. There is no local minimum to trap a limited-horizon planner. No human
was needed on any of these layouts, so nothing on them was worth storing.

A method comparison here would have put every method near 100% and separated
nothing.

## 2. Does the human at least do something different?

Yes, and this is what kept the study alive. Comparing which end of each crevice
the human rounded against which end the planner chose: **five of ten agree.**
The planner also drives closer to the hazard, 0.13 m median clearance against
the human's 0.13 to 0.73 m.

So the demonstration carries a choice the map does not justify. If that choice
encodes something the sensor cannot see, a planner that reaches the goal around
the other end has not done the task however good its success rate looks.

## 3. A hazard that cannot be rounded

A crack running past both walls can only be crossed at its neck. Finding that
neck is a search whose cost scales with the crack's length rather than with the
sensing horizon.

| Layout, 3 m horizon | Optimistic | Conservative |
| --- | --- | --- |
| one crack, neck at 25% | 3/3 at 1.89x | 3/3 at 1.56x |
| one crack, neck at 70% | 3/3 at 1.23x | 3/3 at 1.32x |
| one tilted crack, neck at 25% | 3/3 at 1.93x | 1/3 |
| two cracks, necks 25% / 70% | 3/3 at 1.50x | 1/3 |
| **two cracks, both necks at 22%** | **0/3** | **0/3** |

Mostly a cost curve rather than a cliff: autonomy arrives, paying 1.2 to 1.9
times the distance. Distance is energy and sols, so a repeated 1.9x is a real
cost. The last row is the cliff, and it is the only one that survived a
correction to the planner described in section 7.

## 4. Replaying a stored path blind loses to autonomy

Eight demonstrations were recorded on necked cracks. Replaying them open-loop
loses to a local planner on every one.

| demo (neck positions) | local A* | waypoint replay | DMP start-goal | DMP crevice frame |
| --- | --- | --- | --- | --- |
| 1 (+0.19, -0.01) | 15/15 | 7/15 | 7/15 | 6/15 |
| 2 (-0.66) | 15/15 | 13/15 | 10/15 | 13/15 |
| 3 (-0.01, -0.03, -0.08) | 12/15 | 5/15 | 6/15 | 4/15 |
| 4 (+0.78, +0.52) | 11/15 | 10/15 | 11/15 | 12/15 |
| 5 (+0.42, +0.12) | 15/15 | 8/15 | 7/15 | 7/15 |
| 11 (-0.54) | 14/15 | 10/15 | 10/15 | 10/15 |
| 12 (-0.09, -0.18) | 15/15 | 13/15 | 13/15 | 13/15 |
| 13 (-0.07, -0.14) | 15/15 | 6/15 | 6/15 | 5/15 |

The controller is not at fault: tracking error is 0.05 to 0.2 m. The stored
reference itself ends up inside the crack once the hazard moves. A 2 m neck
leaves about 0.5 m of margin, and a few degrees of crack rotation turns the
crossing oblique enough to clip a corner. Frame choice showed nothing because
everything failed for that one geometric reason.

The design was wrong, not the result. A stored path replayed open-loop was
being measured against a planner with a live sensor, which is not what any
teach-and-repeat system does and asks the demonstration to steer around
centimetres.

## 5. The standard obstacle coupling is worse than nothing here

Measured on the layouts the demonstrations were drawn on, where a DMP should
reproduce its own demonstration:

| | deviation from the human path | drive |
| --- | --- | --- |
| DMP, no coupling | 0.10 m | reaches the goal |
| DMP + Hoffmann coupling | 2.62 m | collides |
| DMP in crevice frame, no coupling | 0.10 m | reaches the goal |
| DMP in crevice frame + coupling | 1.60 m | collides |

The fit is fine. Hoffmann's velocity-dependent steering turns away from
whatever it approaches, which is what rounding an obstacle requires and the
opposite of what threading a gap requires: inside a neck it is pushed off both
cut faces and shoved out along the crack. On a hazard that must be crossed
rather than rounded, the coupling term everyone cites is not a refinement, it
is harmful. It is reported as its own arm rather than folded into every DMP,
which would have charged this to the DMP.

## 6. Guiding a planner that can still see

A stored path now contributes a cost penalty for straying from it, inside the
same local planner. It can never make a blocked cell passable, so it cannot
lead the rover into a crack. Where the map offers several ways through, the
planner prefers the one demonstrated. Sensing handles the centimetres; the
demonstration carries which way.

Over 2,214 trials on 246 perturbed layouts drawn from the eight single-neck
demonstrations:

| method | reached the goal | where A* alone failed | crossing error |
| --- | --- | --- | --- |
| local A*, nothing stored | 92% | 0% | 0.037 |
| replay, blind | 39% | 15% | 0.014 |
| DMP crevice frame, blind | 40% | 15% | 0.010 |
| DMP + Hoffmann coupling | 0% | 0% | - |
| planner guided by replay | 95% | 40% | 0.022 |
| planner guided by start-goal DMP | 96% | 50% | 0.022 |
| planner guided by crevice DMP | 95% | 35% | 0.021 |

Two things in that table.

Guidance costs nothing and recovers something. Where the planner already
succeeds it still succeeds, and **on the 20 layouts where it failed by itself,
being guided recovered 35 to 50%.** It also crosses closer to where the human
crossed, 0.021 against 0.037, though both are small.

And the three guided arms are indistinguishable: 95, 96, 95 percent, crossing
error 0.022, 0.022, 0.021. **A crack with one neck poses no question.** There
is one way through, a planner that can see finds it, and which frame the
manoeuvre was stored in cannot matter when there is only one answer to give. A
demonstration can only pay for itself where a choice exists.

So the hazard changed again. A branching fissure is one crack with two necks
and, behind one of them, a pocket closed by a branch along the top and another
down its side. From below the crack both necks look equally good.

On 60 layouts produced by the generator without tuning, 3 m horizon, guided by
the route a planner holding the whole map would take:

| distance driven, against feasible | median | p90 | worst |
| --- | --- | --- | --- |
| planner alone | 1.16x | 2.33x | 2.70x |
| guided | 0.98x | 0.99x | 0.99x |

**The planner took the pocket on 30 of 60 layouts, 50%, 95% CI 38 to 62.** On
those, driving fell from 2.10x feasible to 0.98x, a saving of 53%. On the other
half the planner chose correctly and the demonstration was dead weight.

Both reached the goal on all 60, so this is a cost result and not a success
result. The travel budget is four times the straight-line distance and the
worst detour was 2.70x, which fits inside it. A deeper pocket would turn some
of these into outright failures; that is a knob and it has not been turned.

An earlier run of ten layouts put the rate at 3 of 10. Fifty percent is the
figure from 60 and the two agree inside the interval.

The generator is deliberately left neutral: how often the planner chooses wrong
is the result, so arranging for it would be arranging the answer.

### Would a better sensor make this moot?

The obvious objection. The same 60 layouts driven at three horizons:

| sensing horizon | took the pocket | median | p90 |
| --- | --- | --- | --- |
| 3 m | 30/60, 50%, CI 38-62 | 1.16x | 2.33x |
| 5 m | 36/60, 60%, CI 47-71 | 1.40x | 1.84x |
| 8 m | 26/56, 46%, CI 34-59 | 1.16x | 1.45x |

**Seeing further does not stop the planner choosing wrong.** The rate is flat
across a horizon that nearly triples, and the three intervals overlap. What
falls is the price of being wrong: the 90th percentile detour drops from 2.33x
to 1.45x, because the rover discovers its mistake earlier and backs out sooner.

That is worth stating precisely, because it says what kind of error this is.
Taking the pocket is a decision error, not a perception error. What the rover
needs at the moment it commits is not a longer range but the knowledge that
this neck does not lead anywhere, and that knowledge is not in the scan from
where it is standing at any of these ranges. It is in the demonstration.

Four of the sixty drives failed outright at the 8 m horizon and none did at
3 m, which is a small number on a sample of sixty and is not read here as a
finding.

## 7. On a hazard with a choice, the frame is what carries the intent

Six synthetic demonstrations were made on branching fissures by taking the
route a full-map planner would drive, so these are not human demonstrations and
the section is a pipeline result rather than a finding about people. On 39
perturbed layouts:

| method | reached the goal | crossing error |
| --- | --- | --- |
| local A*, nothing stored | 100% | 0.162 |
| planner guided by replay | 100% | 0.088 |
| planner guided by start-goal DMP | 100% | 0.096 |
| **planner guided by crevice-frame DMP** | 92% | **0.030** |
| DMP crevice frame, blind | 56% | 0.021 |

Everything reaches the goal. What separates them is whether they reach it the
way they were shown: the planner on its own crosses five times further from the
demonstrated crossing point than the crevice-frame guide does, because it
crosses at whichever neck is cheaper from where it happens to be standing.

That is the shape of the claim this study can support. Not that a stored
manoeuvre gets the rover through more often, because usually the planner
manages. That it gets the rover through **the way the human chose**, and that
the choice survives the hazard moving only when the manoeuvre is stored in the
hazard's own frame.

Whether a human demonstration does as well as this synthetic one is open, and
is the next thing to measure.

## 8. Defects found, and what each one cost

Each made a baseline look worse than it is, which is the direction of error
that flatters whatever is being proposed.

**A necked crack modelled as a notch subtracted from one rectangle** gives a
signed distance that is wrong at the reflex corner where the cut meets the slit
face. A* routed through that corner and reported 0.03 m of clearance it did not
have. Two exact rectangles replace the subtraction, in the recorder too, so the
geometry drawn is the geometry scored.

**The local planner tunnelled through thin obstacles**, because space behind a
return was unknown and unknown was free. Marking it occupied fixed that and
introduced something worse: one scan condemned the whole far field, so a 20 m
sensor solved nothing while a 3 m sensor solved everything. The occlusion band
is bounded at 1 m, and a test fails if a longer horizon ever loses a solved
case again.

**The planner gave up instead of exploring** when occlusion sealed the goal off
from where it stood. It now drives to a frontier first. This turned most of the
apparent outright failures in section 3 into detours, and the table there is
the corrected one.

**The frontier search cost up to forty A\* passes per replan**, making one hard
drive take a minute. One connected-component pass replaces it, six times faster
with the same outcomes.

**The sweep wrote its CSV only at the end.** It now checkpoints after every
demonstration, which is the failure that already cost an hour of completed work
earlier in this project.

## 9. What this does not establish

The world is planar, the rover is a disk, and the demonstrations are mouse
drags rather than driven trajectories, so nothing here speaks to wheel slip,
tip-over limits, or the difference between a path and a drivable path.

Localisation is exact. The closed-loop ICP work measured what pose error
actually looks like under registration and none of it is wired in here; adding
it can only make transfer harder.

Recognising that a new hazard resembles a stored one is assumed, not solved.
Every trial is told which demonstration applies.

The hazard family is rectangular slits with rectangular necks. A method that
works on those is not thereby a method for crevices.

## Reproducing

```bash
python src/crevice_autonomy_probe.py      # is a demonstration ever needed
python src/crevice_trap_probe.py          # on necked cracks, is it needed there
python src/crevice_transfer_study.py --only-necked   # nine arms, blind and guided
python src/crevice_branching_study.py     # how often the planner takes the pocket
python src/crevice_summary.py             # the tables above
python src/crevice_visuals.py             # the figures
```

## References

1. A. J. Ijspeert, J. Nakanishi, H. Hoffmann, P. Pastor and S. Schaal,
   "Dynamical movement primitives: learning attractor models for motor
   behaviors," *Neural Computation*, vol. 25, no. 2, pp. 328-373, 2013.
2. H. Hoffmann, P. Pastor, D.-H. Park and S. Schaal, "Biologically-inspired
   dynamical systems for movement generation: automatic real-time goal
   adaptation and obstacle avoidance," *IEEE ICRA*, pp. 2587-2592, 2009.
3. P. Furgale and T. D. Barfoot, "Visual teach and repeat for long-range rover
   autonomy," *Journal of Field Robotics*, vol. 27, no. 5, pp. 534-560, 2010.
4. P. J. Besl and N. D. McKay, "A method for registration of 3-D shapes,"
   *IEEE TPAMI*, vol. 14, no. 2, pp. 239-256, 1992.
