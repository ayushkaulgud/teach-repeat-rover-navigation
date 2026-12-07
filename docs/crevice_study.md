# Re-using a human crevice manoeuvre

[Final presentation (PowerPoint)](FRI_Final_Project_Presentation_Revised.pptx) ·
[PDF](FRI_Final_Project_Presentation_Revised.pdf) ·
[10-minute speaker notes](FRI_Final_Project_Speaker_Notes.md)

For the final presentation, we reran all 120 cases of the paired retrieval
test at a 3 m sensing range and matched every field in the archived trial
rows. Unguided A* and similarity retrieval each chose the viable opening
first in 12 of 24 worlds. Supplying the correct opening raised that to 24 of
24. These are simulated paired worlds. The supplied-opening arm measures
the value of knowing the answer before driving.

```powershell
python src/crevice_retrieval_study.py --pairs 12 --horizons 3 --seed 20261130 --out results/crevice/retrieval_3m_check.csv
```

> The [benchmark audit](crevice_audit.md) found phantom obstacle points across
> the openings in the original obstacle-coupled DMP experiment. Treat those
> rates as historical. The audit also documents which route-choice and
> localization claims the archived runs can support.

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

## 5. The obstacle coupling is fine, and an earlier version of this section was a bug report

This section previously claimed that Hoffmann's coupling is harmful on a
hazard that has to be crossed rather than rounded, measuring deviations of
2.62 m and collisions on the layouts the demonstrations were drawn on. That
claim was wrong, and the cause was ours.

`Layout.obstacle_points()` sampled the perimeter of each crack as an unbroken
rectangle. It laid points straight across the openings and omitted the side
faces at the edges of each opening. The analytical signed-distance field was
correct throughout, so the collision checker, A\* and every guided arm were
unaffected. The point cloud has exactly one consumer, the coupling term, and
it was being asked to steer around walls that were not there. Sampling the
solid spans instead, which is what the collision checker already used, fixes
it. See the [benchmark audit](crevice_audit.md).

Re-measured on the layouts the demonstrations were drawn on, where a DMP
should reproduce its own demonstration, over all 31 single- and multi-neck
drawings:

| | deviation from the human path | drives reaching the goal |
| --- | --- | --- |
| DMP, no coupling | 0.05 m | 31/31 |
| DMP + Hoffmann coupling | 0.06 m | 31/31 |
| DMP in crevice frame, no coupling | 0.03 m | 31/31 |
| DMP in crevice frame + coupling | 0.04 m | 31/31 |

Coupling is close to a no-op here, which is the correct behaviour: a
demonstration replayed on its own layout has nothing to avoid. On perturbed
layouts, where the geometry has moved out from under the stored path, it
earns its keep. Over 160 perturbed configurations the coupled arm reached
133 goals against 84 for the uncoupled arm, with 50 cases only coupling
completed and one only the uncoupled arm completed.

Two things are worth separating here. The coupling term works, and it is not
this project's contribution: it is a reactive repulsion from geometry the
rover has already sensed, so it steers around obstacles and never decides
which opening to enter. Both of the sweeps above also hand it the complete
ground-truth obstacle cloud, which is the condition section 10 excludes.
It is reported as its own arm rather than folded into every DMP.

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
| DMP + Hoffmann coupling | 81%\* | not re-measured | 0.025\* |
| planner guided by replay | 95% | 40% | 0.022 |
| planner guided by start-goal DMP | 96% | 50% | 0.022 |
| planner guided by crevice DMP | 95% | 35% | 0.021 |

\* The coupled row was regenerated after the obstacle-cloud fix of section 5
and is not drawn from the same 2,214 trials as the rest of the table: it is a
matched-arm rerun over the same eight demonstrations at strengths 0, 0.3 and
0.6, 103 trials, reported here so no superseded figure is left standing. The
paired "where A\* alone failed" column needs the unguided arm on the identical
layouts and was not re-measured. See
[`transfer_singleneck_corrected_hoffmann.csv`](../results/crevice/transfer_singleneck_corrected_hoffmann.csv).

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

**The planner took the pocket on 30 of 60 layouts, 50%, 95% CI 38 to 62.** That
rate is a property of this generator and not of branching hazards: applying the
same measurement to the layouts the human demonstrations were drawn on gives
15%, not 50%, because the generator samples a wider spread of gap offsets and
pocket depths and starts the rover anywhere within 3 m of centre. Section 7
reconciles the two. On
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

## 7. On a hazard with a choice, the demonstration is what decides

Eighteen demonstrations on ten branching layouts, five layouts drawn more than
once. 2,106 trials on perturbed copies of them.

**What a human's own repeatability is.** Drawn two or three times on the same
layout, the crossing point varies by 0.0129 half-lengths pooled, from 0.0033 on
the steadiest layout to 0.0264 on the least. Every number below is read against
that, because an absolute crossing error means nothing without knowing how
close two runs of the same person are.

| method | reached the goal | picked the same neck | crossing error | against the human floor |
| --- | --- | --- | --- | --- |
| local A*, nothing stored | 100% | **83%** (CI 78-87) | 0.038 | 2.9x |
| planner guided by replay | 100% | 100% | 0.016 | **1.3x** |
| planner guided by start-goal DMP | 100% | 100% | 0.018 | 1.4x |
| planner guided by crevice DMP | 92% | 100% | 0.019 | 1.4x |
| replay, blind | 74% | 100% | 0.015 | 1.2x |
| DMP + Hoffmann coupling | 96% | 100% | 0.018 | 1.4x |

Everything that can reach the goal reaches it. What separates them is which
neck they take. **A planner with nothing stored takes a different neck from the
human on 9% of drives**, and every method that has the demonstration takes the
same one every time. When it does pick the same neck it crosses at about three
times the human's own repeatability, while a guided planner crosses at 1.3, which
is as close to the demonstration as the person is to themselves.

That 17% is the whole contribution, and it is a categorical failure rather than
a gradual one. The mean crossing error for the unguided planner is 0.116
against a median of 0.038, because the distribution is not a spread around the
right answer: it is mostly right with a tail of drives that went through the
wrong gap entirely.

The three guided arms are again indistinguishable, 1.3, 1.4 and 1.4. **Having
the demonstration is what matters; how it is stored is not.** That holds across
every experiment in this study.

### Why the unguided planner is at 83% and not 50%

A planner that cannot see past its horizon has no information about which gap
leads anywhere, so it ought to be guessing. It is not guessing. It takes
whichever gap lies nearer the straight line from its start to its goal,
deterministically, because that is the cheaper route through a map where
everything unseen is assumed free.

That choice is right most of the time here for a reason external to the
planner. The human could see the whole layout and picked a sensible route, and
a sensible route is usually a short one, so the human's gap and the
cheaper-looking gap coincide on most of these layouts.

Splitting the eighteen layouts on which gap looks cheaper separates the cases
completely:

| | layouts | planner takes the human's gap |
| --- | --- | --- |
| the cheaper-looking gap is the human's | 15 | 93% |
| the cheaper-looking gap is the dead end | 3 | **46%** |

On the layouts where the trap sits behind the attractive opening the planner is
at 46%, the coin flip it should always have been. Its 93% elsewhere measures
the correlation between short routes and good routes, not any ability to detect
a pocket.

**So the headline comparison is not 83% against 100%**, which averages over
layouts where the question is not hard. It is **46% against 100% on the layouts
where the question is hard**, and those were 3 of 18. The demonstration's value
is concentrated entirely in that minority and is near zero outside it.

This also explains the generator discrepancy from the other direction. A
generator that more often places the pocket behind the cheaper-looking gap
produces more hard layouts and a higher apparent benefit, so the rate at which
a benchmark produces hard layouts is the rate being reported.

## 7b. A choice to make and no idea where you are

Branching layouts driven with a drifting pose estimate, 486 drives. This is the
combination the Mars case actually describes and the only place both
difficulties are present at once.

Crossed the crack without touching it:

| method | 0 | 0.08 | 0.15 |
| --- | --- | --- | --- |
| local A*, nothing stored | 100% | 96% | **49%** (CI 37-60) |
| guided, world frame | 100% | 100% | **90%** (CI 81-95) |
| guided, re-anchored to the crack | 100% | 100% | 94% (CI 87-98) |

Collided with the crack: 31% unguided against 4% and 3% guided.

At the largest drift the stored manoeuvre takes safe crossings from half to
nine in ten and cuts collisions by a factor of eight. The two guided variants'
intervals overlap almost entirely, so the frame still does not matter; what
matters is that something told the rover which gap to aim for while its own
sense of position was failing.

## 8. A displaced start is not the hard part

The project began from the idea that a rover meeting the hazard from a
different pose would fail to replay what the human did. Held on its own, with
the crevice untouched and only the start moved:

| | 0 m | 0.5 m | 1 m | 2 m | 3 m |
| --- | --- | --- | --- | --- | --- |
| local A*, nothing stored | 100% | 95% | 100% | 97% | 100% |
| waypoint replay, blind | 100% | 100% | 100% | 100% | 97% |
| DMP crevice frame, blind | 100% | 95% | 75% | 52% | 37% |
| planner guided by replay | 100% | 100% | 100% | 100% | 100% |
| planner guided by crevice DMP | 100% | 100% | 100% | 98% | 98% |

Replay survives a 3 m displacement and a 40 degree turn. The premise was
wrong, and it matters which claim the study is making: the difficulty is the
hazard being different, not the approach being different.

The one method that does degrade is the blind crevice-frame DMP, from 100% to
37%, because it re-maps the whole manoeuvre through a frame derived from start
and goal, and a displaced start distorts it.

## 9. Pose uncertainty does not reward a cleverer frame

Every result above assumes the rover knows where it is. That assumption
quietly decides one of them: with exact pose a manoeuvre stored in world
coordinates and one stored against the hazard describe the same curve, so the
frame cannot matter, and on single-neck cracks it did not.

Drift moves the rover and the map it is building together, so the rover stays
correctly placed relative to everything it has observed and wrongly placed
relative to anything stored beforehand. The prediction was that re-anchoring a
manoeuvre to the observed crack would beat replaying it in world coordinates.

It does not. It is worse, and re-anchoring more often is monotonically worse:
at sigma 0.08 m per root metre, collisions over 32 drives were 6 never
re-anchoring, 8 every 2 m, 19 every metre.

Forcing pure offsets in each direction says why:

| pose error | along the crack | across the crack |
| --- | --- | --- |
| 0.2 m | 1/4 collided | 0/4 |
| 0.6 m | 2/4 collided | 0/4 |
| 0.8 m | 4/4 collided | 2/4 |

**The component that causes collisions is displacement along the crack**,
because that is how a rover misses the neck. Across the crack is nearly
harmless: the rover crosses a little to one side of where the human crossed.

And a crack line looks the same everywhere along itself. Fitting it recovers
the direction and the perpendicular offset, both of which are the harmless
part, and says nothing about position along the crack. The obstacle-centred
frame corrects the direction that does not matter and pays estimation noise to
do it.

Anchoring to the neck instead, a gap being the one feature that breaks the
symmetry, finds it on 88% of scans with 0.40 m median error, which is the same
size as the drift it was meant to cancel. No improvement.

So under pose uncertainty the answer is not a better frame, it is keeping a
planner in the loop that can see. The planner's own map is self-consistent
with its drifted belief, which is exactly why guidance survives drift where
open-loop replay does not. Over 600 drives on the eight crack demonstrations:

Crossed the crack without touching it, by drift in metres per root metre:

| method | 0 | 0.04 | 0.08 | 0.12 | 0.20 |
| --- | --- | --- | --- | --- | --- |
| local A*, nothing stored | 100% | 98% | 83% | 60% | 23% |
| guided, world frame | 100% | 98% | 100% | 92% | **54%** |
| guided, re-anchored to the crack | 100% | 100% | 100% | 90% | 44% |

Collided with the crack:

| method | 0 | 0.04 | 0.08 | 0.12 | 0.20 |
| --- | --- | --- | --- | --- | --- |
| local A*, nothing stored | 0% | 0% | 2% | 12% | 44% |
| guided, world frame | 0% | 0% | 0% | **0%** | 29% |
| guided, re-anchored to the crack | 0% | 0% | 0% | 2% | 40% |

Guidance is worth more as the rover's position gets worse, not less. At 0.12 it
takes safe crossings from 60 to 92 percent and collisions from 12 to zero; at
0.20 it more than doubles safe crossings. The stored manoeuvre is supplying the
thing drift destroys, which is a decision about where to cross, while the
planner's live map supplies the clearance.

Re-anchoring remains no better than the world frame and is slightly worse at
the largest drift, 44% against 54%, which is the same null as everywhere else
in this section.

Arrival at the goal collapses for every method, 100% down to 4% at 0.20,
because a rover that does not know where it is also does not know where the
goal is. No stored manoeuvre addresses that, which is why it is reported
separately rather than folded into one success number.

Two mechanisms were proposed before the forced-offset test settled this, and
both were wrong. One of them, that the scan sees the crack's near face rather
than its centreline, was a real defect and is fixed; it did not change the
outcome.

## 10. Similarity is not identity

Every guided arm above was handed a manoeuvre chosen with knowledge of which
opening was viable. That measures the worth of the information. It does not
measure teach-and-repeat, because nobody on Mars is standing by to say which
stored manoeuvre applies. This section makes the rover retrieve it.

**The worlds.** Paired fixtures: the two worlds in a pair share the start, the
goal, the barrier, both openings and the divider, and differ only in which side
carries the pocket roof, about 4.5 m beyond the barrier. Each pair passes an
independent footprint-inflated connectivity check for exactly one viable
opening per world. Both openings are the same width, because a width
difference would be an observable cue and every demonstration in the library
has equal openings, so the library could not have taught the rover to read one.
Twelve pairs, four sensing horizons, five arms, 480 drives. The demonstrations
were drawn on different layouts, so the worlds are held out with respect to
the library.

**The arms.** `none` is the scan-only planner. `revisit` gets a waypoint at the
viable opening, as a demonstration recorded on *this* hazard would supply.
`stale` gets one at the other opening, as a demonstration from a hazard that
looked alike but was not would supply. `retrieved` picks the nearest stored
demonstration by what the rover can measure of the barrier in front of it and
takes that human's crossing side. `gated` uses the retrieved hint only when the
match is close, and drives unguided otherwise.

Took the viable opening first, out of 24 worlds:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| nothing stored | 12 (CI 31-69) | 12 | 12 | 19 (CI 60-91) |
| retrieved by similarity | 12 | 12 | 12 | 18 |
| retrieved, confidence-gated | 12 | 12 | 12 | 19 |
| from a prior visit | **24** (CI 86-100) | **24** | **24** | **24** |
| from the wrong hazard | **0** (CI 0-14) | **0** | **0** | 11 |

**Retrieval by similarity is worth nothing, and it has to be.** It tracks the
unguided planner at every horizon. This is not a weak effect to be improved on
with better features: the two worlds of a pair are bit-identical in everything
the rover can measure, so any retrieval function returns the same answer in
both, and is therefore right in one and wrong in the other. Fifty per cent is a
ceiling, not an average. `tests/test_crevice_retrieval.py` asserts the identity
the argument rests on.

Taking a pair rather than a drive as the unit makes the same point without any
statistics. Getting both worlds of a pair right means answering differently in
two worlds that look the same, so only identity can do it:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| nothing stored | 0/12 | 0/12 | 0/12 | 7/12 |
| retrieved by similarity | 0/12 | 0/12 | 0/12 | 6/12 |
| from a prior visit | **12/12** | **12/12** | **12/12** | **12/12** |

**Stored information and sensing range are exchangeable, at a rate.** Median
travel against the unguided run of the same world:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| from a prior visit | **-10.87 m** | -8.44 m | -6.84 m | -1.30 m |
| from the wrong hazard | +10.25 m | +10.13 m | +8.55 m | +3.57 m |

A demonstration is worth 10.9 m of driving to a rover that sees 2 m and 1.3 m
to one that sees 6 m. That decay is the scope condition for this whole study:
a stored manoeuvre pays for itself in proportion to what the rover cannot see,
and a sensor that reaches past the hazard makes it nearly worthless.

The same curve bounds the damage. A wrong manoeuvre costs 10.3 m at 2 m of
sensing and 3.6 m at 6 m, because sensing is also what lets the planner refuse
bad guidance. The guide is an additive cost on cells that are already passable,
never a constraint, so the planner can overrule it: it never did below 6 m, and
at 6 m it overrode the stale hint on 11 of 24 drives. Below about 4 m the rover
is committed to whatever it was told.

**The median hides the shape of the retrieved arm, and the shape is the
warning.** At 2 m its median is -0.51 m, which reads as harmless. The
distribution is not: ten worlds saved a median 20.95 m and ten cost a median
19.57 m. Retrieval by similarity is not a small steady cost, it is a coin flip
with twenty-metre stakes.

**Nothing collided.** All 480 drives reached the goal with zero collisions in
every arm, including the deliberately wrong one. Consistent with sections 6 and
7: bad guidance costs distance, not safety, because it cannot make a blocked
cell passable.

**The gate is the deployable part.** It opened on 0 of 96 drives, because the
median match sat 2.07 pooled standard deviations from the nearest stored
demonstration. It recovers the unguided baseline exactly and avoids the stale
penalty entirely. Store the manoeuvre, and refuse to use it unless the match is
close.

Three caveats, none of which the bound depends on. The retriever is degenerate:
it returned the left opening on every one of the 96 drives, selecting only
demonstrations 1 and 12, because the library is 13 left-crossers to 5. So this
run does not independently show that a *good* retriever would also fail; the
identity argument shows that, and the run illustrates it. Retrieval is given
idealized measurement of the barrier, which is generous by design, so a null
here is about the information in a stored manoeuvre rather than about feature
extraction. And these fixtures share a generator and seed with the paired
hidden-exit benchmark in the [audit](crevice_audit.md), so the exact agreement
of the two unguided arms (12/24 at 3 m, 19/24 at 6 m) is a check that this
reimplementation is faithful, not an independent replication.

**What this changes about the claim.** Teach-and-repeat here buys a return to a
hazard the rover has already been taught on. It does not buy generalisation to
a hazard that merely resembles one, and on this family of hazards no amount of
feature engineering will make it. The open problem is not better matching. It
is giving the rover a way to know it is at the same place, or a confidence
check honest enough to refuse when it cannot tell.

## 11. When is a human worth calling?

Everything above has a bound it cannot escape: the hidden thing is geometry,
and geometry stops being hidden once the sensor reaches past it. That is why a
stored manoeuvre fell from 10.9 m of value at a 2 m horizon to 1.3 m at 6 m.
Read strictly, the finding is about sensor technology.

Soft ground is not geometry. Loose regolith and a crust that bears no load
return a clean flat surface at any range. `SoftGround` is kept out of the
signed-distance field entirely, so the sensor cannot report it at 2 m or at
20 m, and a test asserts the believed grids are bit-identical with and without
it. Spirit ended its mission on ground that looked drivable.

And it forces the comparison to be fair. If a human avoids a trap because they
saw it from orbit, and the planner gets only its own sensor, then any win is
the information and not the judgment. So the planner is handed the same map.
This is not a straw arm: ground teams build hazard maps from orbital imagery
and upload keep-out zones and waypoints, and onboard autonomy plans locally
inside them. The real question in the field is never human or rover, it is how
much human, and where.

**The arms are a ladder of terrain knowledge**, not a human against a
handicapped robot. `blind` has the range sensor alone. `orbital` adds an
imperfect overhead map as cost. `orbital_strict` asserts the same map as
no-go. `oracle` is a route from perfect knowledge, and is called an oracle
because that is what it is: A\* searching the footprint-inflated truth, which
no human drew and which recognises nothing. `oracle_orbital` carries both.

### An imperfect map closes most of the gap

24 worlds, 3 m sensor, 1 m orbital cells, per-cell recall 0.80 delivering 0.55
on the ground:

| arm | reached the goal | gap to perfect closed |
| --- | --- | --- |
| sensor only | 7/24 | |
| + map, as cost | **22/24** | **88%** |
| + map, as keep-out | 13/24 | 35% |
| + perfect knowledge | 24/24 | |
| + perfect knowledge and map | 24/24 | 100% |

This argues against storing manoeuvres, and it is the most useful thing here.
An overhead map that is wrong about nearly half the ground still recovers 88%
of what perfect knowledge is worth. **Where an orbital map exists and is
registered, the engineering answer is to upload it, not to call an operator.**

### Use the map as cost, never as a keep-out

The strict arm is not merely worse, it fails in two opposite ways and no cell
size escapes both:

| orbital cell | reached | wandered, no route left | bogged in a trap |
| --- | --- | --- | --- |
| 0.25 m | **0/48** | **48/48** | 0/48 |
| 1 m | 21/48 | 21/48 | 6/48 |
| 2 m | 23/48 | 4/48 | 21/48 |

At fine resolution a 5% false-positive rate scatters hundreds of flags, each
inflated by the rover footprint, and the world becomes impassable: not one
drive in 48 reached the goal and not one bogged down, because none of them got
anywhere. At coarse resolution the flags miss the traps instead and the rover
drives into them. The soft-cost arm never fails this way at any setting,
because a cost is a preference and a keep-out is a claim.

### Registration error erodes the map to worthless

One fixed map, shifted, 16 worlds:

| offset | measured recall | gap closed, as cost | with perfect knowledge too |
| --- | --- | --- | --- |
| 0 m | 0.53 | 92% | 100% |
| 1 m | 0.30 | 67% | 83% |
| 2 m | 0.09 | 25% | 50% |
| 4 m | 0.06 | **0%** | 58% |

By 4 m the map is worth nothing. An earlier version of this section said it
became *worse* than nothing, with the soft-cost arm falling below the blind
baseline. That was an artefact of resampling the map at every offset instead
of shifting one map, and it does not survive the fix: across every offset and
every resolution tested, the soft-cost arm is never below blind.

What does survive is sharper. A misregistered map **corrupts good guidance**:
the oracle route alone reaches 16/16 at every offset, and adding a map 2 m out
of true drops it to 10/16. A prior that is wrong about where things are can
pull a correct route into a trap.

### A bigger sensor does not recover ground that is not a shape

16 worlds, same map at every horizon:

| sensor | sensor only | + map | perfect |
| --- | --- | --- | --- |
| 2 m | 4/16 | 15/16 | 16/16 |
| 3 m | 4/16 | 15/16 | 16/16 |
| 4 m | 6/16 | 15/16 | 16/16 |
| 6 m | 6/16 | 15/16 | 16/16 |

The gap narrows by two worlds of sixteen across a tripling of sensor range,
against the 88% of its value that hidden geometry lost over the same range.
Per world, the drive changes with horizon in 7 of 16 and the outcome in 2: the
nine that do not change are the short drives, 1.8 to 4.6 m, where the trap
sits on the direct route and the rover bogs down at the identical point at
every horizon.

An earlier run of this reported the gap as perfectly flat, which was
vacuous: the worlds had no hard geometry at all, so a longer sensor had
nothing to discover and the drives came out byte-identical. The worlds now
carry rock, so sensing has something to do, and the claim can fail.

### The decision rule

Stated as a rule rather than a result:

1. **A wrong guess that costs distance is not worth a human.** The detour
   shrinks as the sensor improves, and an orbital map closes most of what is
   left.
2. **A wrong guess that cannot be undone is.** Bogging down ends the mission,
   no sensor range prevents it, and the rover is worth far more than operator
   time, so any credible chance of an unrecoverable outcome justifies the call.
3. **An unregistered map is the dangerous case, not the useless one.** Beyond
   a couple of metres of offset it stops helping, and in combination with a
   good route it actively harms.
4. **Never hand autonomy a thresholded hazard map.** Give it a cost.

What this does not answer is the question that would make it operational:
whether orbital imagery alone can tell which regime a site is in. That needs
real imagery rather than a model of it, and is the next phase rather than a
result here.

## 12. Defects found, and what each one cost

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

## 13. What this does not establish

The world is planar, the rover is a disk, and the demonstrations are mouse
drags rather than driven trajectories, so nothing here speaks to wheel slip,
tip-over limits, or the difference between a path and a drivable path.

Localisation is exact. The closed-loop ICP work measured what pose error
actually looks like under registration and none of it is wired in here; adding
it can only make transfer harder.

Recognising that a new hazard resembles a stored one is measured in section 10
rather than assumed, and it is where this approach stops. Resemblance is not
the thing that needs recognising: on a hazard whose viable route is hidden,
two worlds can resemble each other perfectly and want opposite answers. What
is still missing is a way for the rover to establish that it is at the *same*
hazard, which is a place-recognition problem this study does not touch, and a
confidence measure honest enough to decline when it cannot. The gate in
section 10 is the crudest possible version of the second, and it works only
because the test worlds are far from everything in the library.

The hazard family is rectangular slits with rectangular necks. A method that
works on those is not thereby a method for crevices.

## Reproducing

```bash
python src/crevice_autonomy_probe.py      # is a demonstration ever needed
python src/crevice_trap_probe.py          # on necked cracks, is it needed there
python src/crevice_transfer_study.py --only-necked   # nine arms, blind and guided
python src/crevice_branching_study.py     # how often the planner takes the pocket
python src/crevice_start_study.py         # start moved, hazard held fixed
python src/crevice_localisation_study.py  # drifting pose
python src/crevice_matched_gap_study.py   # paired worlds, one hidden exit each
python src/crevice_retrieval_study.py     # retrieve the manoeuvre, don't be told it
python src/crevice_terrain_study.py --mode ladder   # terrain no sensor can see
python src/crevice_terrain_visuals.py     # the terrain figure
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
