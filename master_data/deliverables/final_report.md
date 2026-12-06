# Teach-and-Repeat Crevice Crossing

## When is a stored human manoeuvre worth having?

Nov 29, 2026 · @Ayush Kaulgud · UT Austin FRI, Space and Robotics

A rover that plans locally and a rover replaying a stored human manoeuvre both reach the goal on a crevice field; what separates them is that the planner crosses at a different gap from the human on 9% of drives, and a gap that leads nowhere costs it twice the driving or a collision. The demonstration supplies a decision, not a trajectory, and how that decision is stored turns out not to matter.

## The problem

A rover driving itself meets a hazard its autonomy cannot handle. A human teleoperates it through. The next time it meets something similar, it should re-use what the human did rather than wait for another human.

On Mars that wait is expensive. A round trip of commands costs hours, a sol of driving is a scarce resource, and the rover has no GPS: it knows where it is by integrating wheel odometry and correcting against terrain it recognises, so its estimate drifts between corrections. Current practice is visual teach-and-repeat, which stores a route and the imagery needed to relocalise along it. The teach phase builds a map. It does not capture the motion.

That gap is the opening this project works in, and every clause of the opening sentence above turned out to be a claim worth measuring rather than an assumption worth building on. Three of them failed:

- The hazard has to be one autonomy genuinely cannot handle.
- The stored manoeuvre has to beat what the rover would have done alone.
- The thing being re-used has to survive the hazard not being identical, the approach not being identical, and the rover not being sure where it is.

The study below tests each in that order, and reports the failures, because the failures are what determined what the surviving claim could be.

## Related work

**Visual teach-and-repeat** (Furgale and Barfoot, 2010) drives a route taught once, relocalising against imagery stored during the teach pass. It is the closest deployed analogue to what this project does, and the difference is what motivates it: the teach phase records where the route went, not how the operator drove it. A route is a sequence of places. A manoeuvre is a decision.

**Dynamic movement primitives** (Ijspeert et al., 2013) encode a demonstrated trajectory as a goal attractor plus a learned forcing term in a start-to-goal frame, so the same shape can be replayed to a new start and goal. They are the standard way to store a demonstrated motion rather than a path.

**The Hoffmann obstacle coupling** (Hoffmann et al., 2009) adds a velocity-dependent steering term that turns a DMP away from obstacles. It is cited in most DMP work that touches obstacles. An earlier version of this report claimed, as one of the project's results, that it is actively harmful on a hazard that must be crossed rather than rounded. **That claim has been withdrawn.** It was an artefact of our own obstacle sampling rather than a property of the coupling, and the corrected measurement appears below.

**ICP registration** (Besl and McKay, 1992) is how a rover corrects a drifting pose against a stored map. Earlier work in this project measured it directly in simulation: roughly 0.10 m error while it holds lock, a capture radius near 0.5 m, and a failure branch past 1 m when it loses lock. Those numbers set the scale of the drift modelled here.

## Method

### The hazard

A 20 m by 14 m plane, a rover modelled as a disk of radius 0.42 m, and crevices modelled as rotated rectangles. Three families were used, and the progression between them is a result rather than a design choice:

| family | what it is | can a planner handle it alone |
| --- | --- | --- |
| free-ended slits | a slit the rover can walk around | always |
| necked cracks | a crack running past both walls, crossable only at a gap | yes, but there is only one gap, so nothing is decided |
| branching fissures | one crack with two gaps, one opening into a closed pocket | not reliably: both gaps look alike from below |

Clearance is the signed distance from the rover's centre to the nearest obstacle surface minus its radius, so a collision is a single comparison against zero and every method is scored on the same geometry. A necked crack is modelled as two rectangles rather than one rectangle with a notch subtracted, because the subtraction gives a wrong distance at the reflex corner where the cut meets the slit face, and a planner routing through that corner reports clearance it does not have.

### The demonstrations

A browser tool draws the layout and records a human dragging a path through it, refusing to save a drag that clips a crevice. Eighteen demonstrations were recorded on ten branching layouts. Five layouts were drawn more than once, which supplies the repeatability floor described below.

### The methods compared

Nine arms, in three groups.

1. **Nothing stored.** A local planner with a 3 m sensing horizon, replanning as it drives, treating unobserved space as free and space behind a return as occupied up to 1 m.
2. **Stored and replayed open-loop.** Raw waypoints, waypoints rigidly anchored to the new start pose, a DMP in the start-to-goal frame, the same DMP with the Hoffmann coupling, and a DMP fitted per crevice in that crevice's own length-normalised frame.
3. **Stored and used to bias the planner.** The same three stored forms, each contributing a cost penalty for straying from it inside the local planner. The penalty can never make a blocked cell passable, so it cannot steer the rover into a crevice; where the map offers several ways through, it prefers the one demonstrated.

The third group exists because the second is not what any teach-and-repeat system does. Comparing a path replayed blind against a planner with a live sensor asks the demonstration to steer around centimetres, which is not the job it can do.

### How a demonstration guides the planner

This is the algorithmic change the study rests on, so it is specified rather than described.

**1. The planner generates its own candidate motions from live sensing.** At each replan the rover casts a planar scan from its current pose, writes returns into an occupancy grid at its believed pose, inflates every observed obstacle by the body radius, and searches that grid with eight-connected A\*. Unobserved cells are traversable; cells within 1 m behind a return are not.

**2. The stored demonstration is transformed into the current environment.** For a world-frame guide the stored polyline is used as it stands. For a crevice-frame manoeuvre it is first mapped through the frame of the crevice it was demonstrated against and back out through the corresponding crevice in the new layout, so a manoeuvre recorded on a crack of one length and angle is expressed against a crack of another.

**3. Candidates nearer the demonstrated route pay less.** The transformed guide is rasterised onto the same grid and a Euclidean distance transform gives every cell its distance *d* to the nearest point on it. Each cell then carries an additive search penalty

```latex
c(x) = w\left(1 - e^{-d(x)/\lambda}\right), \qquad w = 3,\ \lambda = 1.5\,\mathrm{m}
```

which A\* adds to the step cost. Cells on the demonstrated route pay nothing, cells far from it pay at most *w*, and the penalty saturates, so a distant alternative is not penalised without limit.

**4. Obstacle avoidance stays authoritative.** The penalty is finite and non-negative and is added only to the cost of cells that are already traversable. It never alters the passable set, so no value of *w* can make the planner enter an observed obstacle. The demonstration can change which of several safe routes is chosen; it cannot make an unsafe one available.

The consequence is a division of labour. The demonstration supplies a decision that is not recoverable from the sensing horizon, which gap to aim for. The planner supplies the clearance, continuously, from what it can currently see. That division is also why guidance survives pose drift: drift corrupts the rover's idea of where things are in the world, but its map and its belief drift together, so the clearance half of the job keeps working while the decision half is exactly what has been lost.

### Metrics

**Crossing offset** is where a path crossed a crevice, measured in that crevice's own frame as a fraction of its half-length. On a crack with gaps it is which gap was taken and where within it. Only crevices with a gap are counted: on a branching fissure the pocket's lid and side wall are obstacles the rover goes around, and a path passing beyond one of their ends still registers a crossing of the infinite line through it, at values that mean nothing.

**The human repeatability floor** is what makes that metric readable. Drawn two or three times on the same layout, the same person's crossing point varies by 0.0129 half-lengths pooled, ranging from 0.0033 on the steadiest layout to 0.0264 on the least. Every crossing error below is quoted against that number, because an absolute error means nothing without knowing how close two runs of the same human are to each other.

**Distance driven** is reported against a planner holding the whole map, which bounds what any method could have achieved on that layout.

**Pose drift** is a random walk in each axis, growing as the square root of distance driven. The rover's map is written at its believed pose, so a drifted rover builds a map that is wrong in world coordinates but internally consistent with its own belief.

## Three premises that failed

These are reported before the main result because they determined what the main result could be.

### A convex hazard needs no demonstration

A local planner seeing 3 m ahead reached the goal in **300 of 300 trials** across five demonstrated layouts, five lateral start offsets and three heading offsets each, at 0.91 to 1.15 times the distance of a planner handed the whole map. A 20 m horizon did no better, because there was nothing to discover.

The reason is geometric. A straight slit with free ends is convex, and a convex obstacle can always be rounded: there is no local minimum for a limited-horizon planner to fall into. No human was needed on any of these layouts, so nothing on them was worth storing. A method comparison here would have put every arm near 100% and separated nothing.

The same run did show one thing worth keeping. Comparing which end of each crevice the human rounded against which end the planner chose, **five of ten agreed**. The planner also drove closer to the hazard, 0.13 m median clearance against the human's 0.13 to 0.73 m. The demonstration was carrying a choice the map did not justify, which is the thread the rest of the study follows.

### Replaying a stored path blind loses to autonomy

On eight demonstrations recorded on necked cracks, open-loop replay lost to a local planner on every one, 4 to 13 of 15 against 11 to 15 of 15.

The controller was not at fault: tracking error was 0.05 to 0.2 m. The stored reference itself ended up inside the crack once the hazard moved. A 2 m gap leaves about 0.5 m of margin, and a few degrees of crack rotation turns the crossing oblique enough to clip a corner.

This was a flaw in the experiment rather than a property of stored manoeuvres. A path replayed open-loop was being measured against a planner with a live sensor. No teach-and-repeat system works that way, and the correction, letting the stored manoeuvre bias a planner that can still see, is what the rest of the study uses.

### A displaced start is not the hard part

The project began from the idea that a rover approaching from a different pose would fail to replay what the human did. Held on its own, with the crevice untouched and only the start moved:

| method | 0 m | 0.5 m | 1 m | 2 m | 3 m |
| --- | --- | --- | --- | --- | --- |
| local A\*, nothing stored | 100% | 95% | 100% | 97% | 100% |
| waypoint replay, blind | 100% | 100% | 100% | 100% | 97% |
| planner guided by crevice DMP | 100% | 100% | 100% | 98% | 98% |

Replay survives a 3 m displacement and a 40 degree turn. The difficulty is the hazard being different, not the approach being different, and it matters which claim the study makes.

## The main result

A hazard a planner can route around needs no demonstration, and a hazard with exactly one way through decides nothing. A branching fissure has two gaps that look alike from below the crack, and only one leads anywhere. That is the first hazard in this study on which a demonstration can say something sensing cannot supply.

&#91;image: Five methods driving one branching layout from a start pose never demonstrated\]

*Figure 1. One branching layout, approached from a start pose 1.4 m and 20 degrees from the demonstrated one. The planner with nothing stored (teal) goes right, enters the pocket, backs out and crosses at the other gap. Everything carrying the demonstration goes straight to it. Both gaps are crossable; only one leads anywhere.*

First, how often the planner is wrong about it. On 60 generated branching layouts driven with a 3 m horizon, the planner **entered the pocket on 30 of them, 50%, 95% CI 38 to 62**. On those its driving rose to 2.10 times the feasible distance, against 0.98 when guided through the correct gap: a saving of 53%. On the other half it chose correctly and the demonstration was dead weight. The generator was deliberately left untuned, since how often the planner chooses wrong is the result.

&#91;image: Distance driven on 60 branching layouts, ranked, guided against unguided\]

*Figure 2. Sixty generated branching layouts, ranked by how far the planner drove unguided. The cliff at layout 31 is the 50% split: below it the planner picks the right gap by itself and guidance changes nothing, above it the planner enters the pocket and drives up to 2.7 times further than it needed to. Both reach the goal on every layout, so this is a cost result rather than a success one.*

Then the eighteen human demonstrations, 2,106 trials on perturbed copies of them:

| method | reached the goal | took the same gap | crossing error | against the human floor |
| --- | --- | --- | --- | --- |
| local A\*, nothing stored | 100% | 83% (CI 78-87) | 0.038 | 2.9x |
| planner guided by replay | 100% | 100% | 0.016 | 1.3x |
| planner guided by start-goal DMP | 100% | 100% | 0.018 | 1.4x |
| planner guided by crevice DMP | 92% | 100% | 0.019 | 1.4x |
| replay, blind | 74% | 100% | 0.015 | 1.2x |
| DMP + Hoffmann coupling | 96% | 100% | 0.018 | 1.4x |

&#91;image: Reaching the goal against how far the hazard has moved from the demonstrated one\]

*Figure 3. Reaching the goal as the hazard moves away from the one demonstrated on, 2,106 trials. The three top lines lying on each other is the finding rather than a drawing fault: the planner and the two guided arms are indistinguishable on arrival. What separates them is in the table above, not here.*

Everything capable of reaching the goal reaches it, so arrival does not discriminate. Which gap it goes through does. **A planner with nothing stored takes a different gap from the human on 17% of drives**, and every method holding the demonstration takes the same one on all of them.

That 17% is a categorical failure rather than a gradual one, and the two averages show it: the unguided planner's mean crossing error is 0.116 against a median of 0.038. That is not a spread around the right answer. It is mostly right, with a tail of drives that went through the wrong hole entirely.

When it does take the right gap, the unguided planner crosses at 2.9 times the human's own repeatability. A guided planner crosses at 1.3, which is as close to the demonstration as the person is to themselves.

### Reconciling three numbers that look contradictory

Three figures in this report describe how often the planner goes wrong, and they disagree: half the time, 17% of the time, and 49% safe crossings. They are three different experiments, measuring three different things, on two different populations.

| study | population | what is counted | result |
| --- | --- | --- | --- |
| pocket entry | 60 layouts from the Python generator, random starts | drove more than 1.15x the feasible distance | 50% |
| transfer | perturbed copies of the 18 layouts Ayush drew on | which gap the drive finally crossed at | 17% took the other one |
| drift | the same 18 layouts, with a drifting pose estimate | crossed safely / collided / never reached the crack | 49% / 31% / 21% |

The third is the easiest to account for: its outcomes are exhaustive and sum to 100%. The fifth of drives that neither crossed nor collided ran out of travel budget before reaching the crack at all, having driven a median of 5.6 m while searching. Drift wrecks those drives before the gap is ever a question.

The first two needed testing rather than explaining. The obvious reconciliation is that the pocket-entry study counts excursions, so a planner that enters the dead end, backs out and still finishes at the correct gap counts as wrong there and right in the transfer study. **That explanation is false.** On the same 144 drives, 15% ended at the wrong gap and 15% drove more than 1.15x the feasible distance, and they are the same drives: exactly one recovered.

What differs is the layouts. Apply the pocket-entry metric to the layouts Ayush drew on and it gives 15%, not 50%. The two experiments use different generators. The Python one samples a wider spread of gap offsets and pocket depths and starts the rover anywhere within 3 m of centre; the recorder's layouts, as he sampled them, trap the planner about a third as often.

**So 50% is a property of one generator rather than of branching hazards.** The figure that stands on the human demonstrations is 17%, and the ablation's independent no-guide arm agrees at 15% (CI 10 to 21). The 50% belongs in the report as evidence that this rate is tunable by whoever builds the benchmark, which is a reason to treat any single number of this kind with suspicion, this one included.

### Is the demonstration causing this, or is the planner doing it anyway?

Everything above is consistent with the demonstration supplying the decision, and equally consistent with the guide being irrelevant and the planner reaching the same gap on its own. To separate those, the planner was guided with demonstrations that are wrong on purpose. 576 drives, four arms:

| guide given to the planner | reached the goal | took the human's gap | collided | distance driven |
| --- | --- | --- | --- | --- |
| none | 100% | 85% (CI 79 to 90) | 0% | 0.96x |
| the human's own | 100% | 100% (CI 97 to 100) | 0% | 1.00x |
| aimed at the other gap | 100% | 26% (CI 19 to 33) | 0% | 1.97x |
| drawn on a different layout | 100% | 49% (CI 41 to 57) | 0% | 1.92x |

The adversarial guide is not the human's path mirrored, which would also mirror the part above the crack and send it through the pocket's own walls. It is a full-map route to a point just beyond the other gap: a clean, feasible path with 0.33 to 0.73 m of clearance, confidently aimed at the wrong opening. That is what a manoeuvre stored from a hazard which looked similar and was not would actually look like, and a guide that was obvious nonsense would have tested nothing.

**Inverting the demonstration inverts the behaviour, from 85% to 26%.** The planner is not reaching the right gap on its own and being credited for it. The demonstration is deciding, which is what the rest of the study assumed and had not shown.

**Why the no-guide arm is 85% and not 50%, which is the number it ought to be.** A planner that cannot see past its horizon has no information about which gap leads anywhere, so it should be guessing. It is not guessing: it takes whichever gap lies closer to the straight line from its start to its goal, deterministically, because that is the cheaper route through a map where everything unseen is assumed free.

That choice happens to be right most of the time here, for a reason that has nothing to do with the planner. The human could see the whole layout and picked the sensible route, and a sensible route is usually also a short one. So the human's gap and the planner's cheaper-looking gap coincide on most of these layouts, and the planner is correct by coincidence rather than by insight.

Splitting the 18 layouts on which gap looks cheaper from the start separates the two cases completely:

|  | layouts | the planner takes the human's gap |
| --- | --- | --- |
| the cheaper-looking gap is the human's | 15 | 93% |
| the cheaper-looking gap is the dead end | 3 | **46%** |

On the layouts where the trap sits behind the attractive opening, the planner is at 46%: the coin flip it should always have been. Its 93% elsewhere measures the correlation between short routes and good routes, not any ability to detect a pocket.

**This changes how the headline should be read.** The comparison that matters is not 85% against 100%, which averages over layouts where the question is not hard. It is **46% against 100% on the layouts where the question is hard**, and those were 3 of 18 here. The demonstration's value is concentrated entirely in that minority, and is close to zero outside it.

It also explains the generator discrepancy in section 7 from the other direction. A generator that more often places the pocket behind the cheaper-looking gap produces more hard layouts and a higher apparent benefit. The rate at which a benchmark produces hard layouts is the rate being reported, which is why no single number of this kind should be trusted on its own, this study's included.

A demonstration from an unrelated layout lands at 49%, near chance. Irrelevant guidance is not merely neutral here: it costs as much as deliberately wrong guidance, 1.92x against 1.97x.

The cost of the mistake is visible directly. Splitting every arm by which gap it ended up taking, a drive that takes the human's gap runs at 0.95 to 1.03 times the feasible distance, and a drive that takes the other one runs at 1.90 to 2.19. **Going through the wrong opening costs about twice the driving**, whoever chose it.

### What this says about safety

**No arm collided, including the adversarial one.** That is the cost-field property of the previous section showing up as a measurement rather than an argument: the penalty is only ever added to cells the planner already considers traversable, so a wrong demonstration cannot steer the rover into an obstacle it can see.

So the failure mode of a badly matched demonstration is cost, not catastrophe. It roughly doubles the driving and takes the rover to a dead end it would mostly have avoided on its own. On a rover, where distance is energy and sols, that is serious without being unsafe.

The deployment consequence follows from the two together. Stored guidance is authoritative over which route is chosen and powerless over whether that route is safe. A system that keeps a library of manoeuvres therefore needs a check on whether a stored manoeuvre applies to the hazard in front of it, because applying the wrong one is not caught by the obstacle avoidance that catches everything else. Recognising which demonstration fits is treated as out of scope everywhere else in this study; this result is the reason it cannot stay out of scope in a real system.

## The same hazard, and no reliable idea where you are

Every result so far assumes the rover knows its pose. Branching layouts driven with a drifting estimate, 486 drives, are the only experiment here with both difficulties present at once, and the one the Mars case actually describes.

Crossed the crack without touching it, by drift in metres per root metre driven:

| method | 0 | 0.08 | 0.15 |
| --- | --- | --- | --- |
| local A\*, nothing stored | 100% | 96% | 49% (CI 37 to 60) |
| guided, world frame | 100% | 100% | 90% (CI 81 to 95) |
| guided, re-anchored to the crack | 100% | 100% | 94% (CI 87 to 98) |

Collisions over the same drives: 31% unguided against 4% and 3% guided.

&#91;image: Safe crossings and collisions against pose drift\]

*Figure 4. 486 drives on branching layouts with a drifting pose estimate. The gap between the unguided planner and the guided arms widens as drift grows, which is the opposite of the expected direction. Re-anchoring the manoeuvre to the observed crack does not beat storing it in world coordinates, for the reason given below.*

At the largest drift the stored manoeuvre takes safe crossings from half to nine in ten and cuts collisions by a factor of eight. **Guidance is worth more as the rover's position gets worse, not less**, which was not the expected direction. The mechanism is that drift moves the rover and the map it is building together, so the planner stays correctly placed relative to everything it has observed and supplies clearance as well as ever. What drift destroys is the decision about which gap to aim for, and that is exactly what the demonstration supplies.

Arrival at the goal collapses for every method, 100% to 8% unguided and 26% guided, because a rover that does not know where it is does not know where the goal is either. No stored manoeuvre addresses that, which is why it is reported separately rather than folded into one success number.

### Why pose uncertainty does not reward a cleverer frame

The prediction going in was that a manoeuvre re-anchored to the observed crack would beat one stored in world coordinates under drift. It does not, and re-anchoring more often is monotonically worse: at a drift of 0.08, collisions over 32 open-loop drives were 6 never re-anchoring, 8 every 2 m, 19 every metre.

Forcing pure offsets in each direction says why:

| pose error | along the crack | across the crack |
| --- | --- | --- |
| 0.2 m | 1/4 collided | 0/4 |
| 0.6 m | 2/4 collided | 0/4 |
| 0.8 m | 4/4 collided | 2/4 |

**The component that causes collisions is displacement along the crack**, because that is how a rover misses the gap. Across the crack is nearly harmless: the rover crosses a little to one side of where the human did.

And a crack line looks the same everywhere along itself. Fitting it recovers direction and perpendicular offset, which are the harmless part, and says nothing about position along the crack. An obstacle-centred frame corrects the direction that does not matter and pays estimation noise to do it. Anchoring to the gap instead, the one feature that breaks the symmetry, finds it on 88% of scans with 0.40 m median error, the same size as the drift it was meant to cancel.

Two other mechanisms were proposed and tested before the forced-offset experiment settled this. One of them, that the scan sees the crack's near face rather than its centreline, was a real defect and is fixed; it did not change the outcome.

## The frame does not matter, and the coupling term was our own bug

The three guided arms are indistinguishable. On branching layouts they land at 1.3, 1.4 and 1.4 times the human repeatability floor and 100% gap agreement; on single-neck cracks they match to three decimals; under drift their intervals overlap almost entirely. **Having the demonstration is what matters. How it is stored is not.** That held in every experiment in this study.

### Why they are indistinguishable, measured rather than assumed

Reporting that as a finding about representations overclaims, because the experiment cannot see a difference even if one exists. Every guided arm rolls its stored form out to a polyline **once**, before the drive, and hands that frozen curve to the planner as a cost field. The DMP's state is consulted at generation time and then discarded; nothing queries it again. So the three arms differ only in the shape of a curve, and the planner only sees distance to that curve.

Measured directly on 100 perturbed layouts:

|  | plain points | start-goal DMP | crevice-frame DMP |
| --- | --- | --- | --- |
| crosses at (median) | -0.274 | -0.272 | -0.262 |
| path length | 14.01 m | 13.74 m | 13.91 m |
| total turning | 1506 deg | 353 deg | 767 deg |

**All three cross at the same gap on 100 of 100 layouts.** Their widest disagreement about *where* in that gap is 0.049 of a half-length at the median, against two gaps that sit 0.55 apart. The curves themselves sit 0.16 to 0.34 m apart on average, in a cost field whose falloff is 1.5 m.

Identical planner behaviour is therefore the arithmetically correct outcome, not evidence about representations. The honest statement is narrower: **at the level of decision this task requires, which gap, all three forms carry the same information.** Whether a DMP carries more than a polyline is a question this experiment was not built to answer, and the next section answers it separately.

The turning column shows the one place they do differ. Plain points are the raw mouse drag and carry its jitter; the DMP smooths it. A cost field keyed on distance cannot see that difference at all.

### A positive control: is the DMP implementation even working?

If a null result comes from an insensitive test, the test should be replaced before the null is believed. So the DMP was given a task where its dynamics are the only thing that can help: the movement is disturbed at 45% progress and nothing is allowed to replan. One follower, one speed limit, three executors, 18 demonstrations.

| disturbance | executor | reached | goal error | steering | worst curvature jump |
| --- | --- | --- | --- | --- | --- |
| none | fixed replay | 100% | 0.00 m | 1685 deg | 199.8 deg |
| none | re-anchored replay | 100% | 0.00 m | 1682 deg | 103.4 deg |
| none | online DMP | 100% | 0.01 m | 724 deg | 198.4 deg |
| pushed 1.5 m sideways | fixed replay | 100% | 0.00 m | 1834 deg | 262.1 deg |
| pushed 1.5 m sideways | re-anchored replay | 100% | 0.00 m | 1824 deg | 255.1 deg |
| pushed 1.5 m sideways | online DMP | 100% | 0.01 m | 728 deg | 167.0 deg |
| goal moved 2 m | fixed replay | **0%** | **2.00 m** | 1685 deg | 199.8 deg |
| goal moved 2 m | re-anchored replay | 100% | 0.00 m | 1671 deg | 110.2 deg |
| goal moved 2 m | online DMP | 100% | 0.01 m | 736 deg | 199.3 deg |

Three things follow, and the undisturbed row is what makes them separable.

**The implementation works.** A moved goal breaks fixed replay completely, 0% and a 2 m miss, and the online DMP absorbs it to within a centimetre while keeping the demonstrated shape. That is the attractor property behaving as advertised.

**Most of the DMP's apparent smoothness advantage is not adaptation.** Undisturbed, it already uses 724 degrees of steering against replay's 1685. It is smoothing the mouse jitter, and that would show up with no disturbance at all. Quoting the disturbed numbers alone would have credited the dynamics with something the fit was doing.

**The residual adaptation signal is real but modest.** Charging each executor only what the disturbance adds to its own baseline: steering rises by 149 degrees for fixed replay and 143 for re-anchored replay, and by 4 for the DMP. The worst curvature jump rises by 62 and 152 degrees respectively, and *falls* by 31 for the DMP. Being pushed makes the DMP's motion smoother, because the attractor absorbs the displacement instead of correcting against a stale path.

**And a re-anchored spline matches it on every outcome that decides the task.** Completion, goal error and recovery are identical. The DMP wins on smoothness and on nothing else here.

So the conclusion is sharper than the null alone allowed: the DMP implementation is sound and its dynamics do something measurable, and the crevice task does not require any of it. Before arguing about how to encode a demonstration, it is worth establishing which part of the demonstration is doing the work. In this hazard family it is the route-level decision, and a decision survives being stored almost any way.

This was not the expected finding, and it is more useful than the expected one. It says the contribution of a stored manoeuvre here is a single decision, not a shape, and a decision survives being stored almost any way. It also sets a bar for anyone proposing richer representations: they have to show a case where the representation changes the answer, and on this hazard family none of them did.

The Hoffmann coupling was reported here as the exception, in the wrong direction. That was backwards. Re-measured on corrected obstacle sampling, over all 31 drawings, on the layouts a DMP was fitted to, where it should reproduce its own demonstration:

|  | deviation from the human path | drives reaching the goal |
| --- | --- | --- |
| DMP, no coupling | 0.05 m | 31/31 |
| DMP + Hoffmann coupling | 0.06 m | 31/31 |
| DMP in crevice frame, no coupling | 0.03 m | 31/31 |
| DMP in crevice frame + coupling | 0.04 m | 31/31 |

The fit is fine and the coupling barely touches it, which is the correct behaviour: a demonstration replayed on its own layout has nothing to avoid. The earlier figures of 2.62 m and 1.60 m, with collisions, came from `Layout.obstacle_points()` sampling each crack as an unbroken rectangle, which painted phantom walls straight across the openings and omitted the side faces at their edges. The analytical signed-distance field was correct throughout, so the collision checker, A\* and every guided arm were unaffected; the point cloud had exactly one consumer, and it was the coupling term. On perturbed layouts, where the geometry has moved out from under the stored path, coupling earns its keep: 133 of 160 configurations against 84 for the uncoupled arm, with 50 cases only coupling completed and one only the uncoupled arm completed. Two things keep this out of the contribution. The coupling is a reactive repulsion from geometry the rover has already sensed, so it steers around obstacles and never decides which opening to enter, and both sweeps hand it the complete ground-truth obstacle cloud rather than anything a rover could sense at a novel hazard.

## Similarity is not identity

Every guided arm above received a manoeuvre chosen with knowledge of which opening was viable. That measures the worth of the information. It does not measure teach-and-repeat, because nobody on Mars is standing by to say which stored manoeuvre applies. This section makes the rover retrieve it.

**The worlds.** Paired fixtures. The two worlds in a pair share the start, the goal, the barrier, both openings and the divider, and differ only in which side carries the pocket roof, about 4.5 m beyond the barrier. Each pair passes an independent footprint-inflated connectivity check for exactly one viable opening per world. Both openings are the same width, because a width difference would be an observable cue to viability and every demonstration in the library has equal openings, so the library could not have taught the rover to read one. Twelve pairs, four sensing horizons, five arms, 480 drives. The demonstrations were drawn on different layouts, so the worlds are held out with respect to the library.

**The arms.** `none` is the scan-only planner. `revisit` receives a waypoint at the viable opening, as a demonstration recorded on *this* hazard would supply. `stale` receives one at the other opening, as a demonstration from a hazard that looked alike but was not would supply. `retrieved` selects the nearest stored demonstration by what the rover can measure of the barrier in front of it and takes that human's crossing side. `gated` uses the retrieved hint only when the match is close, and drives unguided otherwise.

Took the viable opening first, out of 24 worlds:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| nothing stored | 12 (CI 31-69) | 12 | 12 | 19 (CI 60-91) |
| retrieved by similarity | 12 | 12 | 12 | 18 |
| retrieved, confidence-gated | 12 | 12 | 12 | 19 |
| from a prior visit | **24** (CI 86-100) | **24** | **24** | **24** |
| from the wrong hazard | **0** (CI 0-14) | **0** | **0** | 11 |

**Retrieval by similarity is worth nothing, and it cannot be otherwise.** It tracks the unguided planner at every horizon. This is not a weak effect to be improved on with better features. The two worlds of a pair are bit-identical in everything the rover can measure before committing, so any retrieval function over sensed features returns the same answer in both, and is therefore right in one and wrong in the other. Fifty per cent is a ceiling, not an average, and `tests/test_crevice_retrieval.py` asserts the identity the argument rests on.

Taking a pair rather than a drive as the unit of replication makes the same point without any statistics. Getting both worlds of a pair right requires answering differently in two worlds that look identical, so only identity can do it:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| nothing stored | 0/12 | 0/12 | 0/12 | 7/12 |
| retrieved by similarity | 0/12 | 0/12 | 0/12 | 6/12 |
| from a prior visit | **12/12** | **12/12** | **12/12** | **12/12** |

**Stored information and sensing range are exchangeable, at a measurable rate.** Median travel against the unguided run of the same world:

| arm | 2 m | 3 m | 4 m | 6 m |
| --- | --- | --- | --- | --- |
| from a prior visit | **-10.87 m** | -8.44 m | -6.84 m | -1.30 m |
| from the wrong hazard | +10.25 m | +10.13 m | +8.55 m | +3.57 m |

A demonstration is worth 10.9 m of driving to a rover that sees 2 m and 1.3 m to one that sees 6 m. That decay is the scope condition for the whole study. A stored manoeuvre pays for itself in proportion to what the rover cannot see, and a sensor that reaches past the hazard makes it nearly worthless.

The same curve bounds the damage. A wrong manoeuvre costs 10.3 m at 2 m of sensing and 3.6 m at 6 m, because sensing is also what lets the planner refuse bad guidance. The guide is an additive cost on cells that are already passable, never a constraint, so the planner can overrule it. It never did below 6 m, and at 6 m it overrode the stale hint on 11 of 24 drives. Below about 4 m the rover is committed to whatever it was told.

**The median hides the shape of the retrieved arm, and the shape is the warning.** At 2 m its median is -0.51 m, which reads as harmless. The distribution is not. Ten worlds saved a median 20.95 m and ten cost a median 19.57 m. Retrieval by similarity is not a small steady cost. It is a coin flip with twenty-metre stakes.

**Nothing collided.** All 480 drives reached the goal with zero collisions in every arm, including the deliberately wrong one. This is consistent with the main result: bad guidance costs distance, not safety, because a cost penalty cannot make a blocked cell passable.

**The gate is the deployable part.** It opened on 0 of 96 drives, because the median match sat 2.07 pooled standard deviations from the nearest stored demonstration. It recovers the unguided baseline exactly and avoids the stale penalty entirely. Store the manoeuvre, and refuse to use it unless the match is close.

Three caveats, none of which the bound depends on. The retriever is degenerate: it returned the left opening on all 96 drives, selecting only demonstrations 1 and 12, because the library holds 13 left-crossers to 5 right. So this run does not independently establish that a *good* retriever would also fail; the identity argument establishes that, and the run illustrates it. Retrieval is given idealized measurement of the barrier, which is generous by design, so a null here concerns the information in a stored manoeuvre rather than feature extraction. And these fixtures share a generator and seed with the paired hidden-exit benchmark in the benchmark audit, so the exact agreement of the two unguided arms is a faithfulness check on the reimplementation, not an independent replication.

**What this changes about the claim.** Teach-and-repeat here buys a return to a hazard the rover has already been taught on. It does not buy generalisation to a hazard that merely resembles one, and on this family of hazards no amount of feature engineering will make it. The open problem is not better matching. It is giving the rover a way to establish that it is at the same place, or a confidence check honest enough to refuse when it cannot tell.

## When is a human worth calling?

Every result above has a bound it cannot escape: the hidden thing is geometry, and geometry stops being hidden once the sensor reaches past it. That is why a stored manoeuvre fell from 10.9 m of value at a 2 m horizon to 1.3 m at 6 m. Read strictly, the finding is about sensor technology.

Soft ground is not geometry. Loose regolith and a crust that bears no load return a clean flat surface at any range. The soft-ground model is kept out of the signed-distance field entirely, so the sensor cannot report it at 2 m or at 20 m, and a test asserts the believed grids are bit-identical with and without it. Spirit ended its mission on ground that looked drivable.

It also forces the comparison to be fair. If a human avoids a trap because they saw it from orbit and the planner gets only its own sensor, any win is the information rather than the judgment. So the planner is handed the same map. This is not a straw arm: ground teams build hazard maps from orbital imagery and upload keep-out zones and waypoints, and onboard autonomy plans locally inside them. The question in the field is never human or rover, it is how much human, and where.

The arms are a **ladder of terrain knowledge**: sensor alone, plus an imperfect overhead map as cost, the same map asserted as no-go, a route from perfect knowledge, and both together. The upper bound is called an oracle because that is what it is, A\* searching the footprint-inflated truth, which no human drew and which recognises nothing.

### An imperfect map closes most of the gap

24 worlds, 3 m sensor, 1 m orbital cells, per-cell recall 0.80 delivering 0.55 on the ground:

| arm | reached the goal | gap to perfect closed |
| --- | --- | --- |
| sensor only | 7/24 |  |
| + map, as cost | **22/24** | **88%** |
| + map, as keep-out | 13/24 | 35% |
| + perfect knowledge | 24/24 |  |
| + perfect knowledge and map | 24/24 | 100% |

This argues against storing manoeuvres, and it is the most useful result in the report. An overhead map wrong about nearly half the ground still recovers 88% of what perfect knowledge is worth. **Where an orbital map exists and is registered, the engineering answer is to upload it, not to call an operator.**

### Use the map as cost, never as a keep-out

The strict arm is not merely worse. It fails in two opposite ways and no cell size escapes both:

| orbital cell | reached | wandered, no route left | bogged in a trap |
| --- | --- | --- | --- |
| 0.25 m | **0/48** | **48/48** | 0/48 |
| 1 m | 21/48 | 21/48 | 6/48 |
| 2 m | 23/48 | 4/48 | 21/48 |

At fine resolution a 5% false-positive rate scatters hundreds of flags, each inflated by the rover footprint, and the world becomes impassable: not one drive in 48 reached the goal and not one bogged down, because none got anywhere. At coarse resolution the flags miss the traps and the rover drives into them. The soft-cost arm never fails this way at any setting, because a cost is a preference and a keep-out is a claim.

### Registration error erodes the map to worthless

One fixed map, shifted, 16 worlds:

| offset | measured recall | gap closed, as cost | with perfect knowledge too |
| --- | --- | --- | --- |
| 0 m | 0.53 | 92% | 100% |
| 1 m | 0.30 | 67% | 83% |
| 2 m | 0.09 | 25% | 50% |
| 4 m | 0.06 | **0%** | 58% |

By 4 m the map is worth nothing. An earlier version of this section claimed it became *worse* than nothing; that was an artefact of resampling the map at every offset rather than shifting one map, and it does not survive the fix. Across every offset and resolution tested the soft-cost arm is never below the sensor-only baseline.

What survives is sharper. A misregistered map **corrupts good guidance**: the oracle route alone reaches 16/16 at every offset, and adding a map 2 m out of true drops it to 10/16.

### A bigger sensor does not recover ground that is not a shape

16 worlds, the same map at every horizon. The gap narrows by two worlds of sixteen across a tripling of sensor range, against the 88% of its value that hidden geometry lost over the same range. Per world the drive changes with horizon in 7 of 16 and the outcome in 2; the nine that do not change are short drives of 1.8 to 4.6 m, where the trap sits on the direct route and the rover bogs down at the identical point at every horizon.

### Knowing that you cannot tell

Predicting which opening is viable is information-blocked: on paired worlds the belief is bit-identical and no function of it can separate them. Predicting *whether the question is answerable from here* is not blocked, because "two ways on, nothing sensed through either, and enough unseen space behind each to hide something that ends the mission" is a property of the belief itself.

An ignorance detector built on that distinction reads only the believed occupancy grid, never the layout or the truth, and reports the number of ways on, the unseen area behind each, and whether the goal is already reachable through sensed ground. On the paired worlds it fires 1.7 m before the barrier, the moment two ways on appear, and fires identically in both worlds of a pair as it must. **A rover can know to ask for help without knowing what it would be told**, and that is the one mechanism in this work that needs no oracle.

### The decision rule

1. **A wrong guess that costs distance is not worth a human.** The detour shrinks as the sensor improves, and an orbital map closes most of what is left.
2. **A wrong guess that cannot be undone is.** Bogging down ends the mission, no sensor range prevents it, and the rover is worth far more than operator time, so any credible chance of an unrecoverable outcome justifies the call.
3. **An unregistered map is the dangerous case, not the useless one.** Beyond a couple of metres of offset it stops helping, and combined with a good route it actively harms.
4. **Never hand autonomy a thresholded hazard map.** Give it a cost.

What this does not answer is whether orbital imagery alone can tell which regime a site is in. That needs real imagery rather than a model of it.

## Limitations

**The world is planar and the rover is a disk.** Nothing here speaks to wheel slip, tip-over limits, or the difference between a path and a drivable path. The earlier phase of this project drove a Husky model in PyBullet against recorded outdoor routes; none of that physics is present in these experiments.

**The demonstrations are mouse drags, not driven trajectories.** They carry a human's choice of route, which is what is under test, but not a human's handling of a vehicle.

**The drift model has no lost-lock branch.** Pose error is a random walk with an optional periodic snap-back. The closed-loop ICP work in this project measured a branch where registration loses lock entirely and the estimate is worth nothing, and that is not modelled, so the drift results are optimistic about how well a real rover knows where it is.

**Recognition is measured, and it is where this stops.** Resemblance turns out not to be the thing that needs recognising: on a hazard whose viable route is hidden, two worlds can resemble each other perfectly and want opposite answers. What is still missing is a way for the rover to establish it is at the *same* hazard, which is a place-recognition problem this study does not touch, and a confidence measure honest enough to decline when it cannot. The gate above is the crudest possible version of the second, and it works only because the test worlds are far from everything in the library.

**One hazard family.** Rectangular slits with rectangular gaps, perturbed in position, length, angle and gap placement. A method that works on those is not thereby a method for crevices, and the 50% pocket rate is a property of this generator rather than of Martian terrain.

**The pocket depth is a knob that was not turned.** At the depths used, both guided and unguided drives reach the goal and the cost shows up as distance. A deeper pocket would convert some of those into outright failures, which would make the result look stronger and would not be more informative.

**The best arms are handed the answer.** Every arm that reaches the goal every time, in both the gap-choice and the terrain studies, receives the viable side or the true hazard map from the experiment rather than recognising anything. `hint = float(viable)` comes straight from the world generator. No working retrieval exists anywhere in this work. Those arms bound what the information is worth if you have it, and nothing more. The one exception is the ignorance detector, which computes from the believed grid alone and needs no oracle, and which is therefore the only mechanism here that could run on a rover as written.

**The orbital map is a model, not imagery.** Resolution, recall, false-positive rate and registration offset are parameters, not measurements from HiRISE. The 88% figure is about a modelled map with those properties. Whether real orbital data has them, and whether it can distinguish a costs-metres site from a costs-the-mission one, is unanswered and is the obvious next piece of work.

## Conclusion

The claim this work supports is narrower than the one it set out to test, and the narrowing is the contribution.

A stored human manoeuvre does not usually get a rover through a crevice field more often than a local planner, because a local planner manages. It does three things the planner does not. It takes the gap the human took, on 100% of drives against the planner's 83%. It crosses where the human crossed, to within 1.3 times the human's own repeatability against the planner's 2.9. And it holds both of those up as the rover's sense of its own position fails, taking safe crossings from 49% to 90% at the largest drift tested.

That matters because a gap that leads nowhere costs about twice the driving, and on a rover distance is energy and sols. The information needed to avoid it is not available within the sensing horizon at the moment of committing, and a longer sensor does not supply it: tripling the horizon leaves the rate of entering the pocket statistically unchanged and only reduces the price of being wrong.

Three of the premises the project began with failed, and the surviving claim is more defensible for it.

## Future work

**Wire in the measured localisation.** Replace the random-walk drift with the closed-loop ICP pipeline already built and measured in this project, including the lost-lock branch. That can only make transfer harder, which is the point.

**Recognition, now the binding problem.** Deciding which stored manoeuvre applies cannot be done from the geometry of the hazard in front of the rover, because identically-shaped hazards can hide opposite answers. It needs place recognition against a prior traverse, or a calibrated confidence measure that refuses rather than guesses. Both are open.

**A harder hazard family.** Pockets deep enough to turn cost into failure, more than two gaps, and hazards whose shape is not a rectangle.

**Physics.** Carry the branching hazard into the PyBullet rover used earlier in the project, where a path and a drivable path are not the same thing.

## References

1. P. Furgale and T. D. Barfoot, "Visual teach and repeat for long-range rover autonomy," *Journal of Field Robotics*, vol. 27, no. 5, pp. 534-560, 2010.
2. A. J. Ijspeert, J. Nakanishi, H. Hoffmann, P. Pastor and S. Schaal, "Dynamical movement primitives: learning attractor models for motor behaviors," *Neural Computation*, vol. 25, no. 2, pp. 328-373, 2013.
3. H. Hoffmann, P. Pastor, D.-H. Park and S. Schaal, "Biologically-inspired dynamical systems for movement generation: automatic real-time goal adaptation and obstacle avoidance," *IEEE ICRA*, pp. 2587-2592, 2009.
4. P. J. Besl and N. D. McKay, "A method for registration of 3-D shapes," *IEEE TPAMI*, vol. 14, no. 2, pp. 239-256, 1992.
5. M. Maimone, Y. Cheng and L. Matthies, "Two years of visual odometry on the Mars Exploration Rovers," *Journal of Field Robotics*, vol. 24, no. 3, 2007.
