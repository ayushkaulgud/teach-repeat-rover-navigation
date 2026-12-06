# How the project got here

Nov 29, 2026 · @Ayush Kaulgud

A plain-language timeline of what we tried, in the order we tried it, and why each attempt led to the next one. Most of these attempts did not work. That is not a problem with the write-up: the things that failed are what told us what to do next.

## The idea we started with

A rover on Mars is driving by itself. It runs into something its own software cannot handle, like a crack in the ground. It stops and waits. A human on Earth takes over, drives it through by remote control, and hands it back.

Our idea: the rover should remember how the human drove it. Next time it meets something similar, it uses that memory instead of stopping and waiting again.

The standard way robots do something like this is called **teach and repeat**. You drive the robot along a route once, it saves the route, and later it drives the same route again. The problem is that it saves *where* it went, not *how* it moved. If the ground is a bit different the second time, a saved list of positions is not much help.

So we wanted to save the *movement* instead. The tool for that is a **Dynamic Movement Primitive**, or DMP. Think of it as a rubber band version of a path: you can pin the two ends somewhere new and the curve between them stretches to match, keeping its general shape. Our bet was that this would beat saving plain positions.

## Phase 1: a simulated rover on real recorded routes

**What we built.** We used **PyBullet**, a physics simulator, which is basically a video game engine that gets gravity, wheels and collisions roughly right. We put a model of a real robot in it, a Husky, with correct wheel sizes.

For the ground, we used the **Freiburg dataset**: a real recording of a robot driving around outdoors with a laser scanner. That gave us real routes through real obstacles instead of a world we invented.

**What we were trying to prove.** Take one route. Have the robot drive it again four different ways, and see which does best:

1. Replay the saved positions exactly.
2. Replay the saved positions, smoothed out.
3. Plan a fresh route with A\*, a standard shortest-path algorithm.
4. Use the DMP.

We expected the DMP to win.

**What happened.** Everything tied. All four methods ended up with nearly identical distance from the goal, nearly identical drive time, and literally the same six crashes.

**Why.** We eventually worked out the reason, and it is obvious in hindsight. We gave every method perfect information: it knew exactly where it was, it had the whole map in advance, nothing moved, and the goal was the same. Under those conditions, replaying the saved positions is already the correct answer. There is nothing to adapt to, so a method that adapts has no way to show it.

This is the first important lesson of the project: **a comparison only tells you something if the methods have a reason to behave differently.**

## Phase 2: making life hard on purpose

If everything ties when conditions are perfect, make conditions imperfect. That was the whole plan for this phase.

**What we changed.**

- **Harder routes.** Instead of picking routes by eye, we wrote a program to score all 123 possible route windows in the recording on things like how much turning they demand and how close they pass to obstacles. Then we took the hardest ones. We wrote down the scoring rules *before* running any method on them, so we could not accidentally pick routes that flattered the answer we wanted.
- **The rover does not know exactly where it is.** We added error to its sense of its own position, which is realistic: on Mars there is no GPS.
- **A new obstacle appears.** Something is in the way on the second pass that was not there when the human drove it.
- **Different starting positions.** Start the rover half a metre to the side.

**What happened.** Mostly, everything tied again. Across 540 runs, the methods came out close to each other almost everywhere.

**The one exception, and it mattered.** In exactly one situation the methods came apart: when a new obstacle appeared that had not been there during teaching. There, replaying saved positions succeeded 0% of the time, and the DMP with obstacle awareness succeeded 22 to 33% of the time.

That is a real difference, but notice how narrow it is. It is not "DMPs are better." It is **"DMPs are better in the one case where the situation is different from what was taught."** Shaking the rover around did not help. Changing the *situation* did.

**Something else we found here, which is worth saying because it is embarrassing and useful.** We bufferent ways before getting ilt the DMP executor three diit right, and measured all of them. The broken versions drifted up to 2 metres off course. The working one got to 0.76 m. We also measured two reference points: the DMP model on its own could reproduce a path to 0.02 m, and the steering controller on its own could follow a known path to 0.15 m. So neither of those was the weak link. Almost all the error came from how we regenerated the path mid-drive. Knowing that stopped us blaming the wrong part.

## Why we left the Freiburg routes

Two reasons, one practical and one about the idea itself.

**The practical one.** The Freiburg recording is a robot driving around outdoors. It is real, which is good, but nothing in it is a crevice. There is no moment in that data where a robot's software gives up and a human has to take over. We were testing a rescue method on a route that never needed rescuing.

**The one about the idea.** Go back to the original story. A rover meets a crack. A human drives it through. Later it meets *a similar but different* crack, from a different angle, and is not sure exactly where it is.

What we were actually testing was: drive the same route again with some noise added. Those are not the same thing, and the gap between them is why everything kept tying. The interesting thing in our story is that **the situation changes**, and the Freiburg setup had no way to change the situation.

So we built our own world where we could change it on purpose.

## Phase 3: the crevice world, and five hypotheses

We built a simple flat 2D world with cracks in it, and a web page where a human draws the rescue path with the mouse. That human drawing is the demonstration. Then we move the crack around, move the starting point, and see whether the saved drawing is still any use.

We went through five ideas in this world. Four of them were wrong, and each wrong one pointed at the next.

### Hypothesis 1: a rover gets stuck on a crack

This is the premise of the whole project, and we had never actually checked it. So we checked.

**Result: **. It never got stuck once.

The reason is a **false.** We gave a planner a short sensing range, 3 metres, and it reached the goal on **300 out of 300 tries**shape fact. A straight crack with two open ends is what mathematicians call convex, which here just means you can always walk around the outside of it. There is no trap. No human was ever needed, so there was nothing worth saving.

### Hypothesis 2: make a crack you cannot walk around

If the problem is that you can go around the ends, remove the ends. We made cracks that run all the way from one wall to the other, with one narrow gap in the middle. Now you have to find the gap.

**Result: partly true, and not enough.** The planner usually still got through, just by driving 1.2 to 1.9 times further than necessary while it searched for the gap. That extra driving is a genuine cost on Mars, where distance means battery and days. But there is a deeper problem: **with only one gap, there is no decision to make.** The saved human path cannot tell the rover anything the rover cannot just see for itself. We tested this directly and the saved path changed the result by nothing at all, out to three decimal places.

### Hypothesis 3: replaying the saved path should beat planning fresh

**Result: false, and badly.** Replaying the human's path lost to a fresh planner on every single demonstration.

We worked out why, and it was our mistake rather than a fact about saved paths. We were asking the saved path to do a job it cannot do. A path replayed blind cannot react to anything, and we were comparing it against a planner with a live sensor. A 2 metre gap only leaves half a metre of margin, so once the crack rotates a few degrees the saved path clips the corner.

The fix changed the rest of the project. Instead of *replacing* the planner with the saved path, we let the saved path **nudge** the planner: the planner still senses and still avoids obstacles, but where there is more than one way through, it prefers the way the human went. The saved path supplies the decision. The sensor supplies the safety.

**What "nudge" actually means, since this is the real technical change.** The planner works by scoring lots of possible routes through what its sensor can currently see, and picking the cheapest. Normally the cost of a route is just its length. We add one extra term: every spot on the map gets a small penalty based on how far it is from the saved human path, which has first been stretched and rotated to fit the crack the rover is looking at now. Spots on the human's route cost nothing extra, spots far from it cost a fixed maximum, and the penalty flattens out beyond about a metre and a half so a sensible alternative is never punished infinitely.

The important part is what the penalty cannot do. It is only ever *added* to spots the planner already considers safe. It never turns a blocked spot into an allowed one. So no matter how strongly the saved path pulls, the rover cannot be pulled into a crack it can see. The human's path gets to choose between safe options. It does not get a vote on what counts as safe.

### Hypothesis 4: how the path is stored should matter

This was the DMP bet, the one the project was built around. We stored the human's motion three ways: as plain points, as a DMP stretched between start and goal, and as a DMP described relative to the crack itself.

**Result: false.** All three came out the same, in every single experiment we ran. Not close, identical to within rounding. We reported that as a fact about storage formats, and much later found out it was nothing of the kind. The last two sections explain why: the test could not have seen a difference even if one existed.

We also thought the obstacle-avoidance add-on that almost every DMP paper uses, called the Hoffmann coupling, *breaks* this task. It failed 79% of the time, and we had a tidy story for why: it steers away from whatever you approach, which is right for going around a rock and wrong for going through a gap. **That was our own bug, not a result, and we have withdrawn it.** The code that told the DMP where the rock was traced each crack as one solid bar, so it painted walls straight across the openings. The DMP was swerving around obstacles that did not exist. The collision checker had the shape right all along, which is why nothing else in the project was affected. Once the cloud was fixed, 224 of 234 runs got through instead of 50, and on harder shifted layouts the version with the add-on beat the version without it, 133 to 84. The real lesson was about checking your own instruments before believing a clean story.

### Hypothesis 5: a crack with two gaps, one of which is a trap

If one gap means no decision, give it two. We built a branching crack with two gaps, and behind one of them a closed pocket with no way out. From below the crack both gaps look identical. Only one leads anywhere.

**Result: true, and this is the actual finding.** On 60 of these layouts, a planner with nothing saved drove into the dead end **half the time**, costing roughly double the driving. Given the human's saved path, it went to the right gap every time.

## Where we ended up

Ayush drew 18 demonstrations on 10 of these branching layouts. Five layouts he drew more than once, which gave us something we needed: a measure of how consistent a human is with themselves. Drawn twice, his crossing point moves by about 0.013 of a crack length. That is the yardstick everything else gets measured against.

Then we moved the cracks around and ran every method 2,106 times.

**Everything that can reach the goal, reaches it.** Success is not what separates these methods, which is why the early phases kept tying.

**What separates them is which gap they go through.** A planner with nothing saved picks a different gap from the human on about **17% of drives**. Every method holding the demonstration picks the same gap on 100% of them.

**One number in here needs a health warning.** Earlier we said the planner drove into the dead end half the time. That was measured on layouts generated by one of our two generators. On the layouts Ayush actually drew, the same measurement gives about 15%. The difference is not a mistake in either one; it is that the trap rate depends on how the layouts are generated, and whoever builds the benchmark controls it. The figures that stand on the human demonstrations are the 17% and the 15%, and the 50% is worth keeping only as a reminder that a number like this can be tuned.

And that 17% is not a near miss. It is either right or completely wrong: the average error is three times the middle error, which is what happens when most drives are fine and a few go through the wrong hole entirely.

**It gets more valuable, not less, as the rover loses track of where it is.** We added drifting position error, which is the realistic Mars condition. At the worst drift we tested, a planner with nothing saved crossed safely 49% of the time. With the saved path, 90%. Crashes dropped from 31% to 4%. That surprised us; we expected the saved path to become less useful as the rover got more lost, not more.

**And how we stored it still did not matter.** Plain points, start-to-goal DMP, crack-relative DMP: 1.3, 1.4 and 1.4 times the human's own consistency. Having the demonstration is what counts. The format does not.

### The test that turned this from a correlation into a cause

Everything above shows that a guided rover goes to the right gap. That is also what you would see if the guide did nothing and the planner was getting there on its own. So we ran it again with demonstrations that were wrong on purpose: for each layout, a clean, sensible path aimed confidently at the *other* gap, the one with the dead end behind it.

- No guide: went to the human's gap 85% of the time.
- The human's real path: 100%.
- A path aimed at the wrong gap: **26%**.
- A path from a completely different layout: 49%, about a coin flip.

Flipping the demonstration flips the behaviour, so the demonstration really is making the decision.

**Then Ayush asked the question that changed the headline.** If the robot cannot see what is behind either gap, why does it get it right 85% of the time? It should be a coin flip.

He was right, and the 85% was hiding something. The robot is not guessing *and* it is not clever. It always goes for whichever gap is nearer the straight line between where it starts and where it is headed, because anything it cannot see is assumed to be open ground, so the nearer gap simply looks like the shorter trip.

So why is that usually the right gap? Nothing to do with the robot. Ayush drew the demonstrations while looking at the whole map, picked a sensible route, and a sensible route is usually also a short one. The human's choice and the robot's looks-shorter choice land on the same gap most of the time. **The robot is right by accident.**

Splitting the 18 layouts by which gap looks nearer proves it:

- Where the nearer-looking gap is the human's, 15 layouts: the robot agrees 93% of the time.
- Where the nearer-looking gap is the **dead end**, 3 layouts: the robot agrees **46%** of the time.

46% is the coin flip he predicted. On the layouts where the trap hides behind the attractive opening, the robot has no information at all and lands on chance.

**So the real comparison is not 85% against 100%.** It is **46% against 100% on the layouts where the question is actually hard**, and only 3 of the 18 were. The saved demonstration is worth a great deal in that minority and close to nothing outside it.

That also explains the earlier 50%-versus-15% puzzle from the other end. A layout generator that more often hides the trap behind the attractive gap makes more hard layouts and shows a bigger benefit. **The number you report is really the rate at which your own benchmark produces hard cases**, which is an uncomfortable thing to learn about your own result and belongs in the write-up.

Two things we were not looking for came out of this. A demonstration from an unrelated layout is almost as harmful as a deliberately wrong one, which matters because picking the wrong stored manoeuvre is a far more likely mistake than storing a bad one. And nothing crashed in any of the four arms, including the deliberately wrong one, exactly as the cost rule predicts: a bad demonstration costs you about double the driving and sends you to a dead end, but it cannot drive you into a wall you can see.

So if anyone builds this for real, they need a way to check that a stored manoeuvre actually fits the hazard in front of the rover. Picking the wrong one is the single mistake that the obstacle avoidance does not catch.

### Going back to check hypothesis 4 honestly

Hypothesis 4 said the storage format should matter, and all three formats tied. We called that a result. It was not one, and noticing why took an outside prod.

**The problem: we were throwing the DMP away before the robot moved.** Each format gets turned into one fixed line on the map, once, before driving starts, and only that line is handed to the planner. Anything a DMP can do while moving is never asked for. So the three arms differ only in the shape of a drawn line, and the planner only ever measures how far it is from that line.

We measured the three lines directly, on 100 layouts:

- All three aim at **the same gap on 100 out of 100 layouts**.
- They disagree about *where* in that gap by about 0.05, while the two gaps sit 0.55 apart. Roughly ten times too small to change the answer.
- The lines themselves sit 0.16 to 0.34 m apart, in a cost rule that fades out over 1.5 m.

Three nearly identical lines produced identical behaviour. That is arithmetic, not a discovery. The honest version: **for the only decision this task needs, which gap, all three formats carry the same information.** Whether a DMP carries anything extra was a different question, and we had not tested it.

### Testing the DMP on a job that actually needs it

If a test cannot see a difference, replace the test before believing the answer. So we built one where the DMP's moving-while-driving ability is the only thing that could help: start down the path, then halfway through either shove the robot sideways or move the goal, and forbid it from planning a new route.

Three ways of coping:

- **Fixed replay**: keep following the original line. It has no idea anything changed.
- **Re-anchored replay**: slide the rest of the line over so it starts where the robot now is and still ends at the goal. The best a fixed line can do.
- **Online DMP**: keep the moving version alive and carry on from wherever the robot is, towards wherever the goal now is.

What happened:

- **Move the goal, and fixed replay fails completely**: it reaches the goal 0% of the time and ends 2 m away. The online DMP lands within a centimetre. **So the DMP works.** It was never broken.
- **But most of its apparent smoothness is not cleverness.** With nothing disturbed at all, the DMP already uses 724 degrees of steering against replay's 1685. It is smoothing out the wobble in Ayush's mouse drag, which it would do whether or not anything went wrong.
- **The genuine adapting is real but small.** Counting only the extra cost the disturbance causes: the two replay methods need 149 and 143 more degrees of steering, and the DMP needs 4. Its worst steering jerk actually goes *down* when it gets shoved, because the attractor soaks up the push instead of fighting a stale line.
- **And a re-anchored line matches the DMP on everything that decides the task**: reaching the goal, final error, recovery. The DMP wins on smoothness and nothing else here.

**Conclusion, and it is sharper than the tie was.** The DMP is fine. Its dynamics do something measurable. The crevice task simply never needs any of it. Before arguing about how to store a demonstration, work out which part of the demonstration is doing the work. Here it is the route-level decision, and a decision survives being stored almost any way you like.

### The last test: can the robot pick the right memory by itself?

Every test up to here cheated in the same small way. Whenever we gave the robot a saved move, **we** picked the right one for it. Somebody looked at the map, saw which gap actually went through, and handed over the matching memory. On Mars nobody does that. The robot has to pick the memory itself.

So we built the test properly. We made **pairs** of worlds. The two worlds in a pair look exactly the same from the robot's side of the crack: same start, same goal, same crack, same two gaps, same wall down the middle. The only difference is which gap has a roof over it further up, about 4.5 m past the crack, which is too far away to see.

Then we gave the robot five different things to drive with, and ran all of it at four different eyesight ranges. 480 drives.

How often it went into the gap that actually goes through, out of 24 worlds:

| what the robot had | sees 2 m | sees 3 m | sees 4 m | sees 6 m |
| --- | --- | --- | --- | --- |
| nothing saved | 12 | 12 | 12 | 19 |
| the closest-looking saved move | 12 | 12 | 12 | 18 |
| the same, but only if the match is close | 12 | 12 | 12 | 19 |
| a memory of driving **this** hazard before | **24** | **24** | **24** | **24** |
| a memory from a hazard that looked the same | **0** | **0** | **0** | 11 |

**The first finding: picking a memory by what the hazard looks like is worth nothing.** It does exactly as well as having no memory at all. Not a bit better, not a bit worse.

And here is what makes that a real result instead of a weak one. It **cannot** do better. The two worlds in a pair look identical to the robot, so whatever rule it uses to choose a memory, it chooses the same one in both. That memory says go left or go right. It is right in one world and wrong in the other. Every single time. 50% is a wall, not an average, and no cleverer matching gets past it. We wrote a test that checks the two worlds really are identical, so if anyone changes the code later and quietly breaks that, it fails loudly.

**The second finding is the useful one.** A memory from having actually been here before is worth 10.9 m of extra driving when the robot can only see 2 m ahead, and 1.3 m when it can see 6 m. The better the robot's eyes, the less the memory is worth. That is a number you can plan with: it tells you when saving a move pays for itself and when it doesn't.

The same goes for a bad memory. It costs 10.3 m when the robot sees 2 m and 3.6 m when it sees 6 m, because seeing further is also what lets the robot notice the memory is wrong and ignore it. Below about 4 m it just does what it was told.

**Nothing crashed.** All 480 drives reached the goal with no collisions, including the ones deliberately sent the wrong way. A bad memory wastes your time. It does not put you in the crack.

**And there is a one-line fix that works.** Only use the memory if the match is actually close. We tried it. It refused every single time, because these worlds really were nothing like anything in the library, and it landed exactly on the no-memory result without paying the bad-memory penalty. Save the move, refuse to use it unless you are sure.

One honest note about our own test. The matching program we wrote is lazy: it answered "left" every time, because 13 of our 18 drawings went left and it just picked whichever was nearest. So our run doesn't separately prove that a *good* matcher would fail too. The argument above proves that. The run shows it happening.

**So what does this do to the whole idea?** Saving a human's move works for going back to a hazard the robot has been to before. It does not work for a hazard that merely looks similar. And on this kind of hazard, no amount of clever matching will fix that, because the thing the robot needs to know is exactly the thing it cannot see.

### What the project actually shows

Not "DMPs are better." Our own data says the DMP machinery earned nothing over saving plain points, and we are reporting that rather than hiding it.

What it shows is **where a saved human manoeuvre is worth having and where it is not**. It is worthless on an obstacle you can drive around. It is worthless on a gap that is the only gap. It is worth a lot when there is more than one way through and only one of them works, and it is worth most exactly when the rover is least sure where it is.

### The honest summary of the whole semester

We started with an assumption, tested it, and it was wrong. We fixed the setup, tested again, wrong again. Four times. The fifth version worked, and by then we understood the problem well enough to know *why* it worked, which we did not at the start.

The four wrong turns are not wasted effort. Each one eliminated an explanation, and the final result only means something because the alternatives were ruled out rather than ignored.

### The honest framing

**So the honest framing is: here's what a stored manoeuvre is worth, here's when it pays off, and here's why it only transfers by location and not by appearance.**

All three parts have numbers behind them.

**What it is worth.** 10.9 m of driving when the rover can see 2 m ahead, falling to 1.3 m when it can see 6 m. Stored knowledge and sensor range are substitutes, and the exchange rate is measurable.

**When it pays off.** When a wrong guess is expensive or dangerous. With a good position estimate, guessing wrong only costs distance, about 20 m, because the local planner always finds its way out of the dead end eventually. With a degrading position estimate it stops being about time: the rover hit the crack 22 times out of 72 with nothing stored, against 3 out of 72 with the demonstration. The recovery manoeuvre is a long drive along the crack face with a position estimate getting worse the whole way, which is exactly where a stored route earns its place.

**Why it only transfers by location.** Because the thing that decides which gap is viable sits beyond the horizon, and two hazards can look identical from the approach and want opposite answers. We proved this rather than observed it: the two worlds in a pair are identical in every feature the rover can measure, so any rule that picks a memory from what the rover senses returns the same memory in both, and is right in one and wrong in the other. Retrieving by appearance is not a hard problem on this hazard, it is a closed one. Retrieving by position is not, and needs no cleverness at all: tag the manoeuvre with where it was recorded and look it up when you return.

**The honest caveat on our own best number.** The arm that scores 24 out of 24 is handed the answer by the experiment. It does not recognise the place, it is told which gap is viable. That is a fair stand-in for a rover that knows where it is and has been here before, but it assumes the position fix rather than demonstrating it, and the 24 out of 24 should be read as *what the information is worth if you have it*, not as a working system.

**And the bottleneck is the horizon.** Everything above follows from the fact that the deciding feature is hidden geometry, and hidden geometry stops being hidden once the sensor reaches past it. That is why the value decays from 10.9 m to 1.3 m between a 2 m and a 6 m horizon, and it is the limiting assumption of the whole study. A hazard whose deciding property is not geometric at all, something a LiDAR cannot recover at any range, is where a stored human manoeuvre would keep its value no matter how good the sensor gets. That is the obvious next thing to test.

## Phase 4: ground you cannot see, and the question of when a human is worth calling

The bottleneck above pointed somewhere specific. If the hidden thing is a shape, a better sensor eventually finds it. So we went looking for a hazard that is not a shape.

**What we built.** Soft ground. Loose sand, a dust-filled hollow, a crust that looks solid and holds nothing. A laser scanner sees a clean flat floor at any range, because the thing that matters is not the shape, it is whether the ground holds weight. Spirit, a real Mars rover, ended its mission exactly this way, stuck in soft soil at a place the team named Troy. In our code the soft patches are deliberately kept out of the geometry the sensor reads, and a test checks the robot's map is byte-for-byte identical whether the patches are there or not, at 2 m, 6 m and 20 m. If that ever stopped being true, every result here would quietly turn back into a result about shapes.

**And we fixed the unfair comparison.** If the human avoids a sand trap because they saw it in a satellite photo, and the robot only gets its own laser, then of course the human wins. They knew more. That is not a finding, it is arithmetic. So we gave the plain A\* robot the same satellite map, degraded the four ways real ones are: the pixels are too big to show small traps, the detector misses some sand, it flags firm ground that is fine, and the map is a couple of metres out of line with where the robot thinks it is. This is close to how it actually works: ground teams draw no-go zones from orbital photos and upload them, and the rover's own autonomy plans inside those.

**The result, and it argues against our own idea.** On 24 worlds, the robot with only its laser got through 7 times. With the imperfect satellite map, 22 times. With perfect knowledge, 24. So **a map that is wrong about nearly half the ground still gets you 88% of the way to perfect.** If a satellite map exists and lines up, the right answer is to upload the map, not to call a person. That is the most useful sentence in the whole project and it is not the one we were hoping for.

**Three more things fell out.**

Never give the robot a map of hard no-go zones. Give it a map of *expensive* zones. With fine pixels and a 5% false alarm rate, the no-go version flagged so many little patches, each one grown by the robot's width, that the world became impassable: 0 of 48 runs reached the goal and none even got stuck, because none of them went anywhere. With coarse pixels the flags miss the real traps instead and the robot drives into them. No pixel size avoids both. The cost version never failed this way at any setting.

A map that is out of line is the dangerous case, not the useless one. Four metres off and it is worth nothing. But two metres off, added to an otherwise *correct* route, dropped that route from 16 out of 16 down to 10. A wrong map can wreck a right answer.

And a bigger laser does not help here, which is the point. Tripling the range moved the result by two worlds out of sixteen, where hidden shapes lost 88% of their value over the same range.

## The one piece that needs no cheating

Everything that scores perfectly in this project is handed the answer by us. That is worth saying plainly, because it is the project's biggest hole.

The exception is this. The robot cannot work out *which* gap is the good one when both look the same, and we proved it cannot. But it can work out *that it cannot tell*, because "there are two ways on, I have not seen through either, and there is enough unseen space behind them to hide something that would end me" is a fact about its own map, not about the world.

We built that detector. It reads only the robot's own map, never the truth. It fires about 1.7 m before the crack, the moment two ways through come into view, and it fires in exactly the same place in both worlds of a pair, which it must, because the two maps are identical. **A robot can know it needs to phone home without knowing what it will be told.** That is the only mechanism in the whole project that would run on a real rover as written.

## Things we tried that did not make it

These are not padding. Each one cost real time and each one ruled something out.

**Stopping the robot blind-replaying the human path.** Early on we just made the robot follow the recorded path exactly. It crashed 26% to 53% of the time depending on the variant, because the terrain had moved. That is what pushed us to using the path as a hint to a planner instead of as a route, and that change is most of why anything works at all.

**Four DMP variants, which turned out to be interchangeable.** Plain points, a DMP in start-to-goal coordinates, a DMP fitted per crack, and the same with obstacle avoidance. Measured directly, the three stored forms pick the same gap on 100 out of 100 layouts and sit 16 to 34 cm apart inside a cost field that fades over 1.5 m. The planner cannot tell them apart. **The DMP machinery, which was the original point of the project, adds nothing over just saving the path as a list of points.** We kept the DMP because it is a sound implementation and it is in the write-up honestly, as a thing that did not matter.

**A "positive control" to see if DMP dynamics ever help.** We disturbed a movement halfway through and forbade replanning, to give the dynamics the one job only they can do. The DMP recovered, so the implementation is fine. It just never gets asked to do that in this task.

**The attempt to make the robot choose which memory to use.** We wanted the robot to look at a hazard and pick the matching human run. It cannot, and the reason is not a weak algorithm: the two worlds in a pair are identical in everything the robot can measure, so any rule gives the same answer in both and is wrong in one. Fifty per cent is a wall. Writing a cleverer matcher would have been months of wasted work and we know that now rather than later.

**The vantage-point worlds, built and thrown away the same afternoon.** The idea was good: build a world where the answer *is* gettable, just not on the way to the goal, so a robot that goes and looks first beats one that does not. That would have told us whether we need a human or just a smarter planner. We built the worlds, built the looking policies, and the baseline scored 6 out of 6 when it should have scored about half. The reason was ours: to make the dead-end roof visible from the gap mouth we shortened it, and a short roof in a wide world does not seal anything. Both gaps led to the goal. There was no dead end. The giveaway was sitting in our own output, every run reaching the goal at every setting, and we read past it for an hour.

Worse, the check that catches exactly this already existed and we did not run it on the new worlds. Once we did, all four failed it immediately.

Afterwards we measured the window where a world could be both genuinely sealed and resolvable by going to look. It exists, and it is about 30 cm wide in pocket depth. A result that needs a 30 cm tuning window is a result about our world generator, not about Mars, so we stopped there.

**Four claims we published to ourselves and then withdrew.** Written down because a project that never retracts anything is not being checked.

- That the standard obstacle-avoidance term breaks this task and fails 79% of the time. It was our own bug: the code describing obstacles to it drew walls straight across the gaps. Corrected, 224 of 234 instead of 50.
- That the planner already gets it right 85% of the time unaided. Only 3 of 10 layouts actually posed the question. The real comparison is 46% against 100%.
- That a misaligned satellite map is worse than no map. An artefact of regenerating the map at each offset instead of shifting one map.
- That a stored manoeuvre keeps its full value as the sensor grows. The first version of that test used worlds with no obstacles at all, so no sensor range could possibly change anything. Rebuilt with rock in them, the claim held, but weakly and honestly.

**What we chose not to build.** Real satellite imagery. The data is reachable and there is disk space for it, but turning photos into verified hazard maps, drawing human runs over them and checking the whole chain is three to five days, and we had two. It is the next thing, not a thing we pretended to do.
