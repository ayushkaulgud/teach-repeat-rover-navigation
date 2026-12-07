# FRI final project presentation | Speaker notes

## 1. Crevice Crossing with Teach and Repeat (0:00–0:35)

Imagine a rover at a crack with two openings. Both look passable, but one leads into a pocket. We wanted to know whether a route saved from an earlier visit could help it choose. We started by testing route replay on recorded outdoor data. Then we built a controlled crevice simulation so we could separate the choice of opening from the ability to follow a path.

## 2. Two openings look the same from the approach (0:35–1:15)

These are two layouts from our paired test. The rover starts at the black dot and the star marks the goal. The two openings and the approach are identical within each pair. The roof that closes one passage is beyond the rover's view. In the left layout the left gap works, and in the right layout the right gap works. That gives us a specific test. Can the rover choose the useful opening before it sees what is on the other side?

## 3. Freiburg gave us a real route to start from (1:15–1:50)

The first part of the project used the Freiburg Campus log. A Pioneer robot recorded where it drove and what its laser saw. We rebuilt that geometry in Python and drove a simulated Husky through it. We compared waypoints, A-star, and dynamic movement primitives, or DMPs. Those experiments show how the rover handles a different starting point on a known route. The crevice study then isolates what a stored route can tell the rover when a decision is partly hidden.

## 4. Freiburg tested the repeat system under harder starts (1:50–2:25)

We found two limits in Freiburg. The map used to select a route could disagree with the driving map, and scan matching could look accurate on average while occasionally losing track of the rover. We fixed the map handling and calibrated the simulated wheel estimate. On three unused route windows, the revised system finished five of six starts with zero contacts. That gave us a better repeat system, while leaving a separate question about what information is worth saving.

## 5. The saved route gives A* a preference (2:25–3:05)

A person draws a route on a full map in a browser. During repeat, the simulated rover builds its own local map. The guide makes cells near the saved path cheaper, so A-star tends to choose them. Known blocked cells stay blocked. The test compares planners with the same sensing and different guides. We record several outcomes because the rover can recover from a bad choice and still arrive. Arrival alone would miss that extra driving.

## 6. A wrong first turn can double the drive (3:05–3:45)

This is one of the paired layouts rerun for the presentation. The unguided rover takes the opening that looks cheaper, discovers the blocked passage, then backs out. It travels about thirty-two metres. In the other run, the planner is given the correct opening and drives about fifteen metres. Both runs reach the goal. This example shows the difference between arriving eventually and making a good choice on the first pass. The next slides test whether that holds across more layouts.

## 7. Guidance changed the opening. All three methods arrived. (3:45–4:25)

In the transfer sweep, we perturbed layouts derived from eighteen human drawings. In the three arms shown here, all two hundred thirty-four drives reached the goal. Unguided A-star took the same gap as the human in one hundred ninety-four runs. With either a waypoint guide or a DMP guide, it took the human's gap every time. This result measures what a relevant guide does once it is supplied. A later test asks whether the rover can choose that guide itself.

## 8. Changing only the guide changed the opening (4:25–5:10)

We held the planner and the layouts fixed and changed only the guide. Without guidance, the planner took the human opening one hundred twenty-three times out of one hundred forty-four. A matching guide raised that to all one hundred forty-four. A guide aimed at the other opening dropped it to thirty-seven. That wrong-guide arm drove a median of one point nine seven times the feasible reference distance. This is the strongest evidence that the guide itself changed the behavior, and it shows the cost of using a familiar-looking path in the wrong place.

## 9. Waypoints and DMPs carried the same gap choice (5:10–5:50)

Our original bet was that the richer motion representation would win. In this experiment, all three guides became a curve before planning, and those curves pointed to the same gap on all one hundred checked layouts. In a separate positive control, moving the goal broke fixed replay, while online DMP and re-anchored replay both adapted. So the DMP can help with motion generation. The choice of opening in these crevice layouts did not require that extra machinery.

## 10. Matching by appearance tied the unguided rover (5:50–6:35)

We built twelve pairs, with twenty-four worlds total. Each pair looks the same during the approach, with opposite viable openings. At three metres, picking the closest-looking demonstration chose the viable opening first in twelve of twenty-four worlds, the same as using no guide. Giving the planner the correct opening worked in all twenty-four. That last result is an upper bound. It measures the value of knowing the opening and leaves recognition of a real revisit to future work.

## 11. A guide helped the rover cross when its pose drifted (6:35–7:15)

We also simulated a rover that gradually lost track of its position. At the largest drift tested, thirty-five of seventy-two unguided runs crossed safely, compared with sixty-five with a world-frame guide. Collisions dropped from twenty-two to three. Even with guidance, fewer than one in three arrived at the goal. The guide helped the rover make the crossing. It still needed reliable localization to finish the entire drive.

## 12. An obstacle-map bug changed the DMP result (7:15–7:50)

One early comparison made obstacle-aware DMP look much worse than it was. When we plotted the points it saw, the sampler had drawn a false wall across the openings. We fixed the obstacle data and reran the same condition. Goal arrivals went from fifty to two hundred twenty-four out of two hundred thirty-four. The corrected result replaced the original, and we added a regression test to keep the openings clear in the sampled map.

## 13. Looking again improved one choice and added travel (7:50–8:40)

We also asked whether the rover could walk up to an opening and look before committing. We first verified that one opening really led to a sealed pocket in every layout. Local A-star chose the viable opening first in thirty-one of thirty-two. Each inspection policy got all thirty-two, but checking twice when needed added nearly six metres on the median matched comparison. A known correct opening saved about two point four metres. On these fixtures, the planner was already strong, so extra inspection bought little relative to its travel cost.

## 14. When is a saved crossing worth using? (8:40–9:40)

When the rover already knows which opening leads through, a saved route can avoid a detour. In the paired test, the median distance saved fell from about eleven metres at a two metre sensing range to about one metre at six. A simple waypoint guide carried the same choice as the DMP on these layouts. Applying a guide to a lookalike could make the drive longer, so the next step is to verify that the rover is at the same place and test it on measured terrain. These findings come from generated layouts and simulated sensors.

## 15. Sources and reproduction (9:40–10:00)

The GitHub links include the crevice methods, trial data, corrected results, and commands to reproduce the experiments. The Freiburg link leads to the original outdoor recording. Thank you.
