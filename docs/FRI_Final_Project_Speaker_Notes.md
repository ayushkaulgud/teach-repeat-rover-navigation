# Crevice Crossing with Teach and Repeat | Speaker notes

**Full talk:** About 9:50 at 130 words per minute, including short pauses to point at the figures. Use the timestamps as checkpoints.

**If time is tight:** Use the short takes on slides 3, 9, 12, and 13. Together they save about 85 seconds of speaking. Aim to be on slide 14 by 8:25 in the full version or earlier if you cut. Keep the conclusion.

The stage directions are for you. Read the regular text aloud.

## 1. Crevice Crossing with Teach and Repeat (0:00–0:35)

*Point to the title, then look up.*

Picture a rover facing two openings in a crack. One leads through. The other is a dead end it can’t see yet. If the rover has been here before, what should it remember? We went in expecting the answer to be the exact motion a person had driven. We ended up with a simpler answer: sometimes the most useful thing to save is which opening gets you through. The hard part is knowing when that memory applies.

## 2. Two openings look the same from the approach (0:35–1:18)

*Point to the roof on each side.*

Here’s the problem we built. The black dot is the start, and the star is the goal. Both layouts have the same approach and the same two openings. The only thing we move is the roof that closes off one passage. So the left gap works in the first layout and the right gap works in the second. From the rover’s side of the barrier, the decision looks the same in both. From the full map, it’s obvious. That difference is the information we’re trying to give the rover.

## 3. Freiburg gave us a real route to start from (1:18–1:48)

*Keep this slide quick.*

Before building the crevice test, we needed a way to run teach and repeat at all. We took real laser scans and odometry from a robot driving around Freiburg Campus. We reconstructed the obstacles in Python and put a simulated Husky in the map. So the route you see came from an outdoor recording, and the repeat drive you see came from PyBullet.

**Short take:** Freiburg gave us real outdoor routes and obstacle measurements. We ran the repeat drives in PyBullet to test whether the rover could drive a known route from a new start.

## 4. Freiburg tested the repeat system under harder starts (1:48–2:22)

*Point to the two outcome bars.*

On harder Freiburg routes, we learned how much basic navigation can get in the way. The map used to select a route sometimes disagreed with the driving map, and the rover sometimes lost its position estimate. After fixing the map setup and improving localization and planning, it finished five of six fresh starts without contact. Freiburg tested whether we could drive a known route. The crevice test let us ask what a saved route actually adds.

## 5. The saved route gives A* a preference (2:22–3:04)

*Walk through the four boxes once.*

In the crevice simulation, a person can see the whole layout and draw a route through it. The rover sees a smaller area and updates its map as it moves. We use local A-star to plan a path from that map. The saved route makes nearby cells more attractive to the planner. Cells the map marks as blocked stay blocked. Think of the demonstration as a preference the planner can act on as it builds its own path. We track the opening, distance, contacts, and arrival separately.

## 6. A wrong first turn can double the drive (3:04–3:40)

*Trace the detour, then point to the shorter path.*

Follow the red line first. The rover goes into the pocket, finds it blocked, backs out, and eventually uses the other opening. It travels nearly thirty-two metres. On the same layout, we give the planner the correct opening and it travels about fifteen. Both rovers get there. If we only score arrival, these runs look identical. Once we score the decision and the distance, we can see exactly what the extra information bought us.

## 7. Guidance changed the opening. All three methods arrived. (3:40–4:18)

*Lead with the gray bars, then the teal bars.*

We took eighteen human drawings and ran each method on two hundred thirty-four perturbed cases. Look at the gray bars first. The three methods shown all got to the goal every time. Now look at the teal bars. The rover without a guide used the human’s opening in one hundred ninety-four cases. The waypoint guide and the DMP guide both chose it every time. At this stage we supplied the guides, so we’re measuring what happens once a relevant guide is available.

## 8. Changing only the guide changed the opening (4:18–5:05)

*Point to the matching and wrong guide bars.*

We wanted to be sure the guide was doing the work. So we held the map, sensing, and planner fixed and changed only the guide. With a matching guide, the rover chose the human’s opening one hundred forty-four times out of one hundred forty-four. With a guide aimed at the other opening, that fell to thirty-seven. The wrong guide still gave the rover a plausible path to follow. It sent it toward the wrong destination, and the typical drive was nearly twice the feasible distance. This is why a guide can help or hurt, even with the same planner.

## 9. Waypoints and DMPs carried the same gap choice (5:05–5:42)

*Say what this means for the original DMP hypothesis.*

Our original idea was that a dynamic movement primitive, or DMP, would give the rover an advantage by capturing how the human moved. In this setup, however, the planner only gets a curve to use as a preference. All three encodings pointed to the same opening on the one hundred layouts we checked. In a separate test with a moved goal, online DMP could adapt and fixed replay couldn’t. Replay that reset its endpoint adapted too. For choosing a gap, a waypoint was enough.

**Short take:** Waypoints and DMPs gave the planner the same opening on all one hundred checked layouts. DMP can still help adapt a movement, but the gap choice here only needed the simpler guide.

## 10. Matching by appearance tied the unguided rover (5:42–6:28)

*Emphasize that the correct hint is supplied.*

That leaves a bigger question. How does the rover know which memory applies? We returned to the pairs from slide two. At three metres of sensing, matching the closest-looking demonstration got twelve of twenty-four first choices right. So did the planner with no guide. Supplying the correct opening got all twenty-four. The rover gets the same approach information from both members of a pair, even though they need opposite choices. That’s why the correct-hint arm tells us how valuable the information is. Finding that information on an actual revisit is still open.

## 11. A guide helped the rover cross when its pose drifted (6:28–7:07)

*Compare safe crossing first, then goal arrival.*

We tested a second limit by letting the position estimate drift. At the largest drift we tested, thirty-five of seventy-two unguided drives crossed safely. With the stored guide, sixty-five did. The goal numbers are much lower: six and nineteen. So a useful memory can get the rover through a particular decision while its position estimate is still too unreliable to finish. That also makes sense of Freiburg. The saved route and the system that keeps track of the rover have different jobs.

## 12. How far does the rover need to see? (7:07–7:35)

*Point to the 2 m bars, then the 6 m bars. Use the short take if behind.*

We had to figure out when the extra memory was worth using. At two metres, knowing the right opening saved about eleven metres of driving. The wrong hint added about ten. At six metres, the savings fell to about one metre. A longer view gave the planner more of the information the guide had supplied. That led to our next question: can the rover get a better view by moving closer?

**Short take:** A correct hint saved about eleven metres at a two metre sensing range, and about one metre at six. That led us to test what the rover gains by moving closer to look.

## 13. Looking again improved one choice and added travel (7:35–8:23)

*Point to the first-choice counts, then the distance changes.*

If the rover can’t identify the site, should it stop and look? We ran that test on sealed layouts. Local A-star chose the right opening first in thirty-one of thirty-two. Both versions that inspected got all thirty-two, so they improved one choice. Looking once added three quarters of a metre on the median matched run. Looking twice when needed added almost six. The answer depends on how much the wrong turn would cost. On these layouts the default planner was already strong, and the extra trip to inspect often cost more than it saved.

**Short take:** Extra inspection corrected one of thirty-two first choices. Checking twice when needed also added almost six metres on the median matched run. That tradeoff depends on the cost of choosing wrong.

## 14. What the rover should remember (8:23–9:35)

*Deliver the last paragraph even if you skip earlier detail.*

Let’s go back to the two openings we started with. Freiburg showed we need a system that can track a route and stay localized. The crevice tests showed what memory can add to that system: a route choice the rover can’t yet see for itself. A matching guide helped, and deliberately sending it toward the other gap brought the detour back. Waypoints carried that same choice as a DMP here. The paired layouts then showed why the rover has to check that it’s at the same place before trusting a stored choice.

So our recommendation is to keep local planning in charge and use a stored crossing when we have good evidence it still applies. If the rover can’t tell, it can keep planning with what it sees, or inspect when the cost of a wrong turn is high enough. We tested that idea in generated crevices. Before making a claim about a real crossing, we’d test whether the rover can recognize the site reliably and repeat the route on measured terrain.

## 15. Sources and reproduction (9:35–9:50)

*Pause for questions.*

The repository has the trial data, the code, and the corrected results. Our answer to the opening question is to remember the choice that helped, verify where you are, and let the planner handle the drive. Thank you.
