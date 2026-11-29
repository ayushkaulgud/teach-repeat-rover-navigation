# Repeat-time disturbance study

## Why the earlier comparison could not separate the planners

The October and November benchmarks gave every planner:

- exact simulated localisation,
- a static map fully known before driving,
- no sensor dropout or pose drift,
- no obstacle appearing at repeat time,
- the same final goal,
- a relatively smooth hand-picked route.

Under those conditions dense waypoint replay is close to unbeatable, because
replaying the recorded coordinates *is* the correct answer and there is nothing
to adapt to. The November results reflect exactly that: all four methods
produced near-identical goal error, duration, and the same six collisions.

A Dynamic Movement Primitive is a stable attractor system. Its claimed
advantage is not that it follows a known clean path more accurately. It is that
it regenerates a goal-converging reference from whatever state the rover
believes it is in, so a perturbation deforms the motion instead of invalidating
a precomputed plan. That property is only observable when something perturbs
the rover during the repeat pass.

## Route selection

`src/route_miner.py` scores every 250-scan window in the full 15,683-scan log
against properties declared before any planner is run on a mined window:

| Property | Measurement |
| --- | --- |
| Curvature | Total absolute heading change along the route |
| Distinct turns | Sustained heading changes above 20 degrees |
| Tortuosity | Path length divided by straight start-to-goal distance |
| Obstacle exposure | Fraction of route samples within 1.5 m of an obstacle |
| Tightest section | Minimum body clearance along the route |
| Shape complexity | Signed-curvature reversals |
| Feasibility | The body footprint stays clear by `MARGIN` |

123 windows scored, 86 feasible. The three previously hand-picked windows score
0.26 to 0.37 on the composite difficulty scale; the mined selection reaches
0.59, with roughly three times the turning demand per metre.

Declaring the weights in `difficulty_rank` before running planners on mined
windows is what prevents accidentally selecting whichever route flatters a
particular method.

## What is held identical across planners

Within one trial every planner receives:

- the same taught route, map, rover model, and Bullet seed;
- the same seeded stream of noisy pose estimates, so no planner gets a cleaner
  estimate than another;
- the same repeat-time obstacle, if one is inserted;
- the same clearance screen, goal tolerance, and contact rules;
- the same low-level wheel controller.

The planners differ only in how they turn an estimated pose into a reference.
Offline planners plan once from the first estimated pose and track that fixed
path, which is what the earlier benchmarks did. Online planners regenerate the
reference during the drive.

The shared follower now slows into sharp corners. The mined routes carry about
three times the turning demand of the hand-picked windows, and a fixed-speed
pure-pursuit follower could not track them at all. Because every planner uses
the same function, this does not advantage any of them.

## The online DMP executor, and three ways to get it wrong

Three executor designs looked plausible and were quietly wrong, each costing
one to three metres of deviation from the taught route. All three are now
pinned by tests in `tests/test_online_dmp.py`.

**The forcing frame must stay anchored.** `DiscreteDMP2D.forcing` rotates and
scales the learned term into the frame spanned by the start and goal it is
handed. Passing the *moving* rover position recomputes that frame every step,
so the start-to-goal direction rotates continuously and the demonstrated
geometry is erased. Measured deviation with a moving frame: about 1.7 m. With
the frame anchored at the first estimated pose: about 0.35 m.

**Phase must be preserved across regenerations.** A fresh `rollout` always
replays the whole movement from phase one. Re-rolling mid-route therefore
restarts the entire taught shape from the rover's current position, and the
deviation compounds with every regeneration. Each regeneration instead
integrates only the remaining phase interval.

**Phase must be indexed by route progress, not the wall clock.** A rover that
has been slowed or pushed off course would otherwise run out of forcing term
before it has recovered, which is precisely the attractor property under test.

## Known limitation of the executor

On a deliberately aggressive synthetic S-curve the error decomposes as:

| Stage | Deviation RMSE |
| --- | --- |
| DMP model, open-loop reconstruction | 0.03 m |
| Follower alone, tracking the taught route | 0.05 m |
| Online executor plus the same follower | 0.92 m |

Neither the DMP nor the controller is the weak link. Regenerating the reference
mid-drive costs roughly 0.9 m of shape fidelity on that curve, and 0.3 to 0.5 m
on the mined Freiburg routes. Carrying the reference velocity across
regenerations was tried and made it worse. This is the clearest open problem in
the current executor and should be stated as such rather than smoothed over.

## Limitations of the study

The pose error model is Gaussian noise, bias drift, and estimator dropout. It
is not a measured Mars or field slip distribution. The repeat-time obstacle is
synthetic, and the rover observes it perfectly rather than through a simulated
range sensor with its own noise. Conclusions therefore describe planner
behaviour under a stated disturbance model, not absolute field performance.

## Reproducing

```bash
python src/route_miner.py --window 250 --stride 125 --top 5
python src/repeat_disturbance_benchmark.py --routes mined --trials 4
python src/disturbance_visuals.py
```

## References

1. A. J. Ijspeert, J. Nakanishi, H. Hoffmann, P. Pastor, and S. Schaal,
   "Dynamical movement primitives: Learning attractor models for motor
   behaviors," *Neural Computation*, vol. 25, no. 2, pp. 328-373, 2013.
2. H. Hoffmann, P. Pastor, D.-H. Park, and S. Schaal, "Biologically-inspired
   dynamical systems for movement generation: Automatic real-time goal
   adaptation and obstacle avoidance," in *Proc. IEEE ICRA*, 2009, pp. 2587-2592.
3. P. Furgale and T. D. Barfoot, "Visual teach and repeat for long-range rover
   autonomy," *Journal of Field Robotics*, vol. 27, no. 5, pp. 534-560, 2010.
4. P. Nourizadeh, M. Milford, and T. Fischer, "Teach and repeat navigation: A
   robust control approach," in *Proc. IEEE ICRA*, 2024.
