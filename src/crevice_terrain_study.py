"""When does an orbital map replace a human, and when is it worse than nothing?

Framed as a ladder of terrain knowledge rather than a human against a
handicapped robot, which is the only framing that avoids measuring the
information instead of the judgment. Every arm runs the same planner, the same
sensor and the same world, and differs only in what it knows about ground the
sensor cannot report:

``blind``            the range sensor alone.
``orbital``          plus an imperfect overhead hazard map, as added cost.
``orbital_strict``   the same map asserted as no-go instead of as cost.
``oracle``           a route from someone who saw every trap. The upper bound,
                     and named as an oracle because that is what it is: no
                     human drew it and it recognises nothing.
``oracle_orbital``   the oracle route and the map together, which is what an
                     actual deployment carries.

What the ladder measures is how much of the blind-to-oracle gap an imperfect
map closes. Where it closes most of it, the engineering answer is to upload the
map and leave the rover alone. Where it does not, that residue is what calling
a human is buying, and it is measured rather than asserted.

The hazard is soft ground, which no sensor horizon recovers, so unlike the
crevice studies the value here should not decay as the sensor improves. That
is a prediction this study is built to falsify.

Usage:
    python src/crevice_terrain_study.py --worlds 12 --mode ladder
    python src/crevice_terrain_study.py --mode quality
    python src/crevice_terrain_study.py --mode offset
    python src/crevice_terrain_study.py --mode horizon
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import SensorModel, astar, drive_local
from crevice_terrain import (OrbitalSurvey, TerrainWorld, keepout,
                             open_terrain, prior_cost)
from crevice_world import DEFAULT_RESOLUTION_M as RES

ARMS = ("blind", "orbital", "orbital_strict", "oracle", "oracle_orbital")


def oracle_route(world: TerrainWorld) -> np.ndarray | None:
    """The route a planner takes when it already knows where every trap is.

    Built by searching the footprint-inflated truth, which is exactly what an
    operator with a perfect hazard map would be able to draw. Calling it an
    oracle rather than a demonstration is deliberate: it carries perfect
    information and no judgment, so it bounds what any amount of human skill
    could add on top of perfect information, and nothing more.
    """
    passable = ~world.blocked_mask(RES)
    start = world.layout.to_cell(world.layout.start, RES)
    goal = world.layout.to_cell(world.layout.goal, RES)
    if not passable[start] or not passable[goal]:
        return None
    cells = astar(passable, start, goal)
    if cells is None:
        return None
    return (cells[:, ::-1] + 0.5) * RES


def drive(world: TerrainWorld, arm: str, survey: OrbitalSurvey,
          horizon: float, route: np.ndarray | None,
          rng: np.random.Generator) -> dict:
    flags = survey.flags(world, rng, RES)
    cost = prior_cost(flags, RES) if arm in ("orbital", "oracle_orbital") else None
    block = keepout(flags, world.layout, RES) if arm == "orbital_strict" else None
    guide = route if arm in ("oracle", "oracle_orbital") else None

    result = drive_local(world.layout, sensor=SensorModel(range_m=horizon),
                         guide=guide, prior_cost=cost, prior_blocked=block,
                         trap=world.trapped)
    truth = world.soft_mask(RES)
    return dict(
        arm=arm, horizon_m=horizon,
        cell_m=survey.cell_m, recall=survey.recall,
        false_positive=survey.false_positive,
        offset_m=round(float(np.hypot(*survey.offset_m)), 2),
        reached=int(result.success),
        bogged=int(result.reason == "bogged down in soft ground"),
        collided=int(result.min_clearance_m <= 0.0),
        no_plan=int(result.reason.startswith("no plan")),
        over_budget=int("budget" in result.reason),
        distance_m=round(result.distance_m, 3),
        reason=result.reason,
        # Measured off the finished map, never quoted from the parameter.
        map_recall=round(float((flags & truth).sum() / max(truth.sum(), 1)), 4),
        map_fp=round(float((flags & ~truth).sum() / max((~truth).sum(), 1)), 4),
    )


def settings(mode: str):
    """The survey and horizon grid each mode sweeps."""
    base = OrbitalSurvey(cell_m=1.0, recall=0.8, false_positive=0.05)
    if mode == "ladder":
        return [(base, 3.0)]
    if mode == "quality":
        return [(replace(base, cell_m=c, recall=r), 3.0)
                for c in (0.25, 1.0, 2.0) for r in (0.4, 0.6, 0.8, 1.0)]
    if mode == "offset":
        return [(replace(base, offset_m=(d, 0.0)), 3.0)
                for d in (0.0, 1.0, 2.0, 3.0, 4.0)]
    if mode == "horizon":
        return [(base, h) for h in (2.0, 3.0, 4.0, 6.0)]
    raise ValueError(mode)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worlds", type=int, default=12)
    parser.add_argument("--mode", default="ladder",
                        choices=("ladder", "quality", "offset", "horizon"))
    parser.add_argument("--seed", type=int, default=20261202)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    out = args.out or Path(f"results/crevice/terrain_{args.mode}.csv")
    rng = np.random.default_rng(args.seed)
    grid = settings(args.mode)
    rows: list[dict] = []

    for index in range(args.worlds):
        world = open_terrain(rng)
        if world is None:
            continue
        route = oracle_route(world)
        if route is None or len(route) < 3:
            continue
        for survey, horizon in grid:
            for arm in ARMS:
                # One rng per cell so every arm sees the SAME realisation of
                # the map. Drawing it per arm would let one arm get a luckier
                # map than another and quietly become the result.
                # Seeded on the world and the SAMPLING parameters only.
                # Including the horizon gave every horizon a different map, so
                # the horizon sweep varied two things at once; including the
                # offset resampled the map before shifting it, so the offset
                # sweep did too. Registration error is a transform applied to
                # one fixed map, which is what it is in reality.
                draw = np.random.default_rng(
                    abs(hash((index, survey.cell_m, survey.recall,
                              survey.false_positive))) % (2 ** 32))
                row = drive(world, arm, survey, horizon, route, draw)
                row.update(world=index, patches=len(world.soft))
                rows.append(row)
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print(f"  world {index} done ({len(rows)} drives)", flush=True)

    print(f"\n{args.mode}: {len(rows)} drives over "
          f"{len({r['world'] for r in rows})} worlds\n")
    keys = {"ladder": (), "quality": ("cell_m", "recall"),
            "offset": ("offset_m",), "horizon": ("horizon_m",)}[args.mode]

    def show(subset, label):
        print(f"  {label}")
        print(f"    {'arm':17s}{'reached':>9s}{'bogged':>8s}{'wandered':>10s}"
              f"{'median m':>10s}{'map recall':>12s}{'gap closed':>12s}")
        by_arm = {a: [r for r in subset if r["arm"] == a] for a in ARMS}
        by_arm = {a: g for a, g in by_arm.items() if g}
        # Every rate first, then print. Computing them as we print meant the
        # oracle rate was still unknown when the middle arms were written, so
        # the gap-closed column only ever filled in on the last row.
        rate = {a: sum(r["reached"] for r in g) / len(g)
                for a, g in by_arm.items()}
        for arm, got in by_arm.items():
            # Distance only over drives that finished. A run that bogged down
            # three metres in is not an efficient one, and averaging it with
            # successes makes the worst arm look like the shortest.
            done = [r["distance_m"] for r in got if r["reached"]]
            floor, ceiling = rate.get("blind"), rate.get("oracle")
            closed = ""
            if (floor is not None and ceiling is not None
                    and ceiling - floor > 1e-9 and arm not in ("blind", "oracle")):
                closed = f"{100 * (rate[arm] - floor) / (ceiling - floor):10.0f}%"
            print(f"    {arm:17s}"
                  f"{sum(r['reached'] for r in got):4d}/{len(got):<4d}"
                  f"{sum(r['bogged'] for r in got):4d}/{len(got):<3d}"
                  f"{sum(r['over_budget'] + r['no_plan'] for r in got):6d}/{len(got):<3d}"
                  f"{(np.median(done) if done else float('nan')):9.1f}"
                  f"{np.mean([r['map_recall'] for r in got]):11.2f}"
                  f"{closed:>12s}")
        print()

    if not keys:
        show(rows, "3 m sensor, 1 m cells, recall 0.80, no offset")
    else:
        for combo in sorted({tuple(r[k] for k in keys) for r in rows}):
            label = ", ".join(f"{k}={v}" for k, v in zip(keys, combo))
            show([r for r in rows if tuple(r[k] for k in keys) == combo], label)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
