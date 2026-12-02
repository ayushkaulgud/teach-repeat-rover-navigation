"""Is a human needed, or is a better planner needed?

The obvious objection to "A* failed and the demonstration worked" is that we
needed better autonomy, not a person. This answers it by putting an
information-seeking planner between the two.

Worlds come from ``crevice_vantage``: the pocket roof is close enough to the
barrier that standing at the mouth of its own opening reveals it, and the
start reveals nothing of it. Every fixture is checked for that, so the
decisive fact is present, reachable and in range, and a greedy route misses it
only because of where it chose to go. Nothing is placed to defeat anybody.

Arms:

``greedy``       drive at the goal. Picks the nearer opening and commits.
``look_once``    on noticing it cannot tell, go and look at the nearest
                 opening, then decide. Cheap, and relies on an inference the
                 rover cannot strictly justify: seeing no roof is taken as
                 evidence the opening is clear.
``look_both``    look at every opening before committing. Pays more and
                 assumes nothing.
``oracle``       handed the viable side. Upper bound, and the stand-in for a
                 demonstration recorded on this hazard.

The question is whether ``look_*`` reaches ``oracle``. If it does, the human
was sufficient but not necessary, and the finding is to build active
perception. If it does not, the human is necessary and that is worth saying.

Also measured: whether the rover knows it cannot tell. The detector in
``crevice_ignorance`` reads the belief only, so its true and false positive
rates are a statement about something an onboard planner could compute.

Usage:
    python src/crevice_ask_study.py --pairs 16
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_ignorance import ambiguity, mouth_poses
from crevice_planners import BLOCKED, OCCLUDED, SensorModel, drive_local
from crevice_vantage import gap_mouths, vantage_pair
from crevice_world import DEFAULT_RESOLUTION_M as RES
from crevice_world import Layout

ARMS = ("greedy", "look_once", "look_both", "oracle")
STANDOFF = 0.75


def first_gap(layout: Layout, path: np.ndarray) -> int:
    """Which opening the rover entered first, by its sign on the barrier axis."""
    barrier = next(c for c in layout.crevices if c.has_neck)
    for a, b in zip(path, path[1:]):
        if a[1] < barrier.cy <= b[1]:
            span = b[1] - a[1]
            t = 0.0 if abs(span) < 1e-12 else (barrier.cy - a[1]) / span
            return int(np.sign(a[0] + t * (b[0] - a[0]) - barrier.cx))
    return 0


def blocked_beyond(layout: Layout, grid: np.ndarray, side: float) -> int:
    """Sensed-solid cells beyond the barrier on one side of it.

    This is what looking buys: if a roof has been sensed behind an opening,
    that opening is ruled out. Read off the belief, never off the layout.
    """
    barrier = next(c for c in layout.crevices if c.has_neck)
    xs, ys = layout.cell_centres(RES)
    beyond = ys > barrier.cy + barrier.half_width
    half = (xs - barrier.cx) * side > 0
    return int((beyond & half & np.isin(grid, (BLOCKED, OCCLUDED))).sum())


def gap_waypoint(layout: Layout, side: float) -> np.ndarray:
    barrier = next(c for c in layout.crevices if c.has_neck)
    axis = np.array((np.cos(barrier.angle), np.sin(barrier.angle)))
    chosen = min(barrier.necks, key=lambda n: abs(np.sign(n[0]) - side))
    return (np.array((barrier.cx, barrier.cy)) + chosen[0] * axis)[None, :]


def run_arm(layout: Layout, arm: str, horizon: float, viable: int) -> dict:
    """One drive, returning the measurements plus what the detector said."""
    goal_cell = layout.to_cell(layout.goal, RES)
    sensor = SensorModel(range_m=horizon)
    fired_at = {"first": None, "count": 0, "scans": 0}

    def watch(grid, position):
        fired_at["scans"] += 1
        verdict = ambiguity(grid, goal_cell)
        if verdict.ambiguous:
            fired_at["count"] += 1
            if fired_at["first"] is None:
                fired_at["first"] = (position.copy(), verdict)
        return False

    class Watched:
        def observe(self, lay, pos, grid, res, record_offset=None):
            sensor.observe(lay, pos, grid, res, record_offset)
            watch(grid, np.asarray(pos, float))

    if arm in ("greedy", "oracle"):
        guide = gap_waypoint(layout, float(viable)) if arm == "oracle" else None
        result = drive_local(layout, sensor=Watched(), guide=guide)
        return measure(layout, arm, horizon, viable, [result], 0, fired_at, "")

    # --- the information-seeking arms -------------------------------------
    looks = 1 if arm == "look_once" else 99
    legs: list = []
    grid = None
    position = layout.start.astype(float).copy()
    visited: list[np.ndarray] = []
    ruled_out: set[float] = set()
    look_distance = 0.0

    def ambiguous_now(g, p):
        return ambiguity(g, goal_cell).ambiguous

    # Leg one: head for the goal, break off the moment it notices it cannot tell.
    leg = drive_local(layout, sensor=Watched(), initial_grid=grid,
                      stop_when=ambiguous_now)
    legs.append(leg)
    grid, position = leg.grid, leg.path[-1].copy()

    while (leg.reason == "stopped to look" and len(visited) < looks
           and ambiguity(grid, goal_cell).ambiguous):
        poses = [p for p in mouth_poses(grid, position, layout.goal)
                 if all(np.linalg.norm(p - v) > 1.0 for v in visited)]
        if not poses:
            break
        target = poses[0]
        hop = replace(layout, start=position, goal=target)
        if hop.clearance(*target) <= 0.0:
            break
        leg = drive_local(hop, sensor=Watched(), initial_grid=grid)
        legs.append(leg)
        look_distance += leg.distance_m
        grid, position = leg.grid, leg.path[-1].copy()
        visited.append(target)
        # What did standing here reveal? An opening with sensed solid behind
        # it is ruled out; seeing nothing is not positive evidence, which is
        # the difference between the two looking arms.
        for side in (-1.0, 1.0):
            if blocked_beyond(layout, grid, side) >= 40:
                ruled_out.add(side)
        if ruled_out:
            break

    choice = 0.0
    if len(ruled_out) == 1:
        choice = -next(iter(ruled_out))
    elif arm == "look_once" and visited:
        # Nothing ruled out after looking: commit to the one looked at. This
        # is the inference the arm cannot strictly justify, and naming it is
        # the point of running the conservative arm beside it.
        barrier = next(c for c in layout.crevices if c.has_neck)
        choice = float(np.sign(visited[0][0] - barrier.cx))

    final = replace(layout, start=position)
    guide = gap_waypoint(layout, choice) if choice else None
    leg = drive_local(final, sensor=Watched(), initial_grid=grid, guide=guide)
    legs.append(leg)
    note = (f"ruled out {sorted(ruled_out)}" if ruled_out
            else f"looked at {len(visited)}, nothing ruled out")
    return measure(layout, arm, horizon, viable, legs, look_distance,
                   fired_at, note)


def measure(layout: Layout, arm: str, horizon: float, viable: int, legs: list,
            look_distance: float, fired_at: dict, note: str) -> dict:
    path = np.vstack([leg.path for leg in legs])
    distance = float(sum(leg.distance_m for leg in legs))
    reached = bool(legs[-1].success)
    took = first_gap(layout, path)
    first = fired_at["first"]
    return dict(
        arm=arm, horizon_m=horizon, viable_gap=viable,
        reached=int(reached), took_gap=took,
        took_viable=int(took == viable),
        distance_m=round(distance, 3),
        look_distance_m=round(look_distance, 3),
        legs=len(legs),
        min_clearance_m=round(min(leg.min_clearance_m for leg in legs), 4),
        detector_fired=int(fired_at["count"] > 0),
        detector_scans=fired_at["scans"],
        detector_fired_scans=fired_at["count"],
        fired_at_y=round(float(first[0][1]), 2) if first else "",
        ways_on=first[1].ways_on if first else 0,
        hidden_m2=round(first[1].worst_hidden_m2, 1) if first else 0.0,
        note=note, reason=legs[-1].reason,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=int, default=16)
    parser.add_argument("--horizons", type=float, nargs="+", default=[3.0])
    parser.add_argument("--seed", type=int, default=20261202)
    parser.add_argument("--out", type=Path,
                        default=Path("results/crevice/ask.csv"))
    args = parser.parse_args()

    rng = np.random.default_rng(args.seed)
    rows: list[dict] = []
    built = 0
    while built < args.pairs:
        pair = vantage_pair(rng, horizon=min(args.horizons))
        if pair is None:
            break
        for horizon in sorted(set(args.horizons)):
            for viable, layout in zip((-1, 1), pair):
                for arm in ARMS:
                    row = run_arm(layout, arm, horizon, viable)
                    row.update(pair=built)
                    rows.append(row)
        built += 1
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print(f"  pair {built} done ({len(rows)} drives)", flush=True)

    print(f"\n{len(rows)} drives over {built} pairs\n")
    for horizon in sorted({r["horizon_m"] for r in rows}):
        sub = [r for r in rows if r["horizon_m"] == horizon]
        print(f"  {horizon:.0f} m sensor")
        print(f"    {'arm':12s}{'took viable':>13s}{'reached':>10s}"
              f"{'median m':>10s}{'looking m':>11s}{'both worlds':>13s}")
        for arm in ARMS:
            got = [r for r in sub if r["arm"] == arm]
            per = {}
            for r in got:
                per.setdefault(r["pair"], []).append(r["took_viable"])
            both = sum(1 for v in per.values() if all(v))
            print(f"    {arm:12s}{sum(r['took_viable'] for r in got):6d}/"
                  f"{len(got):<6d}{sum(r['reached'] for r in got):6d}/"
                  f"{len(got):<3d}"
                  f"{np.median([r['distance_m'] for r in got]):9.1f}"
                  f"{np.median([r['look_distance_m'] for r in got]):10.1f}"
                  f"{both:8d}/{len(per):<4d}")
        fired = [r for r in sub if r["arm"] == "greedy"]
        print(f"\n    ignorance detector, on the greedy arm: fired on "
              f"{sum(r['detector_fired'] for r in fired)}/{len(fired)} drives, "
              f"first at median y="
              f"{np.median([float(r['fired_at_y']) for r in fired if r['fired_at_y'] != '']):.2f}")
        print()
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
