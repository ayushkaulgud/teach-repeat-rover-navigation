"""Worlds where the answer is gettable, but not on the way to the goal.

A world built so a planner always fails is worthless. Put an invisible trap on
whatever route the greedy planner picks and it fails every time, and the only
thing demonstrated is that we placed the trap. A reviewer dismisses that in one
sentence, and should.

What survives that objection is a failure of the *policy* rather than of the
world. A greedy local planner drives toward the goal and picks up information
incidentally. If the decisive fact sits off that path, it never acquires it,
even though the fact was there to be had. Nothing is rigged: the information
is present, reachable, and within sensor range, and the planner misses it
because of where it chose to go.

These worlds make that concrete. A barrier with two openings, a dead-end
pocket behind exactly one of them, and a roof close enough to the barrier that
standing at the mouth of its own opening reveals it. The greedy route goes to
the nearer opening and commits. A policy that looks at both mouths before
committing learns which is which, and pays lateral distance to do it.

The property is verified rather than assumed. ``resolving_vantage`` runs the
real sensor from each opening mouth and reports what each one actually reveals,
and ``vantage_pair`` only returns worlds where looking resolves the question
and arriving at the nearer mouth alone does not.

Usage:
    python src/crevice_vantage.py          # build some and report the checks
"""

from __future__ import annotations

import sys
from dataclasses import replace
from pathlib import Path
from typing import Optional

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_matched_gap_study import check_pair
from crevice_planners import BLOCKED, OCCLUDED, UNKNOWN, SensorModel
from crevice_world import DEFAULT_RESOLUTION_M as RES
from crevice_world import Crevice, Layout

Array = np.ndarray


def gap_mouths(layout: Layout, standoff: float = 0.75
               ) -> list[tuple[float, np.ndarray]]:
    """Each opening's signed offset and a pose just short of it.

    The mouth is on the approach side, not inside the gap: a rover that has
    entered the gap has already committed, so a vantage there measures nothing
    about choosing.
    """
    barrier = next(c for c in layout.crevices if c.has_neck)
    axis = np.array((np.cos(barrier.angle), np.sin(barrier.angle)))
    normal = np.array((-axis[1], axis[0]))
    if float(normal @ (layout.goal - layout.start)) < 0.0:
        normal = -normal
    centre = np.array((barrier.cx, barrier.cy))
    out = []
    for offset, _ in barrier.necks:
        pose = centre + offset * axis - (barrier.half_width + standoff) * normal
        out.append((float(np.sign(offset)), pose))
    return out


def seen_from(layout: Layout, pose: np.ndarray, horizon: float) -> Array:
    grid = np.full(layout.grid_shape(RES), UNKNOWN, np.uint8)
    SensorModel(range_m=horizon).observe(layout, np.asarray(pose, float),
                                         grid, RES)
    return grid


def roof_cells_seen(layout: Layout, grid: Array) -> int:
    """How much of the pocket roof this belief actually contains."""
    roof = layout.crevices[-1]
    xs, ys = layout.cell_centres(RES)
    band = ((np.abs(ys - roof.cy) < roof.half_width + 0.25)
            & (np.abs(xs - roof.cx) < roof.half_length))
    return int((band & np.isin(grid, (BLOCKED, OCCLUDED))).sum())


def resolving_vantage(layout: Layout, horizon: float) -> dict:
    """What each opening's mouth reveals about the pocket, measured.

    Returns the roof cells visible from each mouth and from the start. The
    world is only useful if one mouth reveals the roof and the start does not,
    because that is exactly the asymmetry a greedy route fails to exploit.
    """
    mouths = gap_mouths(layout)
    from_start = roof_cells_seen(layout, seen_from(layout, layout.start, horizon))
    per_mouth = {side: roof_cells_seen(layout, seen_from(layout, pose, horizon))
                 for side, pose in mouths}
    return dict(from_start=from_start, per_mouth=per_mouth,
                mouths={side: pose for side, pose in mouths})


def vantage_pair(rng: np.random.Generator, *, horizon: float = 3.0,
                 reveal_cells: int = 40, attempts: int = 400,
                 depth: Optional[float] = None, require_vantage: bool = True
                 ) -> Optional[tuple[Layout, Layout]]:
    """Two worlds identical on approach, with the pocket on opposite sides.

    Kept only when looking actually resolves the question at this horizon:
    the mouth beside the pocket must reveal the roof, the start must reveal
    none of it, and that must hold in both worlds of the pair. Worlds that
    fail the check are discarded rather than patched, so the property is a
    measured fact about every fixture rather than a claim about the design.
    """
    x, y = 10.0, 5.5
    for _ in range(attempts):
        offset = rng.uniform(2.6, 3.6)
        half_gap = rng.uniform(0.95, 1.25)
        # Close enough to the barrier that a mouth can see it, far enough that
        # the start cannot. Both ends of that are checked below, not assumed.
        pocket_depth = rng.uniform(1.4, 2.1) if depth is None else float(depth)
        roof_y = y + pocket_depth
        barrier = Crevice(x, y, 10.5, 0.30, 0, -offset, half_gap,
                          ((offset, half_gap),))
        divider = Crevice(x, (y + roof_y) / 2, (roof_y - y) / 2 + 0.2, 0.30,
                          np.pi / 2)
        common = Layout((barrier, divider),
                        np.array((x + rng.uniform(-1.5, 1.5), 1.2)),
                        np.pi / 2, np.array((x, 12.8)), 20.0, 14.0)
        if common.clearance(*common.start) <= 0.0:
            continue

        # 5.2 m, matching the generator this one was derived from. An earlier
        # version used half_gap + 0.9, about 2.1 m, chosen so the roof would be
        # visible from the opening's mouth. That is long enough to see and far
        # too short to enclose: in a 20 m world with the divider at x = 10 it
        # leaves the outboard side open, so both openings reached the goal, the
        # pocket was not a pocket, and every number measured off those worlds
        # was measuring which opening was nearer.
        pair = tuple(
            replace(common, crevices=(*common.crevices,
                                      Crevice(x - viable * 5.0, roof_y,
                                              5.2, 0.30, 0)))
            for viable in (-1, 1))

        # The enclosure check the original generator already had. Not applying
        # it to a new generator was the actual mistake; the short roof was only
        # how it showed up.
        try:
            check_pair(pair)
        except Exception:
            continue

        if not require_vantage:
            # Depth is being swept deliberately, so the visibility checks are
            # the measurement rather than an admission criterion.
            if all(l.clearance(*l.goal) > 0.0 for l in pair):
                return pair
            continue

        ok = True
        for viable, layout in zip((-1, 1), pair):
            if layout.clearance(*layout.goal) <= 0.0:
                ok = False
                break
            check = resolving_vantage(layout, horizon)
            # The mouth beside the pocket must reveal it...
            if check["per_mouth"].get(float(-viable), 0) < reveal_cells:
                ok = False
                break
            # ...and the approach must not give it away for free.
            if check["from_start"] > 0:
                ok = False
                break
        if ok:
            return pair
    return None


def main() -> int:
    rng = np.random.default_rng(7)
    print("Vantage worlds: is the answer really gettable, and really not free?")
    print()
    built = 0
    for attempt in range(6):
        pair = vantage_pair(rng)
        if pair is None:
            print("  (generator gave up)")
            continue
        built += 1
        for viable, layout in zip((-1, 1), pair):
            check = resolving_vantage(layout, 3.0)
            per = {int(k): v for k, v in check["per_mouth"].items()}
            print(f"  pair {built} viable={viable:+d}  roof cells seen "
                  f"from start {check['from_start']:4d}   "
                  f"from left mouth {per.get(-1, 0):4d}   "
                  f"from right mouth {per.get(1, 0):4d}")
    print()
    print("  A world is kept only when the mouth beside the pocket reveals it")
    print("  and the start reveals none of it, so the asymmetry is measured.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
