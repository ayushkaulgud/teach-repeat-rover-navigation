"""Does a wall-spanning crack with one narrow neck defeat local autonomy?

The first probe (`crevice_autonomy_probe.py`) answered the prior question and
answered it against us: on slits with free ends, local planning never fails,
because a straight slit is convex and a convex obstacle can always be walked
around.  Nothing there needed a human.

A crack that runs from one wall to the other cannot be walked around.  It has
one crossable neck, and finding that neck is a search whose cost scales with
the crack's length rather than with the sensing horizon.  This probe measures
whether that geometry actually breaks a local planner, under both frontier
assumptions, before anyone records demonstrations on it.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import SensorModel, drive_local, plan_global
from crevice_world import Crevice, Layout

WORLD_W, WORLD_H = 20.0, 14.0


def necked_layout(cracks, *, neck_half: float = 1.0,
                  half_width: float = 0.35, start_x: float = 10.0) -> Layout:
    """Cracks given as (centre y, neck position as a fraction of width, angle degrees)."""
    crevices = []
    for cy, fraction, angle_deg in cracks:
        angle = np.radians(angle_deg)
        half_length = 0.5 * WORLD_W / max(np.cos(angle), 0.3) + 2.0
        crevices.append(Crevice(
            cx=WORLD_W / 2, cy=cy, half_length=half_length,
            half_width=half_width, angle=angle,
            neck_centre=(fraction - 0.5) * 2 * half_length,
            neck_half_width=neck_half))
    return Layout(tuple(crevices), np.array((start_x, 1.2)), np.pi / 2,
                  np.array((WORLD_W / 2, WORLD_H - 1.2)),
                  WORLD_W, WORLD_H, 0.42)


SCENARIOS = {
    "one crack, neck at 25%": [(7.0, 0.25, 0.0)],
    "one crack, neck at 70%": [(7.0, 0.70, 0.0)],
    "one tilted crack, neck at 25%": [(7.0, 0.25, 12.0)],
    "two cracks, necks 25% / 70%": [(4.8, 0.25, 8.0), (9.6, 0.70, -6.0)],
    "two cracks, both necks at 22%": [(4.8, 0.22, 8.0), (9.6, 0.22, -6.0)],
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--neck-half", type=float, default=1.0)
    parser.add_argument("--horizons", type=float, nargs="+", default=[3.0, 5.0])
    args = parser.parse_args()

    for name, cracks in SCENARIOS.items():
        base = necked_layout(cracks, neck_half=args.neck_half)
        reference = plan_global(base)
        print(f"\n{name}")
        if reference is None:
            print("  global A* with the full map: NO ROUTE -- neck is impassable, "
                  "widen it before recording")
            continue
        length = float(np.sum(np.linalg.norm(np.diff(reference, axis=0), axis=1)))
        straight = float(np.linalg.norm(base.goal - base.start))
        print(f"  global A* with the full map: {length:.1f} m "
              f"({length / straight:.2f}x straight line), "
              f"clearance {base.path_clearance(reference):.2f} m")
        for horizon in args.horizons:
            sensor = SensorModel(range_m=horizon)
            for optimistic in (True, False):
                reached = trials = 0
                reasons: dict[str, int] = {}
                detours: list[float] = []
                for dx in (-3.0, 0.0, 3.0):
                    layout = base.replace_start(10.0 + dx, 1.2, np.pi / 2)
                    if layout.clearance(*layout.start) <= 0.0:
                        continue
                    result = drive_local(layout, sensor=sensor,
                                         unknown_is_free=optimistic)
                    trials += 1
                    reached += result.success
                    if result.success:
                        detours.append(result.distance_m / length)
                    else:
                        reasons[result.reason] = reasons.get(result.reason, 0) + 1
                label = "optimistic " if optimistic else "conservative"
                extra = (f"  median {np.median(detours):.2f}x global" if detours
                         else f"  {reasons}")
                print(f"    {horizon:3.0f} m horizon, {label}: "
                      f"{reached}/{trials} reached goal{extra}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
