"""Compare matched gap hints on paired worlds with different hidden exits."""

from __future__ import annotations

import argparse
import csv
import json
import statistics
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.ndimage import label

from crevice_planners import SensorModel, drive_local, plan_global
from crevice_world import DEFAULT_RESOLUTION_M, Crevice, Layout


def make_pair(rng: np.random.Generator):
    """Keep approach geometry fixed and swap which pocket has a roof."""
    x, y = 10.0, 5.5
    offset = rng.uniform(2.5, 3.5)
    half_gap = rng.uniform(0.95, 1.25)
    roof = rng.uniform(9.6, 10.4)
    barrier = Crevice(x, y, 10.5, 0.30, 0, -offset, half_gap,
                      ((offset, half_gap),))
    divider = Crevice(x, (y + roof) / 2, (roof - y) / 2 + 0.20, 0.30, np.pi / 2)
    common = Layout((barrier, divider), np.array((x + rng.uniform(-2, 2), 1.2)),
                    np.pi / 2, np.array((x, 12.8)), 20.0, 14.0)
    return tuple(
        replace(common, crevices=(*common.crevices, Crevice(
            x - viable * 5, roof, 5.2, 0.30, 0)))
        for viable in (-1, 1)
    )


def check_pair(pair):
    """Check each labelled exit using footprint-inflated connectivity."""
    resolution = DEFAULT_RESOLUTION_M
    for viable, layout in zip((-1, 1), pair):
        barrier = layout.crevices[0]
        free = layout.free_grid(resolution)
        _, y = layout.cell_centres(resolution)
        free[y <= barrier.cy + barrier.half_width] = False
        components, _ = label(free)  # Four-connected and conservative at corners.
        goal_component = components[layout.to_cell(layout.goal, resolution)]
        if not goal_component or plan_global(layout) is None:
            raise ValueError("Paired fixture has no feasible start-to-goal route")
        for side, (centre, _) in zip((-1, 1), barrier.necks):
            mouth = (barrier.cx + centre, barrier.cy + 1.0)
            region = components[layout.to_cell(mouth, resolution)]
            if not region or (region == goal_component) != (side == viable):
                raise ValueError("Paired fixture has incorrect pocket connectivity")


def first_gap(layout, path):
    """Return the first opening entered across the barrier centerline."""
    barrier = layout.crevices[0]
    for a, b in zip(path, path[1:]):
        if a[1] < barrier.cy <= b[1]:
            t = (barrier.cy - a[1]) / (b[1] - a[1])
            x = float(a[0] + t * (b[0] - a[0]) - barrier.cx)
            if layout.clearance(x + barrier.cx, barrier.cy) <= 0:
                return 0
            for side, (centre, width) in zip((-1, 1), barrier.necks):
                if abs(x - centre) < width:
                    return side
            return 0
    return 0


class RecordApproach:
    """Record the planner's actual map inputs through the last pre-crossing scan."""

    def __init__(self, sensor):
        self.sensor = sensor
        self.frames = []
        self.crossed = False

    def observe(self, layout, position, grid, resolution, record_offset=None):
        self.sensor.observe(layout, position, grid, resolution, record_offset)
        self.crossed |= position[1] >= layout.crevices[0].cy
        if not self.crossed:
            self.frames.append((tuple(position), grid.tobytes()))


def run(count, seed, horizons):
    rng = np.random.default_rng(seed)
    for pair_id in range(count):
        pair = make_pair(rng)
        check_pair(pair)
        for horizon in horizons:
            by_hint = {}
            for hint in (0, -1, 1):
                rows, histories = [], []
                for viable, layout in zip((-1, 1), pair):
                    barrier = layout.crevices[0]
                    guide = None
                    if hint:
                        centre = barrier.necks[int(hint > 0)][0]
                        guide = np.array([[barrier.cx + centre, barrier.cy]])
                    recorder = RecordApproach(SensorModel(range_m=horizon))
                    result = drive_local(layout, sensor=recorder, guide=guide)
                    first = first_gap(layout, result.path)
                    histories.append(recorder.frames)
                    rows.append(dict(
                        pair=pair_id, sensor_range_m=horizon, viable_gap=viable,
                        hint=hint, condition=("none" if hint == 0 else
                                              "correct" if hint == viable else "wrong"),
                        first_gap=first, first_gap_viable=int(first == viable),
                        entered_decoy=int(first == -viable), reached=int(result.success),
                        collision=int(result.min_clearance_m <= 0),
                        distance_m=result.distance_m, reason=result.reason,
                        min_clearance_m=result.min_clearance_m,
                    ))
                identical = int(histories[0] == histories[1] and bool(histories[0]))
                by_hint[hint] = rows
                for row in rows:
                    row["matched_approach"] = identical
            for hint, rows in by_hint.items():
                for row, baseline in zip(rows, by_hint[0]):
                    row["distance_delta_vs_none_m"] = row["distance_m"] - baseline["distance_m"]
                    yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=int, default=12)
    parser.add_argument("--seed", type=int, default=20261130)
    parser.add_argument("--horizons", type=float, nargs="+", default=[3, 6])
    parser.add_argument("--out", type=Path, default=Path("results/crevice/matched_gap.csv"))
    args = parser.parse_args()
    if args.pairs < 1 or any(not np.isfinite(h) or h <= 0 for h in args.horizons):
        parser.error("use a positive pair count and finite, positive horizons")
    rows = list(run(args.pairs, args.seed, sorted(set(args.horizons))))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for horizon in sorted(set(args.horizons)):
        for condition in ("none", "correct", "wrong"):
            subset = [r for r in rows if r["sensor_range_m"] == horizon
                      and r["condition"] == condition]
            print(json.dumps(dict(
                horizon_m=horizon, condition=condition, n=len(subset),
                **{key: sum(r[key] for r in subset) for key in (
                    "matched_approach", "first_gap_viable", "entered_decoy", "reached", "collision")},
                median_distance_delta_m=round(statistics.median(
                    r["distance_delta_vs_none_m"] for r in subset), 3),
            )))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
