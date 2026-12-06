"""Matched Freiburg repeat tests for map resolution and safer route following."""
from __future__ import annotations

import argparse
import csv
import heapq
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np
import pybullet as bullet
from scipy.spatial import cKDTree

from closed_loop_benchmark import build_localiser, run_trial
from closed_loop_icp import ICPLocalizer, SimulatedLidar
from recorded_demo import BODY_RADIUS, MARGIN, RES, ROOT, RecordedMap, read_log, resample
from recorded_demo import astar_path
from repeat_disturbance_benchmark import OfflineReference, _steer

NEIGHBORS = ((1, 0), (0, 1), (-1, 0), (0, -1),
             (1, 1), (1, -1), (-1, 1), (-1, -1))
MIN_TRACKING_MARGIN_M = 0.25
SIMULATION_MODES = ("exact", "closed-loop ICP")
CALIBRATED_MODE = "calibrated ICP"
CALIBRATED_SLOW_MODE = "calibrated ICP 1 Hz"
CALIBRATED_FLOOR_MODE = "calibrated ICP with residual floor"


def recovery_localiser(mode, world, start, seed):
    if mode not in (CALIBRATED_MODE, CALIBRATED_SLOW_MODE, CALIBRATED_FLOOR_MODE):
        return build_localiser(mode, world, start, seed)
    # Selected from independent flat-floor Husky maneuvers.
    period = 1.0 if mode == CALIBRATED_SLOW_MODE else 0.5
    return ICPLocalizer(world.obstacle_xy, start, update_period_s=period,
                        slip=0.08, heading_slip=-0.575,
                        min_residual_limit_m=0.10 if mode == CALIBRATED_FLOOR_MODE else 0.0,
                        lidar=SimulatedLidar(seed=seed + 7), seed=seed)


def clearance_route(world, start):
    """Search through safe cells, favoring proximity to the taught route."""
    start_xy = np.asarray(start[:2])
    goal = world.reference[-1]
    source, target = world.cell(start_xy), world.cell(goal)
    if min(world.clearance(start_xy), world.clearance(goal)) < MARGIN:
        return None

    resolution = world.resolution
    grid = np.indices(world.shape).transpose(1, 2, 0)
    centers = world.origin + (grid + 0.5) * resolution
    route_distance = cKDTree(world.reference).query(centers.reshape(-1, 2))[0]
    guide_cost = route_distance.reshape(tuple(world.shape))
    clearance = world.distance - BODY_RADIUS
    safe = clearance >= MARGIN
    # Penalize low clearance without setting a harder threshold that can hide failures.
    weights = 1 + 1.8 * guide_cost + 0.5 * np.maximum(0.6 - clearance, 0.0) / 0.6

    frontier = [(math.dist(source, target), 0.0, source)]
    cost = {source: 0.0}
    parent = {}
    width, height = world.shape
    while frontier:
        _, known, cell = heapq.heappop(frontier)
        if known > cost[cell]:
            continue
        if cell == target:
            break
        x, y = cell
        for dx, dy in NEIGHBORS:
            nx, ny = n = (x + dx, y + dy)
            if not (0 <= nx < width and 0 <= ny < height and safe[n]):
                continue
            if dx and dy and not (safe[nx, y] and safe[x, ny]):
                continue
            step = known + math.hypot(dx, dy) * weights[n]
            if step < cost.get(n, math.inf):
                cost[n], parent[n] = step, cell
                heapq.heappush(frontier, (step + math.dist(n, target), step, n))
    else:
        return None

    cells = [target]
    while cells[-1] != source:
        cells.append(parent[cells[-1]])
    path = np.vstack((start_xy, centers[tuple(np.array(cells[::-1]).T)], goal))
    return resample(path, step=min(resolution / 2, .05))


class ClearanceReference:
    """Use a short, screened lookahead and monotone progress along the route."""

    def __init__(self, path):
        self.path = path
        self.index = 0
        self.arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]

    def target(self, xy, heading, world, elapsed):
        # Bounds prevent pose noise or nearby switchbacks from advancing several metres.
        low = np.searchsorted(self.arc, max(0, self.arc[self.index] - 0.8))
        high = np.searchsorted(self.arc, self.arc[self.index] + 1.5, side="right")
        nearest = low + int(np.argmin(np.sum((self.path[low:high] - xy) ** 2, axis=1)))
        self.index = max(self.index, nearest)
        cross_track = float(np.linalg.norm(self.path[nearest] - xy))
        last = len(self.path) - 1
        look = min(int(np.searchsorted(self.arc, self.arc[self.index] + 0.78)), last)
        while look > self.index + 1:
            if world.clear_path(np.vstack((xy, self.path[look])), MIN_TRACKING_MARGIN_M):
                break
            look = max(self.index + 1, look - 3)
        return self.path[look], cross_track


def slow_corner_steer(target, xy, heading, cross_track):
    delta = target - xy
    error = (math.atan2(delta[1], delta[0]) - heading + math.pi) % (2 * math.pi) - math.pi
    speed = min(0.70, 1.5 * np.linalg.norm(delta))
    speed *= max(0.0, math.cos(error)) ** 4
    if abs(error) > 0.66:
        speed = 0.0
    if cross_track > 0.5:
        speed *= 0.8
    turn = float(np.clip(2.5 * error, -1.5, 1.5))
    return speed, turn


def guarded_navigation(world, start):
    path = clearance_route(world, start)
    return path, ClearanceReference(path) if path is not None else None, slow_corner_steer


def fallback_navigation(world, start):
    """Preserve taught waypoints when feasible and repair rejected routes."""
    path = astar_path(world, start)
    if path is None or not world.clear_path(path, MARGIN):
        path = clearance_route(world, start)
    if path is None:
        return None, None, _steer
    return path, OfflineReference(resample(path)), _steer


NAVIGATORS = {
    "Local A*": None,
    "Clearance-aware route": guarded_navigation,
    "Fallback A*": fallback_navigation,
}


def read_routes(path):
    with path.open(encoding="utf8") as file:
        return json.load(file)["selected"]


def run(routes, resolutions, modes, offsets, save_traces, methods):
    rows, traces = [], []
    bullet.connect(bullet.DIRECT)
    try:
        for rank, route in routes:
            start, stop = route["scan_start"], route["scan_stop"]
            poses, points = read_log(map_start=max(0, start - 60), map_stop=stop + 60)
            for resolution in resolutions:
                world = RecordedMap(poses, points, start, stop, resolution=resolution)
                forward = world.reference[1] - world.reference[0]
                forward /= np.linalg.norm(forward)
                normal = np.array([-forward[1], forward[0]])
                heading = math.atan2(forward[1], forward[0])
                for trial, offset in enumerate(offsets):
                    initial = (*(world.reference[0] + normal * offset), heading)
                    for mode in modes:
                        for label in methods:
                            navigator = NAVIGATORS[label]
                            trace = [] if save_traces else None
                            row = run_trial(world, label, None, initial, mode,
                                            seed=9000 + trial, navigation=navigator,
                                            detailed_outcomes=True, trace_rows=trace,
                                            localiser_factory=recovery_localiser)
                            split = "development" if rank <= 3 else "holdout" if rank <= 5 else "confirmation"
                            record = {"route": f"{start}-{stop - 1}", "rank": rank,
                                      "split": split,
                                      "grid_m": resolution, "offset_m": offset, "mode": mode,
                                      "method": label, "seed": 9000 + trial, **row}
                            rows.append(record)
                            if trace:
                                match = {key: record[key] for key in
                                         ("route", "rank", "split", "grid_m", "offset_m",
                                          "mode", "method", "seed")}
                                traces.extend({**match, "seconds": round(t, 3),
                                               "x_m": round(x, 4), "y_m": round(y, 4)}
                                              for t, x, y in trace)
                            print(f"{record['route']} {resolution:.2f} {offset:+.2f} {mode:15} "
                                  f"{label:22} {record['stop_reason']:19} "
                                  f"{record.get('closest_approach_m', '')}", flush=True)
    finally:
        bullet.disconnect()
    return rows, traces


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split", choices=("development", "holdout", "all"), default="all")
    parser.add_argument("--route-file", type=Path, default=ROOT / "results/route_mining/summary.json")
    parser.add_argument("--ranks", type=int, nargs="+", default=range(1, 6))
    parser.add_argument("--resolutions", type=float, nargs="+", default=(RES, 0.10))
    parser.add_argument("--modes", choices=(*SIMULATION_MODES, CALIBRATED_MODE,
                        CALIBRATED_SLOW_MODE, CALIBRATED_FLOOR_MODE),
                        nargs="+", default=SIMULATION_MODES)
    parser.add_argument("--methods", choices=tuple(NAVIGATORS), nargs="+",
                        default=("Local A*", "Clearance-aware route"))
    parser.add_argument("--offsets", type=float, nargs="+", default=(0.8, -0.8))
    parser.add_argument("--out", type=Path, default=ROOT / "results/recovery/trials.csv")
    parser.add_argument("--traces", type=Path)
    args = parser.parse_args()
    if any(not np.isfinite(m) or m <= 0 for m in args.resolutions):
        parser.error("map resolutions must be positive")
    if any(not np.isfinite(m) for m in args.offsets):
        parser.error("offsets must be finite")
    selected = enumerate(read_routes(args.route_file), start=1)
    routes = [(rank, row) for rank, row in selected if rank in args.ranks and
              (args.split == "all" or (rank <= 3) == (args.split == "development"))]
    if not routes:
        parser.error("no routes match the requested ranks and split")
    rows, traces = run(routes, args.resolutions, args.modes, args.offsets,
                       args.traces is not None, args.methods)
    assert len(rows) == (len(routes) * len(args.resolutions) * len(args.modes)
                         * len(args.offsets) * len(args.methods))
    write_csv(args.out, rows)
    if args.traces is not None:
        write_csv(args.traces, traces)
    print(dict(Counter(row["stop_reason"] for row in rows)), flush=True)


if __name__ == "__main__":
    main()
