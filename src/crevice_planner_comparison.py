"""Paired crevice comparison with one bounded-curvature path follower."""

from __future__ import annotations

import argparse
import csv
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import binary_dilation, generate_binary_structure

from crevice_planners import BLOCKED, OCCLUDED, SensorModel, _frontier_targets, astar
from crevice_transfer import StartGoalManoeuvre, follow
from crevice_transfer_study import perturb
from crevice_world import load_demonstrations


RESOLUTION = .20
REPLAN_METRES = 1.6
SCAN_RANGE_METRES = 3.0
METHODS = ("coupled_dmp", "adaptive_spline", "full_map_replan", "scan_only_replan")


def similarity_align(path, start, goal):
    """Use the same start-to-goal similarity transform as the DMP forcing term."""
    old = path[-1] - path[0]
    new = goal - start
    if old @ old <= 1e-12:
        raise ValueError("Demonstration start and goal must be distinct")
    old_frame = np.array((old, (-old[1], old[0])))
    new_frame = np.array((new, (-new[1], new[0])))
    return (path - path[0]) @ old_frame.T @ new_frame / (old @ old) + start


def grid_mask(layout):
    x, y = layout.cell_centres(RESOLUTION)
    return layout.clearance(x, y)


def grid_reference(layout, start, mask, cost=None, grid=None):
    source = layout.to_cell(start, RESOLUTION)
    target = layout.to_cell(layout.goal, RESOLUTION)
    passable = mask.copy()
    passable[source] = True
    cells = astar(passable, source, target, cost=cost)
    if cells is None and grid is not None:
        for frontier in _frontier_targets(grid, passable, source, target) or ():
            cells = astar(passable, source, frontier, cost=cost)
            if cells is not None:
                break
    if cells is None or len(cells) < 2:
        return None
    path = np.vstack((start, (cells[1:, ::-1] + .5) * RESOLUTION))
    if tuple(cells[-1]) == target:
        path[-1] = layout.goal
    return path


def spline_candidates(path):
    segment = np.linalg.norm(np.diff(path, axis=0), axis=1)
    arc = np.r_[0., np.cumsum(segment)]
    keep = np.r_[True, segment > 1e-8]
    arc, path = arc[keep], path[keep]
    if len(path) < 2:
        return
    for spacing in (.45, .75, 1.15):
        knots = np.unique(np.r_[np.arange(0, arc[-1], spacing), arc[-1]])
        control = np.column_stack([np.interp(knots, arc, path[:, i]) for i in range(2)])
        spline = CubicSpline(knots, control, bc_type="natural")
        yield spline(np.linspace(0, arc[-1], int(np.ceil(arc[-1] / .04)) + 1))


def adaptive_spline(demo, layout, map_clearance, route):
    """Re-anchor a demo spline, with smoothed full-map routes as alternatives."""
    aligned = similarity_align(demo.path, layout.start, layout.goal)
    safe_route = grid_reference(layout, layout.start, map_clearance > .10,
                                cost=.75 * np.exp(-np.maximum(map_clearance, 0) / .45))
    best = None
    for path in (aligned, safe_route, route):
        if path is None:
            continue
        for candidate in spline_candidates(path):
            clearance = layout.path_clearance(candidate)
            if clearance < .08:
                continue
            delta = np.diff(candidate, axis=0)
            lengths = np.linalg.norm(delta, axis=1)
            turn = np.diff(np.unwrap(np.arctan2(delta[:, 1], delta[:, 0])))
            bend = np.sum(turn ** 2 / np.maximum(.5 * (lengths[:-1] + lengths[1:]), .01))
            score = lengths.sum() + .35 * bend - 2 * min(clearance, .5)
            if best is None or score < best[0]:
                best = score, candidate
    return None if best is None else best[1]


def run_case(payload):
    demo, layout, strength, trial = payload
    if layout.clearance(*layout.start) <= 0:
        return []
    eligibility_started = time.perf_counter()
    clearance = grid_mask(layout)
    map_s = time.perf_counter() - eligibility_started
    route = grid_reference(layout, layout.start, clearance > 0)
    route_s = time.perf_counter() - eligibility_started - map_s
    if route is None:
        return []
    model = StartGoalManoeuvre.learn(demo)
    budget = 4 * float(np.linalg.norm(layout.goal - layout.start))
    rows = []
    for method in METHODS:
        planning_s, replans = 0., 0
        began = time.perf_counter()
        kwargs = {}
        if method == "coupled_dmp":
            reference = model.reference(layout)
        elif method == "adaptive_spline":
            planning_s += map_s + route_s
            reference = adaptive_spline(demo, layout, clearance, route)
        else:
            # Initial callback immediately replaces this placeholder. The
            # scan-only planner never receives the full-map route or clearance.
            reference = np.vstack((layout.start, layout.goal))
            scan_only = method == "scan_only_replan"
            inflation = int(np.ceil(layout.rover_radius / RESOLUTION))
            if not scan_only:
                planning_s += map_s
                conservative = clearance > .20
                uninflated = clearance > 0.
                cost = .75 * np.exp(-np.maximum(clearance, 0.) / .45)

            def replan(grid, believed, resolution):
                nonlocal replans, planning_s
                tic = time.perf_counter()
                if scan_only:
                    occupied = (grid == BLOCKED) | (grid == OCCLUDED)
                    mask = ~binary_dilation(occupied, generate_binary_structure(2, 2),
                                            iterations=inflation)
                    path = grid_reference(layout, believed, mask, grid=grid)
                else:
                    path = grid_reference(layout, believed, conservative, cost=cost)
                    if path is None:
                        path = grid_reference(layout, believed, uninflated, cost=cost)
                planning_s += time.perf_counter() - tic
                replans += 1
                return path

            kwargs = dict(reanchor=replan, sensor=SensorModel(range_m=SCAN_RANGE_METRES),
                          reanchor_every_m=REPLAN_METRES, resolution=RESOLUTION,
                          stop_on_missing_reference=True)
        setup_s = planning_s
        planning_s += time.perf_counter() - began
        result = None if reference is None else follow(layout, reference, budget_m=budget, **kwargs)
        elapsed = time.perf_counter() - began + setup_s
        rows.append(dict(demo=demo.index, strength=strength, trial=trial, method=method,
                         completed=int(result is not None and result.success),
                         collided=int(result is not None and result.reason == "collision"),
                         reason="no clearance-screened spline" if result is None else result.reason,
                         clearance_m=None if result is None else round(result.min_clearance_m, 5),
                         distance_m=0. if result is None else round(result.distance_m, 4),
                         planning_ms=round(1000 * planning_s, 3), runtime_ms=round(1000 * elapsed, 3),
                         replans=replans))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos_branching.json")
    parser.add_argument("--out", type=Path, default=Path("results/crevice/planner_comparison.csv"))
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--trials", type=int, default=3)
    parser.add_argument("--seed", type=int, default=20261129)
    args = parser.parse_args()
    if min(args.jobs, args.trials) < 1:
        parser.error("jobs and trials must be positive")
    rng = np.random.default_rng(args.seed)
    cases = [(demo, demo.layout if strength == 0 else perturb(demo.layout, rng, strength=strength),
              strength, trial)
             for demo in load_demonstrations(args.demos)
             for strength in (0., .5, 1., 1.5)
             for trial in range(1 if strength == 0 else args.trials)]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    with (ProcessPoolExecutor(max_workers=args.jobs) as pool,
          args.out.open("w", newline="") as handle):
        writer = None
        for case in pool.map(run_case, cases):
            if not case:
                continue
            if writer is None:
                writer = csv.DictWriter(handle, fieldnames=case[0].keys())
                writer.writeheader()
            writer.writerows(case)
            handle.flush()
            rows.extend(case)
    if not rows:
        raise RuntimeError("No feasible cases")
    eligible = len(rows) // len(METHODS)
    print(json.dumps(dict(generated_cases=len(cases), evaluated_cases=eligible,
                          excluded_cases=len(cases) - eligible)), flush=True)
    for method in METHODS:
        subset = [r for r in rows if r["method"] == method]
        print(json.dumps(dict(method=method, trials=len(subset),
                              completed=sum(r["completed"] for r in subset),
                              collided=sum(r["collided"] for r in subset))), flush=True)


if __name__ == "__main__":
    main()
