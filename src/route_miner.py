"""Mine naturally complex, feasible routes from the full Freiburg campus log.

The earlier benchmarks hand-picked two or three scan windows.  Hand-picking
invites the criticism that the route was chosen after seeing which planner it
favoured.  This module instead scans the whole 15,683-scan log, scores every
candidate window against difficulty properties declared *before* any planner
runs, and writes the ranked table to disk.

Difficulty properties, all computed from the recorded route and the recorded
laser returns only:

================  ==========================================================
Property          Measurement
================  ==========================================================
Curvature         Total absolute heading change along the route (rad)
Distinct turns    Count of sustained heading changes above 20 degrees
Tortuosity        Path length divided by straight start-to-goal distance
Obstacle exposure Fraction of route samples within 1.5 m of an obstacle
Tightest section  Minimum body clearance along the route
Shape complexity  Number of signed-curvature reversals
Feasibility       The whole body footprint stays clear by MARGIN
================  ==========================================================

Run from the repository root::

    python src/route_miner.py --window 250 --stride 125 --top 5

Outputs land in ``results/route_mining/``.  Nothing here drives a simulator;
the miner only selects routes so the planner comparison that follows is
measured on segments chosen by geometry rather than by outcome.
"""

from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

from recorded_demo import BODY_RADIUS, LOG, MARGIN, RES, resample

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/route_mining"

EXPOSURE_RADIUS_M = 1.5
TURN_THRESHOLD_RAD = math.radians(20.0)
MAP_PAD_SCANS = 60


def read_all_scans(stride: int = 3):
    """Return every logged pose and the laser endpoints of every scan.

    ``stride`` subsamples beams within a scan exactly as ``read_log`` does, so
    the mined maps use the same observation density as the existing benchmarks.
    """
    poses, endpoints = [], []
    with gzip.open(LOG, "rt", errors="replace") as source:
        for line in source:
            if not line.startswith("FLASER "):
                continue
            fields = line.split()
            count = int(fields[1])
            pose = np.array(fields[count + 5:count + 8], float)
            ranges = np.array(fields[2:count + 2:stride], float)
            angles = np.linspace(-np.pi / 2, np.pi / 2, count)[::stride] + pose[2]
            valid = (ranges > 0.2) & (ranges < 25)
            endpoints.append(np.column_stack((
                pose[0] + ranges[valid] * np.cos(angles[valid]),
                pose[1] + ranges[valid] * np.sin(angles[valid]),
            )))
            poses.append(pose)
    return np.asarray(poses), endpoints


def _local_clearance_field(points, route, resolution=RES):
    """Build an occupancy grid and Euclidean distance field around one route."""
    origin = route.min(axis=0) - 8.0
    shape = np.ceil((route.max(axis=0) + 8.0 - origin) / resolution).astype(int)
    cells = np.floor((points - origin) / resolution).astype(int)
    inside = np.all((cells >= 0) & (cells < shape), axis=1)
    hits = np.zeros(tuple(shape), dtype=np.uint16)
    np.add.at(hits, (cells[inside, 0], cells[inside, 1]), 1)
    occupied = hits >= 3
    distance = distance_transform_edt(~occupied) * resolution
    return origin, shape, occupied, distance


def _clearance_along(route, origin, shape, distance):
    cells = np.floor((route - origin) / RES).astype(int)
    inside = np.all((cells >= 0) & (cells < shape), axis=1)
    values = np.full(len(route), -BODY_RADIUS)
    values[inside] = distance[cells[inside, 0], cells[inside, 1]] - BODY_RADIUS
    return values


def score_window(poses, endpoints, start, stop):
    """Score one candidate scan window. Returns None if the route is degenerate."""
    route_poses = poses[start:stop, :2]
    if len(route_poses) < 10:
        return None
    route = resample(route_poses, 0.10)
    if len(route) < 20:
        return None

    span = float(np.linalg.norm(route[-1] - route[0]))
    length = float(np.linalg.norm(np.diff(route, axis=0), axis=1).sum())
    if span < 3.0 or length < 12.0:
        return None

    low = max(0, start - MAP_PAD_SCANS)
    high = min(len(endpoints), stop + MAP_PAD_SCANS)
    points = np.vstack(endpoints[low:high:3])
    origin, shape, occupied, distance = _local_clearance_field(points, route)
    clearance = _clearance_along(route, origin, shape, distance)

    segments = np.diff(route, axis=0)
    headings = np.unwrap(np.arctan2(segments[:, 1], segments[:, 0]))
    delta = np.diff(headings)
    total_turn = float(np.abs(delta).sum())

    # Count sustained turns: accumulate same-signed heading change and close a
    # turn when the accumulation exceeds the threshold.
    turns, accumulator, sign = 0, 0.0, 0
    for value in delta:
        current = 1 if value > 0 else (-1 if value < 0 else 0)
        if current == 0:
            continue
        if current != sign:
            accumulator, sign = value, current
        else:
            accumulator += value
        if abs(accumulator) >= TURN_THRESHOLD_RAD:
            turns += 1
            accumulator, sign = 0.0, 0

    segment_lengths = np.linalg.norm(segments, axis=1)
    local_length = np.maximum((segment_lengths[:-1] + segment_lengths[1:]) / 2, 1e-8)
    curvature = delta / local_length
    smoothed = np.convolve(curvature, np.ones(9) / 9, mode="same")
    reversals = int(np.sum(np.diff(np.sign(smoothed)) != 0))

    exposure = float(np.mean(clearance < EXPOSURE_RADIUS_M))
    minimum_clearance = float(clearance.min())

    return {
        "scan_start": int(start),
        "scan_stop": int(stop),
        "route_length_m": round(length, 3),
        "straight_span_m": round(span, 3),
        "tortuosity": round(length / span, 4),
        "total_turning_rad": round(total_turn, 4),
        "turning_per_m_radpm": round(total_turn / length, 4),
        "distinct_turns": turns,
        "curvature_reversals": reversals,
        "obstacle_exposure_frac": round(exposure, 4),
        "minimum_route_clearance_m": round(minimum_clearance, 4),
        "feasible": bool(minimum_clearance >= MARGIN),
    }


def difficulty_rank(record):
    """Predeclared difficulty ordering.

    Declared before any planner is run on these windows.  Normalised so no
    single property dominates: turning demand per metre, tortuosity excess,
    obstacle exposure, and tightness each contribute.  Tightness uses the
    inverse of clearance above the screen so a 0.2 m corridor outranks a 2 m one.
    """
    turning = min(record["turning_per_m_radpm"] / 0.30, 1.0)
    tortuosity = min((record["tortuosity"] - 1.0) / 0.40, 1.0)
    exposure = record["obstacle_exposure_frac"]
    tightness = min(MARGIN / max(record["minimum_route_clearance_m"], MARGIN), 1.0)
    reversals = min(record["curvature_reversals"] / 12.0, 1.0)
    return round(0.30 * turning + 0.20 * tortuosity + 0.25 * exposure
                 + 0.15 * tightness + 0.10 * reversals, 5)


def mine(window=250, stride=125, top=5, minimum_separation=200):
    poses, endpoints = read_all_scans()
    records = []
    for start in range(0, len(poses) - window, stride):
        record = score_window(poses, endpoints, start, start + window)
        if record is not None:
            record["difficulty"] = difficulty_rank(record)
            records.append(record)

    feasible = [r for r in records if r["feasible"]]
    feasible.sort(key=lambda r: r["difficulty"], reverse=True)

    # Keep the hardest windows that do not overlap, so the selected routes are
    # distinct pieces of the campus rather than shifted copies of one corner.
    selected = []
    for record in feasible:
        if all(abs(record["scan_start"] - chosen["scan_start"]) >= minimum_separation
               for chosen in selected):
            selected.append(record)
        if len(selected) == top:
            break

    OUT.mkdir(parents=True, exist_ok=True)
    fields = list(records[0].keys()) if records else []
    with open(OUT / "candidates.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)

    summary = {
        "dataset": "Freiburg Campus 2004-07-14 raw CARMEN log",
        "logged_scans": int(len(poses)),
        "window_scans": window,
        "stride_scans": stride,
        "candidates_scored": len(records),
        "candidates_feasible": len(feasible),
        "selection_rule": (
            "Difficulty weights were declared in difficulty_rank before any "
            "planner was run on a mined window. Feasible windows only, and "
            "selected windows are at least {} scans apart.".format(minimum_separation)
        ),
        "difficulty_weights": {
            "turning_per_m": 0.30, "obstacle_exposure": 0.25,
            "tortuosity": 0.20, "tightness": 0.15, "curvature_reversals": 0.10,
        },
        "previously_used_windows": ["300-549", "1050-1299", "1800-2049"],
        "selected": selected,
    }
    with open(OUT / "summary.json", "w") as handle:
        json.dump(summary, handle, indent=2)
    return summary, records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--window", type=int, default=250)
    parser.add_argument("--stride", type=int, default=125)
    parser.add_argument("--top", type=int, default=5)
    arguments = parser.parse_args()
    summary, records = mine(arguments.window, arguments.stride, arguments.top)
    print(f"scored {summary['candidates_scored']} windows, "
          f"{summary['candidates_feasible']} feasible")
    for record in summary["selected"]:
        print(f"  {record['scan_start']}-{record['scan_stop'] - 1}: "
              f"difficulty={record['difficulty']} "
              f"turn/m={record['turning_per_m_radpm']} "
              f"tortuosity={record['tortuosity']} "
              f"exposure={record['obstacle_exposure_frac']} "
              f"min_clear={record['minimum_route_clearance_m']}")


if __name__ == "__main__":
    main()
