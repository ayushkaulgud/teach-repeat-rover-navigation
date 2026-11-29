"""Mine naturally complex, feasible routes from the full Freiburg campus log.

The earlier benchmarks hand-picked two or three scan windows.  Hand-picking
invites the criticism that the route was chosen after seeing which planner it
favoured.  This module instead scans the whole log, scores every candidate
window against difficulty properties declared *before* any planner runs, and
writes the ranked table to disk.

Windows are cut to a fixed **arc length**, not a fixed scan count.  A scan
count is the wrong unit: the logger samples at a roughly constant rate, so a
fixed window covers whatever distance the vehicle happened to travel, and an
earlier version of this file produced candidate routes from 17.9 m to 31.3 m
long.  Comparing total turning across routes of such different lengths is not
meaningful, and the difficulty ranking inherited that flaw.  Cutting on arc
length holds every candidate to the same length, so the scores compare like
with like.

Difficulty properties, all computed from the recorded route and the recorded
laser returns only:

================  ==========================================================
Property          Measurement
================  ==========================================================
Curvature         Total absolute heading change per metre
Distinct turns    Count of sustained heading changes above 20 degrees
Tortuosity        Path length divided by straight start-to-goal distance
Obstacle exposure Fraction of route samples within 1.5 m of an obstacle
Tightest section  Minimum body clearance along the route
Shape complexity  Number of signed-curvature reversals
Feasibility       The whole body footprint stays clear by MARGIN
================  ==========================================================

Headings are measured on a lightly smoothed copy of the route, because at
0.10 m spacing the logger's own jitter registers as turning and inflates the
curvature of a straight line.

Run from the repository root::

    python src/route_miner.py --top 5
    python src/route_miner.py --log data/freiburg_campus/corrected.log.gz --top 5

A corrected CARMEN log is preferred where one is available: raw odometry drift
accumulates over a long window and can place laser returns on top of the
driven path, which understates clearance.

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

from recorded_demo import BODY_RADIUS, LOG, MARGIN, resample

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/route_mining"

EXPOSURE_RADIUS_M = 1.5
TURN_THRESHOLD_RAD = math.radians(20.0)
MAP_PAD_SCANS = 60
ROUTE_SAMPLE_M = 0.10

# The mined map is built at a finer resolution than the 0.25 m grid the
# PyBullet benchmark drives on. Clearance is the quantity the feasibility
# screen depends on, and a coarse cell overstates how much of the corridor is
# blocked, so routes that are genuinely drivable get discarded.
DEFAULT_RESOLUTION_M = 0.10

# Candidates are held to one arc length so their difficulty scores compare.
DEFAULT_TARGET_LENGTH_M = 40.0
MINIMUM_LENGTH_M = 25.0
MAXIMUM_LENGTH_M = 55.0
MINIMUM_CHORD_M = 5.0


def read_all_scans(log_path=None, stride: int = 3):
    """Return every logged pose and the laser endpoints of every scan.

    ``stride`` subsamples beams within a scan exactly as ``read_log`` does, so
    the mined maps use the same observation density as the existing benchmarks.
    """
    poses, endpoints = [], []
    with gzip.open(log_path or LOG, "rt", errors="replace") as source:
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
    if not poses:
        raise SystemExit(f"No FLASER records found in {log_path or LOG}")
    return np.asarray(poses), endpoints


def arc_length_windows(poses, target_length_m=DEFAULT_TARGET_LENGTH_M,
                       start_stride=100):
    """Cut candidate windows to a fixed driven distance rather than scan count."""
    steps = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1)
    travelled = np.concatenate(([0.0], np.cumsum(steps)))
    windows = []
    for start in range(0, len(poses) - 20, start_stride):
        stop = int(np.searchsorted(travelled, travelled[start] + target_length_m))
        if stop < len(poses) and stop - start >= 20:
            windows.append((start, stop))
    return windows


def _smooth(route, width=9):
    """Symmetric moving average, used only for heading and curvature."""
    if len(route) < width:
        return route.copy()
    pad = width // 2
    kernel = np.ones(width) / width
    return np.column_stack([
        np.convolve(np.pad(route[:, axis], pad, mode="edge"), kernel, mode="valid")
        for axis in range(2)
    ])


def _local_clearance_field(points, route, resolution=DEFAULT_RESOLUTION_M):
    """Build an occupancy grid and Euclidean distance field around one route.

    The map is local to the route rather than global. Over a long window raw
    odometry drift accumulates, and a single global reconstruction spreads that
    error across the whole log; a local submap confines it.
    """
    origin = route.min(axis=0) - 8.0
    shape = np.ceil((route.max(axis=0) + 8.0 - origin) / resolution).astype(int)
    cells = np.floor((points - origin) / resolution).astype(int)
    inside = np.all((cells >= 0) & (cells < shape), axis=1)
    hits = np.zeros(tuple(shape), dtype=np.uint16)
    np.add.at(hits, (cells[inside, 0], cells[inside, 1]), 1)
    occupied = hits >= 3
    distance = distance_transform_edt(~occupied) * resolution
    return origin, shape, occupied, distance


def _clearance_along(route, origin, shape, distance, resolution):
    cells = np.floor((route - origin) / resolution).astype(int)
    inside = np.all((cells >= 0) & (cells < shape), axis=1)
    values = np.full(len(route), -BODY_RADIUS)
    values[inside] = distance[cells[inside, 0], cells[inside, 1]] - BODY_RADIUS
    return values


def score_window(poses, endpoints, start, stop,
                 resolution=DEFAULT_RESOLUTION_M):
    """Score one candidate window. Returns None if the route is degenerate."""
    route_poses = poses[start:stop, :2]
    if len(route_poses) < 10:
        return None
    route = resample(route_poses, ROUTE_SAMPLE_M)
    if len(route) < 20:
        return None

    span = float(np.linalg.norm(route[-1] - route[0]))
    length = float(np.linalg.norm(np.diff(route, axis=0), axis=1).sum())
    if span < MINIMUM_CHORD_M or not MINIMUM_LENGTH_M <= length <= MAXIMUM_LENGTH_M:
        return None

    low = max(0, start - MAP_PAD_SCANS)
    high = min(len(endpoints), stop + MAP_PAD_SCANS)
    points = np.vstack(endpoints[low:high:3])
    origin, shape, occupied, distance = _local_clearance_field(points, route,
                                                               resolution)
    clearance = _clearance_along(route, origin, shape, distance, resolution)

    # Headings come from a smoothed copy: at 0.10 m spacing the logger's own
    # jitter would otherwise register as turning on a straight segment.
    smoothed = _smooth(route)
    segments = np.diff(smoothed, axis=0)
    headings = np.unwrap(np.arctan2(segments[:, 1], segments[:, 0]))
    delta = np.diff(headings)
    total_turn = float(np.abs(delta).sum())

    # Count sustained turns over roughly a metre of travel, for the same reason.
    stride = max(1, int(round(1.0 / ROUTE_SAMPLE_M)))
    coarse = np.diff(headings[::stride])
    turns = int(np.count_nonzero(np.abs(coarse) >= TURN_THRESHOLD_RAD))

    segment_lengths = np.linalg.norm(segments, axis=1)
    local_length = np.maximum((segment_lengths[:-1] + segment_lengths[1:]) / 2, 1e-8)
    curvature = delta / local_length
    smoothed_curvature = np.convolve(curvature, np.ones(9) / 9, mode="same")
    reversals = int(np.sum(np.diff(np.sign(smoothed_curvature)) != 0))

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

    Declared before any planner is run on these windows.  Every term is
    normalised to 0..1 and the weights sum to 1, so no single property can run
    away with the ranking.  That matters: an unnormalised sum of raw turning
    and tortuosity ranks a wide-open sweeping curve above a tight cluttered
    corridor, because turning is unbounded while obstacle exposure saturates
    at one.
    """
    turning = min(record["turning_per_m_radpm"] / 0.30, 1.0)
    tortuosity = min((record["tortuosity"] - 1.0) / 0.40, 1.0)
    exposure = record["obstacle_exposure_frac"]
    tightness = min(MARGIN / max(record["minimum_route_clearance_m"], MARGIN), 1.0)
    reversals = min(record["curvature_reversals"] / 12.0, 1.0)
    return round(0.30 * turning + 0.20 * tortuosity + 0.25 * exposure
                 + 0.15 * tightness + 0.10 * reversals, 5)


def mine(target_length_m=DEFAULT_TARGET_LENGTH_M, start_stride=100, top=5,
         resolution=DEFAULT_RESOLUTION_M, log_path=None):
    poses, endpoints = read_all_scans(log_path)
    records = []
    for start, stop in arc_length_windows(poses, target_length_m, start_stride):
        record = score_window(poses, endpoints, start, stop, resolution)
        if record is not None:
            record["difficulty"] = difficulty_rank(record)
            records.append(record)
    if not records:
        raise SystemExit("No candidate window met the predeclared criteria")

    feasible = [r for r in records if r["feasible"]]
    feasible.sort(key=lambda r: r["difficulty"], reverse=True)

    # Keep the hardest windows that do not overlap, so the selected routes are
    # distinct pieces of the campus rather than shifted copies of one corner.
    # Overlap is tested on the scan ranges themselves. Requiring the starts to
    # be some fixed distance apart is not equivalent once windows are cut by
    # arc length, because their length in scans then varies with vehicle speed,
    # and two windows 200 scans apart can still share most of their route.
    selected = []
    for record in feasible:
        overlaps = any(not (record["scan_stop"] <= chosen["scan_start"]
                            or record["scan_start"] >= chosen["scan_stop"])
                       for chosen in selected)
        if not overlaps:
            selected.append(record)
        if len(selected) == top:
            break

    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / "candidates.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0].keys()))
        writer.writeheader()
        writer.writerows(records)

    summary = {
        "dataset": str(log_path or LOG),
        "logged_scans": int(len(poses)),
        "window_target_length_m": target_length_m,
        "window_rule": "fixed arc length, not fixed scan count",
        "start_stride_scans": start_stride,
        "map_resolution_m": resolution,
        "candidates_scored": len(records),
        "candidates_feasible": len(feasible),
        "selection_rule": (
            "Difficulty weights were declared in difficulty_rank before any "
            "planner was run on a mined window. Feasible windows only, and "
            "selected windows do not overlap."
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

    # Write each selected route so a reader can plot it without re-mining.
    for rank, record in enumerate(selected, start=1):
        route = resample(poses[record["scan_start"]:record["scan_stop"], :2],
                         ROUTE_SAMPLE_M)
        np.savetxt(OUT / f"route_{rank}.csv", route, delimiter=",",
                   header="x_m,y_m", comments="")
    return summary, records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, default=None,
                        help="CARMEN log to mine; a corrected log is preferred")
    parser.add_argument("--length", type=float, default=DEFAULT_TARGET_LENGTH_M,
                        help="target route arc length in metres")
    parser.add_argument("--start-stride", type=int, default=100)
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION_M)
    parser.add_argument("--top", type=int, default=5)
    arguments = parser.parse_args()
    summary, _ = mine(arguments.length, arguments.start_stride, arguments.top,
                      resolution=arguments.resolution, log_path=arguments.log)
    print(f"scored {summary['candidates_scored']} windows, "
          f"{summary['candidates_feasible']} feasible")
    for record in summary["selected"]:
        print(f"  {record['scan_start']}-{record['scan_stop'] - 1}: "
              f"difficulty={record['difficulty']} "
              f"len={record['route_length_m']}m "
              f"turn/m={record['turning_per_m_radpm']} "
              f"exposure={record['obstacle_exposure_frac']} "
              f"min_clear={record['minimum_route_clearance_m']}")


if __name__ == "__main__":
    main()
