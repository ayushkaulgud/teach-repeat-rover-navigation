"""Recompute why the original Freiburg repeat benchmark rejected taught paths.

Run from the repository root: python src/audit_recorded_repeat.py
"""
import csv
from statistics import median

import numpy as np

from closed_loop_benchmark import ROOT
from recorded_demo import resample
from repeat_disturbance_benchmark import load_world, route_windows
from route_miner import (DEFAULT_RESOLUTION_M, MAP_PAD_SCANS, _clearance_along,
                         _local_clearance_field, read_all_scans)

OUT = ROOT / "results/recovery"


def audit_routes():
    result = []
    poses, endpoints = read_all_scans()
    for start, stop in route_windows("mined"):
        map_start = max(0, start - MAP_PAD_SCANS)
        map_stop = stop + MAP_PAD_SCANS
        points = np.vstack(endpoints[map_start:map_stop:3])
        route = resample(poses[start:stop, :2])
        origin, shape, _, distance = _local_clearance_field(points, route)
        fine = _clearance_along(route, origin, shape, distance, DEFAULT_RESOLUTION_M)
        world = load_world(start, stop)
        coarse = np.array([world.clearance(xy) for xy in route])
        result.append({
            "route_scans": f"{start}-{stop - 1}",
            "miner_grid_m": 0.10,
            "original_repeat_grid_m": 0.25,
            "miner_minimum_m": round(float(fine.min()), 4),
            "original_repeat_minimum_m": round(float(coarse.min()), 4),
            "original_goal_m": round(float(coarse[-1]), 4),
            "original_taught_samples_under_drive_stop": int((coarse < .08-1e-8).sum()),
            "original_taught_samples": len(route),
        })
    return result


def audit_localization():
    path = ROOT / "results/final_validation/closed_loop_trials.csv"
    archived = ROOT / "results/closed_loop/trials.csv"
    groups = []
    for mode, dataset in (
        ("exact", archived),
        ("dead reckoning", path),
        ("closed-loop ICP", path),
    ):
        with dataset.open(newline="", encoding="utf-8") as stream:
            rows = [r for r in csv.DictReader(stream) if r["mode"] == mode
                    and r["repeat_obstacle"] == "0" and int(r["trial"]) < 2]
        medians = [float(r["median_pose_error_m"]) for r in rows
                   if r["median_pose_error_m"]]
        tails = [float(r["p95_pose_error_m"]) for r in rows if r["p95_pose_error_m"]]
        groups.append({
            "mode": mode,
            "source": str(dataset.relative_to(ROOT)).replace("\\", "/"),
            "attempts": len(rows),
            "completed": sum(r["status"] == "completed" for r in rows),
            "rejected": sum(r["status"] == "rejected" for r in rows),
            "contact_or_clearance_stop": sum(r["status"] == "collision" for r in rows),
            "timeout": sum(r["status"] == "timeout" for r in rows),
            "drives_with_pose_data": len(medians),
            "median_drive_median_m": round(median(medians), 4),
            "median_drive_p95_m": round(median(tails), 4),
            "drives_with_p95_over_1m": sum(x > 1 for x in tails),
        })
    return groups


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, rows in (("map_audit.csv", audit_routes()),
                       ("localization_audit.csv", audit_localization())):
        with (OUT / name).open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        for row in rows:
            print(row)


if __name__ == "__main__":
    main()
