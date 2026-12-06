"""Drive the planners under scan registration instead of invented pose noise.

The disturbance study drove every planner under a ``PoseEstimator`` whose error
was Gaussian noise plus a linear drift, at levels chosen by hand.  This
benchmark swaps that for three localisation modes that a rover could actually
run, and measures the pose error each one produces rather than prescribing it:

``exact``
    The true Bullet pose.  The upper bound, and what the October and early
    November benchmarks silently assumed.

``dead reckoning``
    Wheel odometry with systematic slip and no correction.  The lower bound,
    and what a rover falls back to when registration is unavailable.

``closed-loop ICP``
    The same wheel odometry, corrected roughly once a second by registering a
    simulated planar scan against the map stored during the teach pass.

``synthetic noise_mid`` and ``synthetic noise_high``
    The hand-chosen levels from the disturbance study, carried over unchanged
    so the invented error model can be compared against the measured one.

The question this answers is not only which planner wins.  It is whether the
error model the earlier study assumed resembles what registration actually
produces, which decides how much those results are worth.

Run from the repository root::

    python src/closed_loop_benchmark.py --trials 4
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path
from statistics import median

import numpy as np
import pybullet as bullet
import pybullet_data

from closed_loop_icp import ICPLocalizer, SimulatedLidar
from dmp import DiscreteDMP2D, HoffmannObstacleCoupling
from navigation_metrics import path_geometry, wilson_interval
from recorded_demo import (
    BODY_RADIUS,
    DT,
    GOAL_TOLERANCE_M,
    MARGIN,
    RES,
    ROOT,
    astar_path,
    direct_path,
    mesh_obstacles,
)
from repeat_disturbance_benchmark import (
    ALL_METHODS,
    DISTURBANCE_LEVELS,
    OfflineReference,
    OnlineDMPReference,
    ONLINE_METHODS,
    PoseEstimator,
    _extra_obstacle_body,
    _steer,
    load_world,
    obstacle_footprint,
    route_windows,
    smooth_path,
)

OUT = ROOT / "results/closed_loop"

MODES = ("exact", "dead reckoning", "closed-loop ICP",
         "synthetic noise_mid", "synthetic noise_high")


class ExactPose:
    """Truth, exposed through the same interface as the other estimators."""

    def __call__(self, xy, heading, elapsed):
        return np.asarray(xy, float).copy(), float(heading)

    def record_wheels(self, left_rate, right_rate):
        pass


class SyntheticPose:
    """The hand-chosen error model, wrapped to match the localiser interface."""

    def __init__(self, level, seed):
        self.inner = PoseEstimator(level, seed)

    def __call__(self, xy, heading, elapsed):
        return self.inner(xy, heading, elapsed)

    def record_wheels(self, left_rate, right_rate):
        pass


def build_localiser(mode, world, start_pose, seed):
    if mode == "exact":
        return ExactPose()
    if mode.startswith("synthetic "):
        return SyntheticPose(DISTURBANCE_LEVELS[mode.split(" ", 1)[1]], seed)
    # Both odometry modes start from the true pose: this experiment is about
    # error that accumulates during the repeat pass, not about a bad initial fix.
    localiser = ICPLocalizer(
        world.obstacle_xy, np.asarray(start_pose, float),
        update_period_s=1.0 if mode == "closed-loop ICP" else math.inf,
        lidar=SimulatedLidar(seed=seed + 7), seed=seed)
    return localiser


def run_trial(world, method, model, start_pose, mode, seed, extra_obstacle=None,
              *, navigation=None, detailed_outcomes=False, trace_rows=None,
              localiser_factory=build_localiser):
    """One planner, one localisation mode, one start. Mirrors the disturbance
    benchmark's driver so results are comparable, with two additions: the wheel
    command is reported to the localiser each step, and the pose estimate error
    is recorded so it can be summarised rather than assumed."""
    bullet.resetSimulation()
    bullet.setAdditionalSearchPath(pybullet_data.getDataPath())
    bullet.setGravity(0, 0, -9.81)
    bullet.setTimeStep(DT)
    bullet.loadURDF("plane.urdf", [*world.reference.mean(axis=0), 0])
    bodies = [mesh_obstacles(world)]
    if extra_obstacle is not None:
        bodies.append(_extra_obstacle_body(extra_obstacle))

    rover = bullet.loadURDF("husky/husky.urdf",
                            [start_pose[0], start_pose[1], 0.18],
                            bullet.getQuaternionFromEuler([0, 0, start_pose[2]]))
    joints = {bullet.getJointInfo(rover, j)[1].decode(): j
              for j in range(bullet.getNumJoints(rover))}
    left_joints = [joints[n] for n in ("front_left_wheel", "rear_left_wheel")
                   if n in joints]
    right_joints = [joints[n] for n in ("front_right_wheel", "rear_right_wheel")
                    if n in joints]

    localiser = localiser_factory(mode, world, start_pose, seed)
    goal = world.reference[-1]

    first_xy, first_heading = localiser(np.array(start_pose[:2], float),
                                        start_pose[2], 0.0)
    planning_began = time.perf_counter()
    planned_path = None
    if navigation is not None:
        planned_path, reference, steer = navigation(world, (*first_xy, first_heading))
    elif method == "Direct waypoints":
        planned_path = direct_path(world, (*first_xy, first_heading))
        reference = OfflineReference(planned_path)
    elif method == "Smoothed waypoints":
        planned_path = smooth_path(direct_path(world, (*first_xy, first_heading)))
        reference = OfflineReference(planned_path)
    elif method == "Local A*":
        planned_path = astar_path(world, (*first_xy, first_heading))
        if planned_path is None:
            if not detailed_outcomes:
                return {"status": "rejected", "planning_ms": 0.0}
        reference = OfflineReference(planned_path)
    elif method in ONLINE_METHODS:
        coupling = None
        if method == "Online obstacle-aware DMP":
            points = world.obstacle_xy
            if extra_obstacle is not None:
                points = np.vstack((points, obstacle_footprint(extra_obstacle)))
            coupling = HoffmannObstacleCoupling(
                points, influence_distance=1.5, body_radius=BODY_RADIUS + RES / 2)
        reference = OnlineDMPReference(model, first_xy, goal, world.reference,
                                       coupling)
    else:
        raise ValueError(f"Unknown method: {method}")
    initial_planning_ms = (time.perf_counter() - planning_began) * 1000.0

    if navigation is None:
        steer = _steer
    plan_clearance = world.path_minimum_clearance(planned_path) if planned_path is not None else None
    if ((planned_path is None and method not in ONLINE_METHODS)
            or (plan_clearance is not None and plan_clearance < MARGIN)):
        row = {"status": "rejected", "planning_ms": round(initial_planning_ms, 3)}
        if detailed_outcomes:
            row["stop_reason"] = "no_path" if plan_clearance is None else "planned_clearance"
            row["planned_clearance_m"] = plan_clearance
        return row

    trace, pose_errors, heading_errors = [], [], []
    minimum_clearance = math.inf
    # Closest the rover ever came to the goal. Recorded because completion is a
    # threshold on exactly this quantity, and a threshold tells you nothing when
    # every drive lands within millimetres of it.
    closest_approach = math.inf
    absolute_turn = 0.0
    status, step = "timeout", 0
    stop_reason = "time_limit"
    for step in range(120 * 110):
        position, quaternion = bullet.getBasePositionAndOrientation(rover)
        xy = np.array(position[:2])
        heading = bullet.getEulerFromQuaternion(quaternion)[2]
        elapsed = step * DT

        if step % 6 == 0:
            trace.append(xy.copy())
            if trace_rows is not None:
                trace_rows.append((elapsed, *xy))
        minimum_clearance = min(minimum_clearance, world.clearance(xy))
        closest_approach = min(closest_approach, float(np.linalg.norm(xy - goal)))
        if any(bullet.getContactPoints(rover, body) for body in bodies):
            status = "collision"
            stop_reason = "bullet_contact"
            break
        if np.linalg.norm(xy - goal) < GOAL_TOLERANCE_M:
            status = "completed"
            stop_reason = "goal"
            break
        if minimum_clearance < 0.08:
            status = "collision"
            stop_reason = "grid_clearance_stop"
            break

        estimate_xy, estimate_heading = localiser(xy, heading, elapsed)
        if step % 6 == 0:
            pose_errors.append(float(np.linalg.norm(np.asarray(estimate_xy) - xy)))
            heading_errors.append(abs((estimate_heading - heading + math.pi)
                                      % (2 * math.pi) - math.pi))
        target, cross_track = reference.target(estimate_xy, estimate_heading,
                                               world, elapsed)
        speed, turn = steer(target, estimate_xy, estimate_heading, cross_track)
        # Encoder reading: what the wheels actually did, not what was asked for.
        left_states = bullet.getJointStates(rover, left_joints)
        right_states = bullet.getJointStates(rover, right_joints)
        localiser.record_wheels(
            float(np.mean([s[1] for s in left_states])) if left_states else 0.0,
            float(np.mean([s[1] for s in right_states])) if right_states else 0.0)
        absolute_turn += abs(turn) * DT

        left = (speed - .27 * turn) / .165
        right = (speed + .27 * turn) / .165
        for joint in left_joints:
            bullet.setJointMotorControl2(rover, joint, bullet.VELOCITY_CONTROL,
                                         targetVelocity=left, force=48)
        for joint in right_joints:
            bullet.setJointMotorControl2(rover, joint, bullet.VELOCITY_CONTROL,
                                         targetVelocity=right, force=48)
        bullet.stepSimulation()

    trace = np.asarray(trace) if len(trace) > 1 else np.zeros((2, 2))
    taught = world.reference
    deviations = np.array([np.min(np.linalg.norm(taught - point, axis=1))
                           for point in trace])
    geometry = path_geometry(trace)
    if trace_rows is not None and (not trace_rows or trace_rows[-1][0] != step * DT):
        trace_rows.append((step * DT, *xy))

    return {
        **({"stop_reason": stop_reason, "planned_clearance_m": plan_clearance,
            "driven_length_m": geometry["planned_length_m"]}
           if detailed_outcomes else {}),
        "status": status,
        "minimum_grid_clearance_m": (round(minimum_clearance, 4)
                                     if math.isfinite(minimum_clearance) else None),
        "goal_error_m": round(float(np.linalg.norm(trace[-1] - goal)), 4),
        "closest_approach_m": (round(closest_approach, 4)
                               if math.isfinite(closest_approach) else None),
        "duration_s": round(step * DT, 3),
        "planning_ms": round(initial_planning_ms, 4),
        "route_deviation_rmse_m": round(float(np.sqrt(np.mean(deviations ** 2))), 4),
        "steering_effort_rad": round(absolute_turn, 4),
        "bending_energy_1pm": geometry["bending_energy_1pm"],
        "median_pose_error_m": (round(float(np.median(pose_errors)), 4)
                                if pose_errors else None),
        "p95_pose_error_m": (round(float(np.percentile(pose_errors, 95)), 4)
                             if pose_errors else None),
        "final_pose_error_m": (round(pose_errors[-1], 4) if pose_errors else None),
        "median_heading_error_deg": (round(math.degrees(float(np.median(heading_errors))), 3)
                                     if heading_errors else None),
        "icp_registrations": getattr(localiser, "registrations", None),
        "icp_rejections": getattr(localiser, "rejections", None),
        "median_icp_residual_m": (round(float(np.median(localiser.residuals)), 4)
                                  if getattr(localiser, "residuals", None) else None),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--routes", choices=("mined", "legacy"), default="mined")
    parser.add_argument("--trials", type=int, default=4)
    parser.add_argument("--offset", type=float, default=0.8)
    parser.add_argument("--modes", nargs="*", default=list(MODES))
    parser.add_argument("--no-repeat-obstacle", action="store_true",
                        help="Test only the geometry reconstructed from the recording")
    parser.add_argument("--out", type=Path, default=OUT)
    arguments = parser.parse_args()

    bullet.connect(bullet.DIRECT)
    out = arguments.out
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    obstacle_cases = (False,) if arguments.no_repeat_obstacle else (False, True)

    for scan_start, scan_stop in route_windows(arguments.routes):
        world = load_world(scan_start, scan_stop)
        model = DiscreteDMP2D.fit(world.reference)
        taught = world.reference
        tangent = taught[1] - taught[0]
        tangent = tangent / max(float(np.linalg.norm(tangent)), 1e-9)
        normal = np.array((-tangent[1], tangent[0]))
        heading0 = math.atan2(tangent[1], tangent[0])
        extra_obstacle = taught[int(len(taught) * 0.35)]

        for mode in arguments.modes:
            for trial in range(arguments.trials):
                sign = 1.0 if trial % 2 == 0 else -1.0
                offset = sign * arguments.offset * (1.0 if trial < 2 else 0.6)
                start_pose = (*(taught[0] + normal * offset), heading0)
                seed = 9000 + trial
                for method in ALL_METHODS:
                    for with_obstacle in obstacle_cases:
                        result = run_trial(
                            world, method, model, start_pose, mode, seed,
                            extra_obstacle=extra_obstacle if with_obstacle else None)
                        rows.append({
                            "route_scans": f"{scan_start}-{scan_stop - 1}",
                            "mode": mode,
                            "repeat_obstacle": int(with_obstacle),
                            "method": method,
                            "trial": trial,
                            "start_offset_m": round(offset, 3),
                            "seed": seed,
                            **result,
                        })
                print(f"  {scan_start}-{scan_stop - 1} {mode} "
                      f"trial {trial + 1}/{arguments.trials} done", flush=True)
                # Checkpoint every batch, not every route. This container is
                # restarted from time to time, and a route takes long enough
                # that a per-route checkpoint still loses most of a run.
                _checkpoint(rows, out)

    bullet.disconnect()

    ordered = ["route_scans", "mode", "repeat_obstacle", "method", "trial",
               "start_offset_m", "seed", "status"]
    fields = ordered + sorted({k for r in rows for k in r} - set(ordered))
    # Re-create the directory immediately before writing. A long run that only
    # writes at the end loses everything if the directory disappears while it
    # works, which is exactly what happened once.
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "trials.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    summary = {
        "dataset": "Freiburg Campus 2004-07-14 raw CARMEN log",
        "question": ("Does the error model the disturbance study assumed "
                     "resemble what scan registration actually produces?"),
        "modes": {},
        "localisation_error": {},
        "simulated": ("The laser is raycast against the Bullet mesh. Beam "
                      "divergence, mixed pixels, incidence-angle dropout and "
                      "vertical structure are not modelled, so a real outdoor "
                      "lidar would register worse than this."),
    }
    for mode in arguments.modes:
        subset = [r for r in rows if r["mode"] == mode]
        if not subset:
            continue
        errors = [r["median_pose_error_m"] for r in subset
                  if r.get("median_pose_error_m") is not None]
        p95 = [r["p95_pose_error_m"] for r in subset
               if r.get("p95_pose_error_m") is not None]
        summary["localisation_error"][mode] = {
            "median_pose_error_m": round(median(errors), 4) if errors else None,
            "median_p95_pose_error_m": round(median(p95), 4) if p95 else None,
        }
        block = {}
        for method in ALL_METHODS:
            cell = [r for r in subset if r["method"] == method]
            if not cell:
                continue
            done = [r for r in cell if r["status"] == "completed"]
            low, high = wilson_interval(len(done), len(cell))
            block[method] = {
                "attempts": len(cell),
                "completed": len(done),
                "collisions": sum(1 for r in cell if r["status"] == "collision"),
                "rejected": sum(1 for r in cell if r["status"] == "rejected"),
                "completion_pct": round(100 * len(done) / len(cell), 1),
                "completion_95ci_pct": [None if low is None else round(100 * low, 1),
                                        None if high is None else round(100 * high, 1)],
                "median_route_deviation_rmse_m": _median(done, "route_deviation_rmse_m"),
                "median_closest_approach_m": _median(cell, "closest_approach_m"),
            }
        summary["modes"][mode] = block

    out.mkdir(parents=True, exist_ok=True)
    with open(out / "summary.json", "w") as handle:
        json.dump(summary, handle, indent=2)
    print(f"\nwrote {len(rows)} attempts to {out}")


def _checkpoint(rows, out):
    """Persist progress so an interrupted run keeps what it has measured."""
    if not rows:
        return
    out.mkdir(parents=True, exist_ok=True)
    fields = sorted({k for r in rows for k in r})
    with open(out / "trials_partial.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _median(rows, key):
    values = [r[key] for r in rows if r.get(key) is not None]
    return round(float(np.median(values)), 4) if values else None


if __name__ == "__main__":
    main()
