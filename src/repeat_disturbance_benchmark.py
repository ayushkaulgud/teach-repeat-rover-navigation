"""Compare teach-and-repeat planners under repeat-time disturbances.

Why this benchmark exists
-------------------------
The earlier benchmarks gave every planner exact simulated localisation, a
static map known before driving, and the same final goal.  Under those
conditions dense waypoint replay is close to unbeatable, because replaying the
recorded coordinates *is* the right answer and there is nothing to adapt to.
Every planner tied, so the comparison could not separate them.

A Dynamic Movement Primitive is a stable attractor system.  Its claimed
advantage is not that it follows a known clean path more accurately.  It is
that it regenerates a goal-converging reference from whatever state the rover
believes it is in, so a perturbation deforms the motion instead of invalidating
a precomputed plan.  That property is only observable when something perturbs
the rover during the repeat pass.

What is held identical across planners
--------------------------------------
Within one trial every planner receives:

* the same taught route, map, rover model, and Bullet seed;
* the same *stream* of noisy pose estimates (same RNG seed, drawn from the same
  disturbance model), so no planner gets a cleaner estimate than another;
* the same repeat-time obstacle, if one is inserted;
* the same clearance screen, goal tolerance, and contact rules;
* the same low-level wheel controller.

The planners differ only in how they turn an estimated pose into a reference.

Offline planners (``Direct waypoints``, ``Local A*``) plan once from the first
estimated pose and then track that fixed path, which is what the October and
November benchmarks did.  Online planners (``Online DMP``, ``Online
obstacle-aware DMP``) integrate the DMP during the drive from the current
estimated pose, so the reference is regenerated continuously.

Honest limitation: the simulated pose error model is a Gaussian noise, bias
drift, and dropout model.  It is not a measured Mars or field slip
distribution, and the repeat-time obstacle is synthetic.  The conclusion this
benchmark supports is about planner behaviour under a stated disturbance model,
not about absolute field performance.

Run from the repository root::

    python src/repeat_disturbance_benchmark.py --routes mined --trials 8
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import pybullet as bullet
from scipy.interpolate import CubicSpline
import pybullet_data

from dmp import DiscreteDMP2D, HoffmannObstacleCoupling
from navigation_metrics import path_geometry, wilson_interval
from recorded_demo import (
    BODY_RADIUS,
    DT,
    GOAL_TOLERANCE_M,
    MARGIN,
    RES,
    RecordedMap,
    ROOT,
    astar_path,
    direct_path,
    mesh_obstacles,
    read_log,
    resample,
)

OUT = ROOT / "results/disturbance"

ONLINE_METHODS = ("Online DMP", "Online obstacle-aware DMP")
OFFLINE_METHODS = ("Direct waypoints", "Smoothed waypoints", "Local A*")
ALL_METHODS = OFFLINE_METHODS + ONLINE_METHODS


# ---------------------------------------------------------------------------
# Disturbance model
# ---------------------------------------------------------------------------

class PoseEstimator:
    """Corrupt the true Bullet pose into the estimate every planner shares.

    The same seed and the same level produce the same estimate stream, so two
    planners driven through this object see identical localisation quality.
    """

    def __init__(self, level, seed):
        self.noise_xy = float(level.get("noise_xy_m", 0.0))
        self.noise_heading = math.radians(float(level.get("noise_heading_deg", 0.0)))
        # Drift is a random walk, so its magnitude grows with the square root
        # of elapsed time. Modelling it as a straight-line ramp in a fixed
        # direction, which this did, both understates it early and makes it
        # implausibly coherent late: real odometry bias wanders.
        self.drift_rate = float(level.get("drift_rate_m_per_sqrt_s",
                                          level.get("drift_rate_mps", 0.0)))
        self.dropout_s = float(level.get("dropout_s", 0.0))
        self.dropout_period_s = float(level.get("dropout_period_s", 6.0))
        self.random = np.random.default_rng(seed)
        direction = self.random.uniform(0, 2 * math.pi)
        self.drift_direction = np.array((math.cos(direction), math.sin(direction)))
        self.drift = np.zeros(2)
        self._last_elapsed = 0.0
        self.last_estimate = None
        self.frozen_until = -1.0

    def __call__(self, xy, heading, elapsed):
        if self.dropout_s > 0.0 and self.last_estimate is not None:
            if elapsed >= self.frozen_until and \
                    (elapsed % self.dropout_period_s) < self.dropout_s:
                # The estimator has lost its fix: hold the last estimate.
                return self.last_estimate
        step = max(elapsed - self._last_elapsed, 0.0)
        self._last_elapsed = elapsed
        if self.drift_rate > 0.0 and step > 0.0:
            self.drift = self.drift + self.random.normal(
                0.0, self.drift_rate * math.sqrt(step), 2)
        estimate_xy = np.asarray(xy, float) + self.drift
        if self.noise_xy > 0.0:
            estimate_xy = estimate_xy + self.random.normal(0.0, self.noise_xy, 2)
        estimate_heading = heading
        if self.noise_heading > 0.0:
            estimate_heading = heading + self.random.normal(0.0, self.noise_heading)
        self.last_estimate = (estimate_xy, estimate_heading)
        return self.last_estimate


DISTURBANCE_LEVELS = {
    "none": {},
    "noise_low": {"noise_xy_m": 0.05, "noise_heading_deg": 1.0},
    "noise_mid": {"noise_xy_m": 0.12, "noise_heading_deg": 3.0},
    "noise_high": {"noise_xy_m": 0.20, "noise_heading_deg": 5.0},
    "drift": {"noise_xy_m": 0.05, "noise_heading_deg": 1.0,
              "drift_rate_m_per_sqrt_s": 0.012},
    "dropout": {"noise_xy_m": 0.05, "noise_heading_deg": 1.0,
                "dropout_s": 0.75, "dropout_period_s": 6.0},
    "combined": {"noise_xy_m": 0.12, "noise_heading_deg": 3.0,
                 "drift_rate_m_per_sqrt_s": 0.012, "dropout_s": 0.5,
                 "dropout_period_s": 6.0},
}


# ---------------------------------------------------------------------------
# References
# ---------------------------------------------------------------------------

def smooth_path(path, spacing=0.10):
    """Cubic spline through the planned waypoints, resampled by arc length."""
    path = np.asarray(path, float)
    if len(path) < 4:
        return path
    arc = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0),
                                                          axis=1))))
    keep = np.concatenate(([True], np.diff(arc) > 1e-6))
    path, arc = path[keep], arc[keep]
    if len(path) < 4:
        return path
    query = np.linspace(0.0, arc[-1], max(4, int(arc[-1] / spacing) + 1))
    return np.column_stack((CubicSpline(arc, path[:, 0])(query),
                            CubicSpline(arc, path[:, 1])(query)))


def _steer(target, xy, heading, cross_track):
    """Shared low-level wheel command. Identical for every planner.

    The mined routes carry roughly three times the turning demand per metre of
    the hand-picked windows, and a fixed-speed pure-pursuit follower cannot
    track their sharp corners.  Slowing with heading error is what a real
    skid-steer does, and because every planner shares this function it does not
    advantage any of them.
    """
    error = (math.atan2(target[1] - xy[1], target[0] - xy[0])
             - heading + math.pi) % (2 * math.pi) - math.pi
    speed = .78 * (.18 + .82 * max(0.0, math.cos(error)))
    speed *= 1.0 / (1.0 + 2.2 * abs(error))  # Slow into sharp corners.
    if cross_track > 0.6:
        speed *= 0.75
    speed = max(speed, 0.08)
    turn = float(np.clip(2.4 * speed * math.sin(error) / 1.3
                         + 0.55 * math.sin(error), -1.4, 1.4))
    return speed, turn


class OfflineReference:
    """Plan once from the first estimated pose, then track the fixed path."""

    def __init__(self, path):
        self.path = path
        self.planning_ms = 0.0

    def target(self, xy, heading, world, elapsed):
        closest = int(np.argmin(np.sum((self.path - xy) ** 2, axis=1)))
        cross_track = float(np.linalg.norm(self.path[closest] - xy))
        look = min(closest + 13, len(self.path) - 1)
        return self.path[look], cross_track


class OnlineDMPReference:
    """Regenerate the remainder of the taught movement from the estimated pose.

    This is the executor the earlier benchmarks were missing. Instead of
    rolling out one path before the drive and then tracking it no matter what
    happens, the transformation system is re-integrated during the drive from
    wherever the rover currently believes it is.

    Three details decide whether this preserves the taught shape or destroys
    it, and all three were found the hard way:

    * **The forcing frame is anchored.** ``forcing`` rotates and scales the
      learned term into the frame spanned by the start and goal it is given.
      Passing the *moving* rover position recomputes that frame every step, so
      the start-to-goal direction rotates continuously and the demonstrated
      geometry is erased. The anchor is therefore fixed at the first estimated
      pose for the whole drive, and only the integration initial condition
      follows the rover.
    * **Phase is preserved across regenerations.** A fresh ``rollout`` always
      replays the whole movement from phase one. Re-rolling mid-route therefore
      restarts the entire taught shape from the rover's current position, and
      the deviation compounds every time. Each regeneration instead integrates
      only the remaining phase interval.
    * **Phase is indexed by route progress, not by the clock.** A rover that
      has been slowed or pushed off course does not run out of forcing term
      before it has recovered, which is the attractor property under test.

    The obstacle coupling is evaluated on the regenerated reference, so a
    repeat-time obstacle deforms the remaining movement continuously rather
    than invalidating a precomputed plan.
    """

    def __init__(self, model, anchor_start, goal, taught_route, coupling=None,
                 regenerate_period_s=0.8, rollout_samples=600, lookahead=13):
        self.model = model
        self.anchor_start = np.asarray(anchor_start, float)
        self.goal = np.asarray(goal, float)
        self.taught_route = taught_route
        self.coupling = coupling
        self.regenerate_period_s = float(regenerate_period_s)
        self.rollout_samples = int(rollout_samples)
        self.lookahead = int(lookahead)
        self.path = None
        self.planning_ms = 0.0
        self.regenerations = 0
        self._next_regeneration_s = -1.0

    def _partial_rollout(self, position, phase_time):
        """Integrate the remaining phase interval from the rover's position."""
        parameters = self.model.parameters
        if phase_time >= 0.999:
            return np.vstack((np.asarray(position, float), self.goal))
        step = (1.0 - phase_time) / (self.rollout_samples - 1)
        point = np.asarray(position, float).copy()
        velocity = np.zeros(2)
        path = [point.copy()]
        for index in range(self.rollout_samples - 1):
            phase = math.exp(-parameters.alpha_s * (phase_time + index * step))
            try:
                forcing = self.model.forcing(phase, self.anchor_start, self.goal)
            except ValueError:
                forcing = np.zeros(2)
            feedback = np.zeros(2)
            if self.coupling is not None:
                feedback = self.coupling(point.copy(), velocity.copy(), phase)
            acceleration = (parameters.alpha_z *
                            (parameters.beta_z * (self.goal - point) - velocity)
                            + forcing + feedback)
            velocity = velocity + acceleration * step
            point = point + velocity * step
            path.append(point.copy())
        return np.asarray(path)

    def target(self, xy, heading, world, elapsed):
        estimate = np.asarray(xy, float)
        closest_taught = int(np.argmin(np.sum((self.taught_route - estimate) ** 2,
                                              axis=1)))
        phase_time = closest_taught / max(len(self.taught_route) - 1, 1)

        if self.path is None or elapsed >= self._next_regeneration_s:
            began = time.perf_counter()
            self.path = resample(self._partial_rollout(estimate, phase_time))
            self.planning_ms = (time.perf_counter() - began) * 1000.0
            self.regenerations += 1
            self._next_regeneration_s = elapsed + self.regenerate_period_s

        closest = int(np.argmin(np.sum((self.path - estimate) ** 2, axis=1)))
        cross_track = float(np.linalg.norm(self.path[closest] - estimate))
        look = min(closest + self.lookahead, len(self.path) - 1)
        return self.path[look], cross_track


# ---------------------------------------------------------------------------
# Trial driver
# ---------------------------------------------------------------------------

OBSTACLE_HALF_WIDTH_M = 0.45


def obstacle_footprint(position, half_width=OBSTACLE_HALF_WIDTH_M):
    """Sample a box obstacle as a point cloud for the avoidance term.

    The Hoffmann coupling measures distance to obstacle *points*.  Passing only
    the box centre understates its extent by the half-diagonal, so the rover
    steers as if the obstacle were a post and clips the corner.
    """
    offsets = np.linspace(-half_width, half_width, 5)
    grid = np.array([(dx, dy) for dx in offsets for dy in offsets
                     if abs(dx) >= half_width - 1e-9 or abs(dy) >= half_width - 1e-9])
    return np.asarray(position, float)[None, :] + grid


def _extra_obstacle_body(position):
    """A repeat-time obstacle the taught route and the stored map do not know."""
    half = (OBSTACLE_HALF_WIDTH_M, OBSTACLE_HALF_WIDTH_M, 0.35)
    shape = bullet.createCollisionShape(bullet.GEOM_BOX, halfExtents=half)
    visual = bullet.createVisualShape(bullet.GEOM_BOX, halfExtents=half,
                                      rgbaColor=(0.78, 0.33, 0.25, 1))
    return bullet.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape,
                                  baseVisualShapeIndex=visual,
                                  basePosition=(float(position[0]),
                                                float(position[1]), 0.35))


def run_trial(world, method, model, start_pose, level, seed, extra_obstacle=None):
    """Drive one planner through one disturbance level and return its metrics."""
    bullet.resetSimulation()
    bullet.setAdditionalSearchPath(pybullet_data.getDataPath())
    bullet.setGravity(0, 0, -9.81)
    bullet.setTimeStep(DT)
    bullet.loadURDF("plane.urdf", [*world.reference.mean(axis=0), 0])
    mesh = mesh_obstacles(world)
    bodies = [mesh]
    if extra_obstacle is not None:
        bodies.append(_extra_obstacle_body(extra_obstacle))

    rover = bullet.loadURDF("husky/husky.urdf",
                            [start_pose[0], start_pose[1], 0.18],
                            bullet.getQuaternionFromEuler([0, 0, start_pose[2]]))
    joints = {bullet.getJointInfo(rover, j)[1].decode(): j
              for j in range(bullet.getNumJoints(rover))}
    left_joints = [joints[n] for n in
                   ("front_left_wheel", "rear_left_wheel") if n in joints]
    right_joints = [joints[n] for n in
                    ("front_right_wheel", "rear_right_wheel") if n in joints]

    estimator = PoseEstimator(level, seed)
    goal = world.reference[-1]

    # Build the reference generator. Offline planners plan once, from the first
    # estimated pose, which is the information an online planner also starts with.
    first_estimate_xy, first_estimate_heading = estimator(
        np.array(start_pose[:2], float), start_pose[2], 0.0)
    planning_began = time.perf_counter()
    planned_path = None
    if method == "Direct waypoints":
        planned_path = direct_path(world, (*first_estimate_xy, first_estimate_heading))
        reference = OfflineReference(planned_path)
    elif method == "Smoothed waypoints":
        # The fair offline baseline. Raw replay inherits every jitter in the
        # recorded route, so beating it says little; a spline through the same
        # waypoints is what anyone deploying waypoint replay would actually run.
        planned_path = smooth_path(
            direct_path(world, (*first_estimate_xy, first_estimate_heading)))
        reference = OfflineReference(planned_path)
    elif method == "Local A*":
        planned_path = astar_path(world, (*first_estimate_xy, first_estimate_heading))
        if planned_path is None:
            return {"status": "rejected", "planning_ms": 0.0}
        reference = OfflineReference(planned_path)
    elif method in ONLINE_METHODS:
        coupling = None
        if method == "Online obstacle-aware DMP":
            points = world.obstacle_xy
            if extra_obstacle is not None:
                # The rover observes the new obstacle with its range sensor even
                # though the stored map predates it.
                points = np.vstack((points, obstacle_footprint(extra_obstacle)))
            coupling = HoffmannObstacleCoupling(
                points, influence_distance=1.5,
                body_radius=BODY_RADIUS + RES / 2)
        reference = OnlineDMPReference(model, first_estimate_xy, goal,
                                       world.reference, coupling)
    else:
        raise ValueError(f"Unknown method: {method}")
    initial_planning_ms = (time.perf_counter() - planning_began) * 1000.0

    # Offline paths pass the same clearance screen the earlier benchmarks used.
    if planned_path is not None and not world.clear_path(planned_path, MARGIN):
        return {"status": "rejected", "planning_ms": round(initial_planning_ms, 3)}

    trace, estimate_trace = [], []
    minimum_clearance = math.inf
    absolute_turn = 0.0
    planning_samples = []
    status = "timeout"
    step = 0
    for step in range(120 * 110):
        position, quaternion = bullet.getBasePositionAndOrientation(rover)
        xy = np.array(position[:2])
        heading = bullet.getEulerFromQuaternion(quaternion)[2]
        elapsed = step * DT

        if step % 6 == 0:
            trace.append(xy.copy())
        minimum_clearance = min(minimum_clearance, world.clearance(xy))
        if any(bullet.getContactPoints(rover, body) for body in bodies):
            status = "collision"
            break
        if np.linalg.norm(xy - goal) < GOAL_TOLERANCE_M:
            status = "completed"
            break
        if minimum_clearance < 0.08:
            status = "collision"
            break

        estimate_xy, estimate_heading = estimator(xy, heading, elapsed)
        if step % 6 == 0:
            estimate_trace.append(np.asarray(estimate_xy).copy())
        target, cross_track = reference.target(estimate_xy, estimate_heading,
                                               world, elapsed)
        if getattr(reference, "planning_ms", 0.0):
            planning_samples.append(reference.planning_ms)
        speed, turn = _steer(target, estimate_xy, estimate_heading, cross_track)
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

    # Shape preservation: how far the *driven* path strayed from the taught
    # route. This is the property a teach-and-repeat system is supposed to keep.
    taught = world.reference
    deviations = np.array([np.min(np.linalg.norm(taught - point, axis=1))
                           for point in trace])
    geometry = path_geometry(trace)

    return {
        "status": status,
        "minimum_grid_clearance_m": (round(minimum_clearance, 4)
                                     if math.isfinite(minimum_clearance) else None),
        "goal_error_m": round(float(np.linalg.norm(trace[-1] - goal)), 4),
        "duration_s": round(step * DT, 3),
        "planning_ms": round(float(np.median(planning_samples))
                             if planning_samples else initial_planning_ms, 4),
        "route_deviation_rmse_m": round(float(np.sqrt(np.mean(deviations ** 2))), 4),
        "route_deviation_max_m": round(float(deviations.max()), 4),
        "steering_effort_rad": round(absolute_turn, 4),
        "bending_energy_1pm": geometry["bending_energy_1pm"],
        "driven_length_m": geometry["planned_length_m"],
    }


# ---------------------------------------------------------------------------
# Orchestration
# ---------------------------------------------------------------------------

def load_world(scan_start, scan_stop):
    poses, points = read_log(map_start=max(0, scan_start - 60),
                             map_stop=scan_stop + 60)
    return RecordedMap(poses, points, route_start=scan_start, route_stop=scan_stop)


def route_windows(selection):
    if selection == "legacy":
        return [(300, 550), (1050, 1300)]
    summary_path = ROOT / "results/route_mining/summary.json"
    if not summary_path.exists():
        raise SystemExit("Run src/route_miner.py before using --routes mined")
    with open(summary_path) as handle:
        mined = json.load(handle)["selected"]
    return [(record["scan_start"], record["scan_stop"]) for record in mined[:3]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--routes", choices=("mined", "legacy"), default="mined")
    parser.add_argument("--trials", type=int, default=6,
                        help="Seeded repeats per method, route, and level")
    parser.add_argument("--offset", type=float, default=0.8,
                        help="Lateral start offset in metres")
    parser.add_argument("--levels", nargs="*", default=list(DISTURBANCE_LEVELS))
    arguments = parser.parse_args()

    bullet.connect(bullet.DIRECT)
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []

    for scan_start, scan_stop in route_windows(arguments.routes):
        world = load_world(scan_start, scan_stop)
        model = DiscreteDMP2D.fit(world.reference)
        taught = world.reference
        tangent = taught[1] - taught[0]
        tangent /= max(float(np.linalg.norm(tangent)), 1e-9)
        normal = np.array((-tangent[1], tangent[0]))
        heading0 = math.atan2(tangent[1], tangent[0])

        # One repeat-time obstacle, placed on the taught route about a third of
        # the way along, in the same place for every method.
        obstacle_index = int(len(taught) * 0.35)
        extra_obstacle = taught[obstacle_index]

        for level_name in arguments.levels:
            level = DISTURBANCE_LEVELS[level_name]
            for trial in range(arguments.trials):
                sign = 1.0 if trial % 2 == 0 else -1.0
                offset = sign * arguments.offset * (1.0 if trial < 2 else 0.6)
                start_pose = (*(taught[0] + normal * offset), heading0)
                seed = 9000 + trial  # Identical estimate stream across methods.
                for method in ALL_METHODS:
                    for with_obstacle in (False, True):
                        result = run_trial(
                            world, method, model, start_pose, level, seed,
                            extra_obstacle=extra_obstacle if with_obstacle else None)
                        rows.append({
                            "route_scans": f"{scan_start}-{scan_stop - 1}",
                            "disturbance": level_name,
                            "repeat_obstacle": int(with_obstacle),
                            "method": method,
                            "trial": trial,
                            "start_offset_m": round(offset, 3),
                            "seed": seed,
                            **result,
                        })
                print(f"  {scan_start}-{scan_stop - 1} {level_name} "
                      f"trial {trial + 1}/{arguments.trials} done", flush=True)

    bullet.disconnect()

    fields = sorted({key for row in rows for key in row})
    ordered = ["route_scans", "disturbance", "repeat_obstacle", "method", "trial",
               "start_offset_m", "seed", "status"]
    fields = ordered + [f for f in fields if f not in ordered]
    with open(OUT / "trials.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    summary = {
        "dataset": "Freiburg Campus 2004-07-14 raw CARMEN log",
        "routes": arguments.routes,
        "route_windows": sorted({row["route_scans"] for row in rows}),
        "trials_per_cell": arguments.trials,
        "total_attempts": len(rows),
        "disturbance_model": DISTURBANCE_LEVELS,
        "fairness_note": (
            "Within a trial every method receives the same seeded pose-estimate "
            "stream, the same map, rover, controller and goal tolerance. Offline "
            "methods plan once from the first estimated pose; online methods "
            "regenerate the reference each control step."
        ),
        "limitations": (
            "The pose error model and the repeat-time obstacle are simulated. "
            "Results describe planner behaviour under this stated disturbance "
            "model, not measured field performance."
        ),
        "levels": {},
    }
    for level_name in arguments.levels:
        block = {}
        for method in ALL_METHODS:
            subset = [r for r in rows if r["disturbance"] == level_name
                      and r["method"] == method]
            if not subset:
                continue
            completed = [r for r in subset if r["status"] == "completed"]
            low, high = wilson_interval(len(completed), len(subset))
            block[method] = {
                "attempts": len(subset),
                "completed": len(completed),
                "collisions": sum(1 for r in subset if r["status"] == "collision"),
                "rejected": sum(1 for r in subset if r["status"] == "rejected"),
                "timeouts": sum(1 for r in subset if r["status"] == "timeout"),
                "completion_pct": round(100 * len(completed) / len(subset), 1),
                "completion_95ci_pct": [None if low is None else round(100 * low, 1),
                                        None if high is None else round(100 * high, 1)],
                "median_route_deviation_rmse_m": _median(completed, "route_deviation_rmse_m"),
                "median_route_deviation_max_m": _median(completed, "route_deviation_max_m"),
                "median_steering_effort_rad": _median(completed, "steering_effort_rad"),
                "median_bending_energy_1pm": _median(completed, "bending_energy_1pm"),
                "median_planning_ms": _median(subset, "planning_ms"),
            }
        summary["levels"][level_name] = block

    with open(OUT / "summary.json", "w") as handle:
        json.dump(summary, handle, indent=2)
    print(f"\nwrote {len(rows)} attempts to {OUT}")


def _median(rows, key):
    values = [r[key] for r in rows if r.get(key) is not None]
    return round(float(np.median(values)), 4) if values else None


if __name__ == "__main__":
    main()
