"""Scan registration running inside a moving drive, not replayed offline.

Why this exists
---------------
``icp_controller_replay.py`` registers held-out recorded scans and measures
what the controller *would* have commanded.  Nothing it computes ever reaches a
rover.  Separately, ``repeat_disturbance_benchmark.py`` drives the planners
under a ``PoseEstimator`` that adds Gaussian noise and a linear drift term to
the true pose.  Those disturbance levels are numbers chosen by hand, which is
the weakest claim in that study and is stated as such on its figure.

This module closes both gaps with one mechanism.  The rover carries a pose
estimate that it propagates from its own wheel commands, so the estimate drifts
the way dead reckoning actually drifts.  Periodically it takes a planar scan of
the world it is driving through and registers that scan against the map stored
during the teach pass.  The registration result becomes the pose the planner
sees.

The consequence worth stating plainly: pose error is no longer a distribution
anyone chose.  It is whatever scan registration produces, from this rover
position, against this map, with this much accumulated drift.  That makes the
error model an outcome of the experiment rather than an input to it.

What is simulated and what is not
---------------------------------
The laser is simulated.  Bullet raycasts the same triangle mesh the rover
collides with, so returns come from the geometry the rover actually drives
through, including the repeat-time obstacle when one is present.  Range noise
and a maximum range are applied.  The stored map is the occupancy grid built
from the recorded Freiburg returns, so registration is a simulated scan against
real recorded structure.

Not modelled: beam divergence, mixed pixels, incidence-angle dropout, moving
scatterers, and the vertical structure a planar scan cannot see.  A real
outdoor lidar on this terrain would register worse than this does.
"""

from __future__ import annotations

import math

import numpy as np
import pybullet as bullet
from scipy.spatial import cKDTree

SCAN_HEIGHT_M = 0.40
# Husky geometry, matching the wheel commands the benchmarks issue.
WHEEL_RADIUS_M = 0.165
HALF_TRACK_M = 0.27
DEFAULT_BEAMS = 181
DEFAULT_MAX_RANGE_M = 15.0
DEFAULT_RANGE_NOISE_M = 0.02


class SimulatedLidar:
    """A planar scan taken by raycasting the Bullet world.

    Rays are cast against whatever bodies are loaded, so the repeat-time
    obstacle appears in the scan exactly as an unmapped object would: present in
    the measurement, absent from the stored map.
    """

    def __init__(self, beams=DEFAULT_BEAMS, max_range=DEFAULT_MAX_RANGE_M,
                 field_of_view=math.pi, range_noise_m=DEFAULT_RANGE_NOISE_M,
                 height=SCAN_HEIGHT_M, seed=0):
        self.max_range = float(max_range)
        self.range_noise_m = float(range_noise_m)
        self.height = float(height)
        self.angles = np.linspace(-field_of_view / 2, field_of_view / 2, int(beams))
        self.random = np.random.default_rng(seed)

    def scan(self, xy, heading):
        """Return hit points in the sensor frame, shape (n, 2).

        Misses are dropped rather than returned at maximum range, which is how
        a registration front end would treat them.
        """
        world_angles = self.angles + heading
        origin = np.array((float(xy[0]), float(xy[1]), self.height))
        starts = np.tile(origin, (len(world_angles), 1))
        ends = np.column_stack((
            origin[0] + self.max_range * np.cos(world_angles),
            origin[1] + self.max_range * np.sin(world_angles),
            np.full(len(world_angles), self.height),
        ))
        results = bullet.rayTestBatch(starts.tolist(), ends.tolist())
        fractions = np.array([row[2] for row in results], float)
        hit = fractions < 1.0
        if not hit.any():
            return np.zeros((0, 2))
        ranges = fractions[hit] * self.max_range
        if self.range_noise_m > 0.0:
            ranges = ranges + self.random.normal(0.0, self.range_noise_m, len(ranges))
        local_angles = self.angles[hit]
        return np.column_stack((ranges * np.cos(local_angles),
                                ranges * np.sin(local_angles)))


def trimmed_residual(distances, keep_fraction=0.8):
    """RMSE over the closest ``keep_fraction`` of matched points.

    A plain RMSE is the wrong quality signal here.  Anything in the scan that
    the stored map does not contain, which on a repeat pass is exactly the
    obstacle the rover most needs to localise against, is matched at a large
    distance and dominates the mean square.  Registration then looks like it
    failed precisely when it has not, and a residual screen built on it refuses
    every correction for the rest of the drive.  Trimming the tail measures how
    well the mapped structure lined up, which is what the screen is asking.
    """
    if len(distances) == 0:
        return float("inf")
    keep = max(3, int(len(distances) * keep_fraction))
    closest = np.partition(distances, keep - 1)[:keep]
    return float(np.sqrt(np.mean(closest ** 2)))


def register(scan_local, target_tree, initial_pose, iterations=30,
             match_distance=1.0):
    """Point-to-point ICP of a local scan onto a stored map.

    Mirrors ``recorded_demo.scan_icp`` so the closed-loop estimate is produced
    by the same algorithm the offline validation measured.  Returns the refined
    pose and a trimmed residual, which is the only quality signal available at
    run time because truth is not observable to the rover.
    """
    pose = np.asarray(initial_pose, float).copy()
    if len(scan_local) < 3:
        return pose, float("inf"), 0
    used = 0
    for _ in range(iterations):
        rotation = np.array(((math.cos(pose[2]), -math.sin(pose[2])),
                             (math.sin(pose[2]), math.cos(pose[2]))))
        transformed = scan_local @ rotation.T + pose[:2]
        distances, match = target_tree.query(transformed)
        keep = distances < match_distance
        used = int(keep.sum())
        if used < 3:
            break
        source, destination = transformed[keep], target_tree.data[match[keep]]
        source_centre, destination_centre = source.mean(axis=0), destination.mean(axis=0)
        u, _, vt = np.linalg.svd((source - source_centre).T
                                 @ (destination - destination_centre))
        fix = vt.T @ u.T
        if np.linalg.det(fix) < 0:
            vt[-1] *= -1
            fix = vt.T @ u.T
        translation = destination_centre - fix @ source_centre
        pose[:2] = fix @ pose[:2] + translation
        pose[2] += math.atan2(fix[1, 0], fix[0, 0])
        if np.linalg.norm(translation) < 1e-5:
            break
    rotation = np.array(((math.cos(pose[2]), -math.sin(pose[2])),
                         (math.sin(pose[2]), math.cos(pose[2]))))
    aligned = scan_local @ rotation.T + pose[:2]
    residual = trimmed_residual(target_tree.query(aligned)[0])
    return pose, residual, used


class ICPLocalizer:
    """Dead-reckoned odometry corrected by periodic scan registration.

    This is the object that replaces ``PoseEstimator``.  Both expose the same
    call signature, so a benchmark can swap one for the other and change nothing
    else, which is what makes the two error models comparable.

    ``slip`` scales the commanded wheel speed before it is integrated, so the
    estimate accumulates the kind of along-track error that wheel odometry
    accumulates on loose terrain.

    Registrations are screened by residual, because an ICP that has fallen into
    a wrong minimum is worse than no correction, and the residual is the only
    quality signal the rover has: it cannot see its own error.  Measured on this
    map, a converged fit trims to about 0.094 m and a wrong minimum to about
    0.147 m, so the screen is set relative to the residuals this drive has
    already accepted rather than to a constant tuned on one scene.

    A positive ``min_residual_limit_m`` keeps the adaptive gate from narrowing
    below a chosen map resolution. The translation correction bound still applies.

    ``correction_gain`` below 1.0 blends each correction in instead of writing
    it over the estimate.  It defaults to 1.0 because blending was measured and
    was worse: at 0.35 the estimate lags the drift it is meant to cancel and
    median error rose from 0.138 m to 0.422 m.  The parameter is kept because
    the right value depends on update rate, not because a lower one helped here.

    A second screen bounds how far one registration may move the estimate.
    Without it a wrong minimum teleports the rover's belief: in testing, drives
    that accepted one unbounded correction finished with 6 m and 13 m of pose
    error, having wandered for twice their normal duration.  Since the estimate
    is corrected every ``update_period_s`` and drift accumulates slowly, any
    correction larger than ``max_correction_m`` is evidence that registration
    has jumped rather than refined, and is refused on that ground alone.
    """

    def __init__(self, map_points, initial_pose, update_period_s=0.5,
                 slip=0.06, heading_slip=0.03, reject_residual_m=0.60,
                 residual_tolerance=1.3, max_correction_m=0.6,
                 correction_gain=1.0, lidar=None, seed=0, min_residual_limit_m=0.0):
        self.tree = cKDTree(np.asarray(map_points, float))
        self.estimate = np.asarray(initial_pose, float).copy()
        self.update_period_s = float(update_period_s)
        self.random = np.random.default_rng(seed)
        self.slip = float(slip)
        self.heading_slip = float(heading_slip)
        self.reject_residual_m = float(reject_residual_m)
        self.residual_tolerance = float(residual_tolerance)
        self.min_residual_limit_m = float(min_residual_limit_m)
        self.max_correction_m = float(max_correction_m)
        self.correction_gain = float(correction_gain)
        self.lidar = lidar if lidar is not None else SimulatedLidar(seed=seed + 1)
        # An infinite period means odometry only. Seeding the next update at
        # zero would still fire one registration on the first call, which
        # quietly contaminates the dead-reckoning baseline with a correction.
        self._next_update_s = (math.inf if math.isinf(self.update_period_s)
                               else 0.0)
        self._last_command = (0.0, 0.0)
        self._last_elapsed = 0.0
        self.registrations = 0
        self.rejections = 0
        self.residuals = []
        self.correction_sizes = []

    def record_wheels(self, left_rate, right_rate):
        """Take an encoder reading: the rate the wheels are actually turning.

        Integrating the *commanded* speed instead is a mistake worth naming.  A
        command is what the controller asked for, and under Bullet's wheel
        dynamics the rover does not achieve it, least of all while accelerating
        from rest or turning hard.  Odometry built on commands therefore races
        ahead of the rover by far more than slip would explain, which pushed the
        estimate outside ICP's capture radius and locked registration out for
        the rest of the drive.  An encoder measures wheel rotation, so that is
        what this takes, and slip is then the genuine residual difference
        between wheel rotation and ground travel.
        """
        self._last_command = (float(left_rate), float(right_rate))

    # Retained so a caller written against the older interface still runs.
    record_command = record_wheels

    def _propagate(self, seconds):
        left_rate, right_rate = self._last_command
        if seconds <= 0.0:
            return
        speed = (left_rate + right_rate) * WHEEL_RADIUS_M / 2.0
        turn = ((right_rate - left_rate) * WHEEL_RADIUS_M
                / (2.0 * HALF_TRACK_M))
        # Wheels rotate further than the rover travels on loose ground, and the
        # error is systematic rather than zero mean, so it accumulates.
        measured_speed = speed * (1.0 + self.slip
                                  + self.random.normal(0.0, 0.01))
        measured_turn = turn * (1.0 + self.heading_slip
                                + self.random.normal(0.0, 0.01))
        self.estimate[2] += measured_turn * seconds
        self.estimate[0] += measured_speed * math.cos(self.estimate[2]) * seconds
        self.estimate[1] += measured_speed * math.sin(self.estimate[2]) * seconds

    def __call__(self, xy, heading, elapsed):
        """Advance the estimate to ``elapsed`` and return it.

        ``xy`` and ``heading`` are the rover's true pose.  They are used only to
        place the simulated sensor, never to correct the estimate: the
        correction comes from registering the scan against the stored map.
        """
        self._propagate(max(elapsed - self._last_elapsed, 0.0))
        self._last_elapsed = elapsed

        if elapsed >= self._next_update_s:
            self._next_update_s = elapsed + self.update_period_s
            scan = self.lidar.scan(xy, heading)
            before = self.estimate.copy()
            refined, residual, used = register(scan, self.tree, self.estimate)
            limit = (self.residual_tolerance * float(np.median(self.residuals))
                     if self.residuals else self.reject_residual_m)
            limit = max(limit, self.min_residual_limit_m)
            correction = float(np.linalg.norm(refined[:2] - before[:2]))
            if (used >= 3 and residual <= limit
                    and correction <= self.max_correction_m):
                gain = self.correction_gain
                self.estimate[:2] += gain * (refined[:2] - self.estimate[:2])
                heading_step = (refined[2] - self.estimate[2] + math.pi) \
                    % (2 * math.pi) - math.pi
                self.estimate[2] += gain * heading_step
                self.registrations += 1
                self.residuals.append(residual)
                self.correction_sizes.append(correction)
            else:
                self.rejections += 1

        return self.estimate[:2].copy(), float(self.estimate[2])
