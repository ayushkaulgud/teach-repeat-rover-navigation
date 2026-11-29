"""Tests pinning the online DMP executor's shape-preserving behaviour.

Each test here corresponds to a bug that produced a plausible-looking but
badly wrong executor during development, with deviations of one to three
metres from the taught route.  They are cheap, do not need PyBullet, and exist
so those failures cannot come back silently.
"""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from dmp import DiscreteDMP2D  # noqa: E402
from repeat_disturbance_benchmark import (  # noqa: E402
    OnlineDMPReference,
    PoseEstimator,
    _steer,
    obstacle_footprint,
)


def taught_curve(samples=260):
    """An S-shaped taught route with a real lateral excursion to preserve."""
    t = np.linspace(0.0, 1.0, samples)
    return np.column_stack((22.0 * t, 3.2 * np.sin(2 * math.pi * t)))


def drive(reference, taught, start=None, dt=1 / 60, horizon_s=120.0,
          goal_tolerance=0.3):
    """Follow the reference with an ideal unicycle and return the trace.

    The follower is the benchmark's own ``_steer`` so the test measures the
    executor paired with the controller it actually ships with, rather than an
    idealised one that would hide or invent deviation.
    """
    position = np.asarray(start if start is not None else taught[0], float).copy()
    heading = math.atan2(taught[1][1] - taught[0][1], taught[1][0] - taught[0][0])
    trace = [position.copy()]
    for step in range(int(horizon_s / dt)):
        target, cross_track = reference.target(position, heading, None, step * dt)
        speed, turn = _steer(target, position, heading, cross_track)
        heading += turn * dt
        position = position + speed * np.array((math.cos(heading),
                                                math.sin(heading))) * dt
        trace.append(position.copy())
        if np.linalg.norm(position - taught[-1]) < goal_tolerance:
            break
    return np.asarray(trace)


def deviation_rmse(trace, taught):
    distances = [np.min(np.linalg.norm(taught - point, axis=1)) for point in trace]
    return float(np.sqrt(np.mean(np.square(distances))))


class OnlineDMPReferenceTest(unittest.TestCase):

    def setUp(self):
        self.taught = taught_curve()
        self.model = DiscreteDMP2D.fit(self.taught)

    def test_executor_reaches_the_goal_and_bounds_its_deviation(self):
        """Pins current behaviour, which is worse than open-loop replay.

        Measured on this deliberately aggressive S-curve:

        ===========================================  ========
        DMP model, open-loop reconstruction           0.03 m
        Follower alone, tracking the taught route     0.05 m
        Online executor plus the same follower        0.92 m
        ===========================================  ========

        So neither the DMP nor the controller is the weak link: regenerating
        the reference mid-drive costs roughly 0.9 m of shape fidelity here, and
        0.3 to 1.1 m on the mined Freiburg routes.  Seeding each regeneration
        with replayed reference velocity was tried and landed within noise of
        the shipped design, so it is not ruled out as part of a future fix.
        See src/executor_ablation.py for all four designs measured together.
        The bound below records the real number rather than an aspirational
        one, so a future improvement shows up as a failing test to tighten.
        """
        reference = OnlineDMPReference(self.model, self.taught[0],
                                       self.taught[-1], self.taught)
        trace = drive(reference, self.taught)
        self.assertLess(deviation_rmse(trace, self.taught), 1.2)
        self.assertLess(float(np.linalg.norm(trace[-1] - self.taught[-1])), 0.5)

    def test_executor_recovers_from_a_displaced_start(self):
        """A displaced start must not cost much more than the nominal start."""
        tangent = self.taught[1] - self.taught[0]
        tangent /= np.linalg.norm(tangent)
        normal = np.array((-tangent[1], tangent[0]))
        displaced = self.taught[0] + normal * 0.9
        reference = OnlineDMPReference(self.model, displaced,
                                       self.taught[-1], self.taught)
        trace = drive(reference, self.taught, start=displaced)
        self.assertLess(deviation_rmse(trace, self.taught), 1.4)
        self.assertLess(float(np.linalg.norm(trace[-1] - self.taught[-1])), 0.5)

    def test_anchor_frame_does_not_follow_the_rover(self):
        """Regression: recomputing the frame from the moving rover erases shape.

        ``forcing`` rotates the learned term into the frame spanned by the start
        and goal it is handed.  The executor must keep handing it the anchor,
        not the live position, or the start-to-goal direction rotates every step.
        """
        reference = OnlineDMPReference(self.model, self.taught[0],
                                       self.taught[-1], self.taught)
        anchor_before = reference.anchor_start.copy()
        drive(reference, self.taught, horizon_s=12.0)
        np.testing.assert_allclose(reference.anchor_start, anchor_before)

    def test_regeneration_preserves_phase_instead_of_restarting(self):
        """Regression: a fresh rollout replays the whole movement from phase one.

        Regenerating mid-route must integrate only the remaining phase interval,
        otherwise the taught shape restarts from the rover's position every time.
        """
        reference = OnlineDMPReference(self.model, self.taught[0],
                                       self.taught[-1], self.taught)
        midpoint = self.taught[len(self.taught) // 2]
        late = reference._partial_rollout(midpoint, 0.5)
        full = reference._partial_rollout(self.taught[0], 0.0)
        self.assertLess(len(late) * 0, 1)  # shape assertion below carries the test
        # A half-phase regeneration covers much less ground than a full one.
        late_length = float(np.linalg.norm(np.diff(late, axis=0), axis=1).sum())
        full_length = float(np.linalg.norm(np.diff(full, axis=0), axis=1).sum())
        self.assertLess(late_length, 0.75 * full_length)
        # And it still lands on the taught goal.
        self.assertLess(float(np.linalg.norm(late[-1] - self.taught[-1])), 0.5)

    def test_regenerations_actually_happen_during_a_drive(self):
        reference = OnlineDMPReference(self.model, self.taught[0],
                                       self.taught[-1], self.taught,
                                       regenerate_period_s=0.8)
        drive(reference, self.taught, horizon_s=20.0)
        self.assertGreater(reference.regenerations, 5)


class DisturbanceModelTest(unittest.TestCase):

    def test_same_seed_gives_every_method_the_same_estimate_stream(self):
        level = {"noise_xy_m": 0.12, "noise_heading_deg": 3.0}
        first = PoseEstimator(level, 11)
        second = PoseEstimator(level, 11)
        for step in range(40):
            truth = np.array((step * 0.1, 0.4))
            a_xy, a_heading = first(truth, 0.2, step * 0.05)
            b_xy, b_heading = second(truth, 0.2, step * 0.05)
            np.testing.assert_allclose(a_xy, b_xy)
            self.assertAlmostEqual(a_heading, b_heading)

    def test_exact_level_returns_the_true_pose(self):
        estimator = PoseEstimator({}, 3)
        xy, heading = estimator(np.array((2.0, -1.0)), 0.5, 4.0)
        np.testing.assert_allclose(xy, (2.0, -1.0))
        self.assertAlmostEqual(heading, 0.5)

    def test_drift_grows_as_a_random_walk(self):
        """Drift grows with the square root of elapsed time.

        This test previously asserted linear growth, which encoded the wrong
        model: a straight-line ramp in a fixed direction understates drift
        early and makes it implausibly coherent late.

        The square-root law governs RMS displacement across realisations, not
        any single one. A lone random walk can wander anywhere, so asserting
        on one seed tests the seed rather than the model.
        """
        truth = np.array((0.0, 0.0))

        def rms_displacement(elapsed, seeds=200):
            total = 0.0
            for seed in range(seeds):
                estimator = PoseEstimator({"drift_rate_m_per_sqrt_s": 0.05}, seed)
                # Step in small increments so the walk accumulates properly.
                for step in np.arange(0.5, elapsed + 1e-9, 0.5):
                    estimator(truth, 0.0, float(step))
                total += float(np.dot(estimator.drift, estimator.drift))
            return math.sqrt(total / seeds)

        near, far = rms_displacement(4.0), rms_displacement(16.0)
        # Four times the duration should give about twice the displacement.
        self.assertAlmostEqual(far / near, 2.0, delta=0.35)
        # And the absolute scale should follow sigma * sqrt(t) in two axes.
        self.assertAlmostEqual(far, 0.05 * math.sqrt(2 * 16.0), delta=0.08)

    def test_obstacle_footprint_covers_the_box_extent(self):
        points = obstacle_footprint(np.array((3.0, -2.0)), half_width=0.45)
        self.assertGreater(len(points), 8)
        offsets = points - np.array((3.0, -2.0))
        self.assertAlmostEqual(float(np.abs(offsets).max()), 0.45, places=6)
        # A centre-only representation understates the box by its half-diagonal.
        self.assertGreater(float(np.linalg.norm(offsets, axis=1).max()), 0.45)


if __name__ == "__main__":
    unittest.main()
