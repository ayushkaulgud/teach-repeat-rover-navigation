"""Tests pinning the closed-loop localiser's behaviour.

Each test here corresponds to a defect found while building the module.  All
four produced drives that looked plausible and were wrong, so they are pinned
rather than described.  None of these need PyBullet: the registration and
odometry paths are exercised against synthetic geometry.
"""

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from closed_loop_icp import (  # noqa: E402
    HALF_TRACK_M,
    ICPLocalizer,
    WHEEL_RADIUS_M,
    register,
    trimmed_residual,
)


def corridor(length=30.0, width=6.0, spacing=0.25):
    """Two parallel walls plus an end wall, enough structure to register against."""
    along = np.arange(0.0, length, spacing)
    across = np.arange(-width / 2, width / 2, spacing)
    lower = np.column_stack((along, np.full_like(along, -width / 2)))
    upper = np.column_stack((along, np.full_like(along, width / 2)))
    end = np.column_stack((np.full_like(across, length), across))
    return np.vstack((lower, upper, end))


def scan_from(points, xy, heading, max_range=15.0):
    """Points within range, expressed in the sensor frame."""
    relative = points - np.asarray(xy, float)
    keep = np.linalg.norm(relative, axis=1) < max_range
    relative = relative[keep]
    rotation = np.array(((math.cos(-heading), -math.sin(-heading)),
                         (math.sin(-heading), math.cos(-heading))))
    return relative @ rotation.T


class TrimmedResidualTest(unittest.TestCase):

    def test_tail_outliers_do_not_dominate(self):
        """Regression: a plain RMSE refused every update near an unmapped object.

        Anything the stored map does not contain is matched far away, so with a
        mean-square residual the screen fired exactly when the rover most needed
        to localise.
        """
        clean = np.full(100, 0.09)
        contaminated = np.concatenate((np.full(90, 0.09), np.full(10, 3.0)))
        plain_rmse = float(np.sqrt(np.mean(contaminated ** 2)))
        self.assertGreater(plain_rmse, 0.9)
        self.assertLess(trimmed_residual(contaminated), 0.12)
        self.assertAlmostEqual(trimmed_residual(clean), 0.09, places=6)

    def test_empty_input_is_infinite_not_an_error(self):
        self.assertEqual(trimmed_residual(np.zeros(0)), float("inf"))


class RegisterTest(unittest.TestCase):

    def setUp(self):
        self.points = corridor()
        self.tree = cKDTree(self.points)
        self.truth = np.array((12.0, 0.0, 0.2))
        self.scan = scan_from(self.points, self.truth[:2], self.truth[2])

    def test_small_offset_is_corrected(self):
        guess = self.truth + np.array((0.25, -0.15, math.radians(3)))
        refined, residual, used = register(self.scan, self.tree, guess)
        self.assertGreater(used, 10)
        self.assertLess(float(np.linalg.norm(refined[:2] - self.truth[:2])),
                        float(np.linalg.norm(guess[:2] - self.truth[:2])))

    def test_residual_is_reported_and_finite(self):
        refined, residual, used = register(self.scan, self.tree, self.truth.copy())
        self.assertTrue(math.isfinite(residual))
        self.assertGreaterEqual(residual, 0.0)

    def test_too_few_points_returns_the_prior_unchanged(self):
        prior = self.truth.copy()
        refined, residual, used = register(np.zeros((1, 2)), self.tree, prior)
        np.testing.assert_allclose(refined, prior)
        self.assertEqual(used, 0)


class OdometryTest(unittest.TestCase):
    """The localiser integrates encoder readings, not controller commands."""

    def _localiser(self, **kwargs):
        return ICPLocalizer(corridor(), np.zeros(3),
                            update_period_s=math.inf,  # odometry only
                            lidar=object(), seed=0, **kwargs)

    def test_wheel_rates_integrate_to_the_expected_speed(self):
        localiser = self._localiser(slip=0.0, heading_slip=0.0)
        rate = 1.0 / WHEEL_RADIUS_M  # both wheels: 1 m/s forward
        localiser.record_wheels(rate, rate)
        localiser(np.zeros(2), 0.0, 1.0)
        self.assertAlmostEqual(float(localiser.estimate[0]), 1.0, delta=0.05)
        self.assertAlmostEqual(float(localiser.estimate[1]), 0.0, delta=0.02)

    def test_differential_wheel_rates_turn_the_estimate(self):
        localiser = self._localiser(slip=0.0, heading_slip=0.0)
        rate = 1.0 / WHEEL_RADIUS_M
        localiser.record_wheels(-rate, rate)  # spin in place
        localiser(np.zeros(2), 0.0, 1.0)
        expected = 1.0 / HALF_TRACK_M
        self.assertAlmostEqual(float(localiser.estimate[2]), expected, delta=0.1)

    def test_slip_makes_odometry_over_report_distance(self):
        localiser = self._localiser(slip=0.10, heading_slip=0.0)
        rate = 1.0 / WHEEL_RADIUS_M
        localiser.record_wheels(rate, rate)
        localiser(np.zeros(2), 0.0, 1.0)
        # Wheels turned 1 m worth; the estimate should believe it went further.
        self.assertGreater(float(localiser.estimate[0]), 1.05)

    def test_record_command_still_works_for_older_callers(self):
        localiser = self._localiser(slip=0.0, heading_slip=0.0)
        rate = 1.0 / WHEEL_RADIUS_M
        localiser.record_command(rate, rate)  # the older name
        localiser(np.zeros(2), 0.0, 1.0)
        self.assertAlmostEqual(float(localiser.estimate[0]), 1.0, delta=0.05)


class CorrectionScreenTest(unittest.TestCase):
    """Regression: an unbounded correction teleported the estimate.

    Drives that accepted one finished with 6 m and 13 m of pose error after
    wandering for twice their normal duration.
    """

    class _StubLidar:
        def __init__(self, points):
            self.points = points

        def scan(self, xy, heading):
            return scan_from(self.points, xy, heading)

    def _localiser(self, **kwargs):
        points = corridor()
        return ICPLocalizer(points, np.array((12.0, 0.0, 0.2)),
                            update_period_s=0.5, slip=0.0, heading_slip=0.0,
                            lidar=self._StubLidar(points), seed=0, **kwargs)

    def test_a_large_jump_is_refused(self):
        localiser = self._localiser(max_correction_m=0.05)
        localiser.estimate = np.array((12.0, 2.5, 0.2))  # far from truth
        before = localiser.estimate.copy()
        localiser(np.array((12.0, 0.0)), 0.2, 1.0)
        np.testing.assert_allclose(localiser.estimate, before, atol=1e-9)
        self.assertEqual(localiser.registrations, 0)
        self.assertGreaterEqual(localiser.rejections, 1)

    def test_a_plausible_correction_is_accepted(self):
        localiser = self._localiser(max_correction_m=1.0)
        localiser.estimate = np.array((12.12, 0.08, 0.2))
        localiser(np.array((12.0, 0.0)), 0.2, 1.0)
        self.assertEqual(localiser.registrations, 1)
        self.assertLess(float(np.linalg.norm(localiser.estimate[:2]
                                             - np.array((12.0, 0.0)))), 0.12)

    def test_residual_floor_prevents_lockout_without_allowing_large_jumps(self):
        for floor, displacement, accepted in ((0.0, 0.1, 0), (0.1, 0.1, 1),
                                               (0.1, 0.7, 0)):
            localiser = self._localiser(min_residual_limit_m=floor)
            localiser.residuals.append(0.03)
            match = localiser.estimate + np.array((displacement, 0.0, 0.0))
            with patch("closed_loop_icp.register", return_value=(match, 0.08, 30)):
                localiser(np.array((12.0, 0.0)), 0.2, 1.0)
            self.assertEqual(localiser.registrations, accepted)

    def test_default_gain_applies_the_whole_correction(self):
        """Blending was measured at 0.35 and was worse, so the default is 1.0."""
        localiser = self._localiser()
        self.assertEqual(localiser.correction_gain, 1.0)


if __name__ == "__main__":
    unittest.main()
