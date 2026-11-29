"""Tests for the route difficulty scoring used to select benchmark routes.

The scorer decides which routes the planner comparison runs on, so a silent
change here would quietly change every downstream result.
"""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from route_miner import difficulty_rank, score_window  # noqa: E402


def _straight_poses(count=260, step=0.12):
    x = np.arange(count) * step
    return np.column_stack((x, np.zeros(count), np.zeros(count)))


def _wiggly_poses(count=260, step=0.12, amplitude=1.4, cycles=3.0):
    x = np.arange(count) * step
    y = amplitude * np.sin(cycles * 2 * math.pi * np.arange(count) / count)
    return np.column_stack((x, y, np.zeros(count)))


def _far_endpoints(poses, offset=40.0):
    """Laser returns well clear of every route, one array per scan."""
    cloud = poses[:, :2] + np.array((0.0, offset))
    return [cloud.copy() for _ in range(len(poses))]


class RouteMinerTest(unittest.TestCase):

    def test_straight_route_scores_easier_than_a_wiggly_one(self):
        straight = _straight_poses()
        wiggly = _wiggly_poses()
        easy = score_window(straight, _far_endpoints(straight), 0, len(straight))
        hard = score_window(wiggly, _far_endpoints(wiggly), 0, len(wiggly))
        self.assertIsNotNone(easy)
        self.assertIsNotNone(hard)
        self.assertGreater(hard["turning_per_m_radpm"], easy["turning_per_m_radpm"])
        self.assertGreater(hard["tortuosity"], easy["tortuosity"])
        self.assertGreater(difficulty_rank(hard), difficulty_rank(easy))

    def test_tortuosity_of_a_straight_route_is_about_one(self):
        straight = _straight_poses()
        record = score_window(straight, _far_endpoints(straight), 0, len(straight))
        self.assertAlmostEqual(record["tortuosity"], 1.0, places=2)

    def test_distinct_turns_counts_sustained_direction_changes(self):
        wiggly = _wiggly_poses(cycles=3.0)
        record = score_window(wiggly, _far_endpoints(wiggly), 0, len(wiggly))
        # Three sine cycles cannot be traversed with fewer than a few turns.
        self.assertGreaterEqual(record["distinct_turns"], 3)
        self.assertGreaterEqual(record["curvature_reversals"], 2)

    def test_degenerate_windows_are_rejected_rather_than_scored(self):
        poses = _straight_poses(count=6)
        self.assertIsNone(score_window(poses, _far_endpoints(poses), 0, len(poses)))
        stationary = np.zeros((260, 3))
        self.assertIsNone(score_window(stationary, _far_endpoints(stationary),
                                       0, len(stationary)))

    def test_difficulty_rank_is_bounded_and_monotone_in_exposure(self):
        base = {
            "turning_per_m_radpm": 0.10, "tortuosity": 1.10,
            "obstacle_exposure_frac": 0.10, "minimum_route_clearance_m": 1.0,
            "curvature_reversals": 2,
        }
        exposed = dict(base, obstacle_exposure_frac=0.90)
        self.assertGreater(difficulty_rank(exposed), difficulty_rank(base))
        self.assertGreaterEqual(difficulty_rank(base), 0.0)
        self.assertLessEqual(difficulty_rank(exposed), 1.0)


if __name__ == "__main__":
    unittest.main()
