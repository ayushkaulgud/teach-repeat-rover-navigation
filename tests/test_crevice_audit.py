import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from crevice_ask_study import run_arm
from crevice_matched_gap_study import check_pair, first_gap, make_pair
from crevice_planners import guide_cost
from crevice_vantage import (MIN_PASSAGE_RETURNS, gap_mouths, passage_returns,
                            seen_from, vantage_pair)


class CreviceAuditTests(unittest.TestCase):
    def setUp(self):
        self.pair = make_pair(np.random.default_rng(7))

    def test_obstacle_points_respect_openings_and_sample_jambs(self):
        layout = self.pair[0]
        barrier = layout.crevices[0]
        points = layout.obstacle_points()
        band = points[np.abs(points[:, 1] - barrier.cy) < barrier.half_width + 1e-6]
        for centre, half_width in barrier.necks:
            dx = np.abs(band[:, 0] - barrier.cx - centre)
            self.assertTrue(np.all(dx >= half_width - 1e-6))
            self.assertTrue(np.any(np.isclose(dx, half_width, atol=1e-6)))

    def test_pair_connectivity_and_crossing_id(self):
        check_pair(self.pair)
        layout = self.pair[0]
        barrier = layout.crevices[0]
        for side, (centre, _) in zip((-1, 1), barrier.necks):
            x = barrier.cx + centre
            path = np.array(((x, barrier.cy - 1), (x, barrier.cy + 1)))
            self.assertEqual(first_gap(layout, path), side)
        self.assertEqual(first_gap(layout, np.array([[0.5, 5.0], [0.5, 6.0]])), 0)

    def test_single_point_guide_has_nonzero_cost_elsewhere(self):
        layout = self.pair[0]
        point = np.array([[7., 5.5]])
        cost = guide_cost(layout, point, 0.1, weight=3)
        self.assertEqual(cost[layout.to_cell(point[0], 0.1)], 0.)
        self.assertGreater(cost[layout.to_cell((13., 5.5), 0.1)], 2.)

    def test_sealed_vantage_senses_roof_only_from_blocked_opening(self):
        pair = vantage_pair(np.random.default_rng(20261202))
        self.assertIsNotNone(pair)
        check_pair(pair)
        for viable, layout in zip((-1, 1), pair):
            start_scan = seen_from(layout, layout.start, 3.0)
            for side, pose in gap_mouths(layout):
                self.assertLess(passage_returns(layout, start_scan, side),
                                MIN_PASSAGE_RETURNS)
                scan = seen_from(layout, pose, 3.0)
                self.assertEqual(passage_returns(layout, scan, side) >=
                                 MIN_PASSAGE_RETURNS, side != viable)

    def test_look_both_inspects_far_mouth_when_near_mouth_is_open(self):
        pair = vantage_pair(np.random.default_rng(20261202))
        self.assertIsNotNone(pair)
        layout = pair[1]
        row = run_arm(layout, "look_both", 3.0, 1)
        self.assertEqual(row["inspections"], 2)
        self.assertEqual(row["reached"], 1)
        self.assertEqual(row["took_viable"], 1)


if __name__ == "__main__":
    unittest.main()
