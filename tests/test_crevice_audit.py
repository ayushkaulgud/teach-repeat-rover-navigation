import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from crevice_matched_gap_study import check_pair, first_gap, make_pair
from crevice_planners import guide_cost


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


if __name__ == "__main__":
    unittest.main()
