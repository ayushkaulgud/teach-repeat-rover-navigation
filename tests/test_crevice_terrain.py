"""Terrain the sensor cannot see: the invariants the study depends on.

The central claim is that soft ground is invisible to range sensing at any
horizon. If it leaked into the signed-distance field, the sensor would report
it, the planner would inflate around it, and every result would be a result
about geometry again. These tests hold that boundary.
"""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from crevice_planners import UNKNOWN, SensorModel, drive_local
from crevice_terrain import (OrbitalSurvey, SoftGround, TerrainWorld,
                             keepout, open_terrain, prior_cost)
from crevice_world import DEFAULT_RESOLUTION_M as RES
from crevice_world import Layout


def bare(width=20.0, height=14.0):
    return Layout((), np.array((10.0, 1.2)), np.pi / 2,
                  np.array((10.0, 12.8)), width, height)


class SoftGroundIsInvisibleTests(unittest.TestCase):
    def setUp(self):
        self.layout = bare()
        self.patch = SoftGround(10.0, 7.0, 1.5)
        self.world = TerrainWorld(self.layout, (self.patch,))

    def test_clearance_is_untouched_by_soft_ground(self):
        """The whole design rests on this: soft ground is not geometry."""
        xs, ys = self.layout.cell_centres(RES)
        with_soft = self.world.layout.clearance(xs, ys)
        without = bare().clearance(xs, ys)
        np.testing.assert_array_equal(with_soft, without)
        self.assertGreater(float(self.layout.clearance(10.0, 7.0)), 0.0)

    def test_the_sensor_cannot_see_it_at_any_range(self):
        for horizon in (2.0, 6.0, 20.0):
            soft_grid = np.full(self.layout.grid_shape(RES), UNKNOWN, np.uint8)
            firm_grid = np.full(self.layout.grid_shape(RES), UNKNOWN, np.uint8)
            SensorModel(range_m=horizon).observe(
                self.world.layout, np.array((10.0, 5.0)), soft_grid, RES)
            SensorModel(range_m=horizon).observe(
                bare(), np.array((10.0, 5.0)), firm_grid, RES)
            np.testing.assert_array_equal(soft_grid, firm_grid)

    def test_driving_into_it_is_bogged_down_not_a_collision(self):
        result = drive_local(self.world.layout, sensor=SensorModel(range_m=3.0),
                             trap=self.world.trapped)
        self.assertFalse(result.success)
        self.assertEqual(result.reason, "bogged down in soft ground")
        # A trap is not a wall: nothing was touched.
        self.assertGreater(result.min_clearance_m, 0.0)

    def test_without_the_trap_hook_the_same_drive_succeeds(self):
        """Confirms the failure above comes from the hook, not the world."""
        result = drive_local(self.world.layout, sensor=SensorModel(range_m=3.0))
        self.assertTrue(result.success)


class FirmRouteTests(unittest.TestCase):
    def test_a_sealed_corridor_has_no_firm_route(self):
        wall = tuple(SoftGround(x, 7.0, 1.2) for x in np.arange(0.0, 21.0, 1.0))
        self.assertFalse(TerrainWorld(bare(), wall).firm_route_exists())

    def test_an_open_world_has_one(self):
        self.assertTrue(TerrainWorld(bare(), (SoftGround(3.0, 7.0, 1.0),))
                        .firm_route_exists())

    def test_generated_worlds_always_have_one(self):
        for seed in range(12):
            world = open_terrain(np.random.default_rng(seed))
            self.assertIsNotNone(world)
            self.assertTrue(world.firm_route_exists())
            self.assertGreaterEqual(len(world.soft), 1)


class OrbitalSurveyTests(unittest.TestCase):
    """Effective recall is emergent, not the parameter. Pin the relationship.

    Nearly misread this while building it: `recall` is the chance of flagging
    one ORBITAL cell that is mostly soft, so the fraction of truly soft ground
    that ends up flagged also depends on cell size against trap size. At the
    native grid resolution the two coincide; coarser cells lose patch edges
    that no downstream processing can recover. Any reported recall has to be
    measured off the map rather than quoted from the input.
    """

    def setUp(self):
        self.world = open_terrain(np.random.default_rng(1))
        self.truth = self.world.soft_mask()

    def measured(self, cell_m, seeds=16, **kw):
        survey = OrbitalSurvey(cell_m=cell_m, recall=0.8,
                               false_positive=0.05, **kw)
        got = [survey.flags(self.world, np.random.default_rng(900 + s))
               for s in range(seeds)]
        recall = np.mean([(f & self.truth).sum() / self.truth.sum() for f in got])
        fp = np.mean([(f & ~self.truth).sum() / (~self.truth).sum() for f in got])
        return float(recall), float(fp)

    def test_native_resolution_recovers_the_parameter(self):
        recall, fp = self.measured(RES)
        self.assertAlmostEqual(recall, 0.8, delta=0.03)
        self.assertAlmostEqual(fp, 0.05, delta=0.02)

    def test_coarser_cells_lose_recall_monotonically(self):
        recalls = [self.measured(c)[0] for c in (RES, 0.5, 1.0, 2.0)]
        for finer, coarser in zip(recalls, recalls[1:]):
            self.assertGreater(finer, coarser)
        self.assertLess(recalls[-1], 0.55)

    def test_false_positive_rate_is_unaffected_by_cell_size(self):
        """It is a property of the sampling, not of the resolution floor."""
        for cell in (RES, 1.0, 2.0):
            self.assertAlmostEqual(self.measured(cell)[1], 0.05, delta=0.025)

    def test_registration_offset_moves_the_map_without_wrapping(self):
        survey = OrbitalSurvey(cell_m=RES, recall=1.0, false_positive=0.0)
        straight = survey.flags(self.world, np.random.default_rng(7))
        shifted = OrbitalSurvey(cell_m=RES, recall=1.0, false_positive=0.0,
                                offset_m=(3.0, 0.0)).flags(
            self.world, np.random.default_rng(7))
        self.assertEqual(int(straight.sum()) > 0, True)
        self.assertFalse(np.array_equal(straight, shifted))
        # Rolled flags must not reappear on the opposite edge.
        self.assertFalse(shifted[:, :int(3.0 / RES)].any())
        np.testing.assert_array_equal(shifted[:, int(3.0 / RES):],
                                      straight[:, :-int(3.0 / RES)])


class PriorFieldTests(unittest.TestCase):
    def setUp(self):
        self.layout = bare()
        self.flags = np.zeros(self.layout.grid_shape(RES), bool)
        self.flags[60:80, 80:120] = True

    def test_cost_is_highest_inside_and_decays_outside(self):
        field = prior_cost(self.flags, RES, weight=6.0, falloff_m=0.6)
        self.assertAlmostEqual(float(field[70, 100]), 6.0, delta=1e-6)
        near = float(field[70, 125])
        far = float(field[70, 160])
        self.assertGreater(near, far)
        self.assertGreaterEqual(far, 0.0)

    def test_no_flags_means_no_cost(self):
        field = prior_cost(np.zeros_like(self.flags), RES)
        self.assertEqual(float(field.max()), 0.0)

    def test_keepout_is_inflated_by_the_footprint(self):
        blocked = keepout(self.flags, self.layout, RES)
        self.assertGreater(int(blocked.sum()), int(self.flags.sum()))
        self.assertTrue(blocked[self.flags].all())


if __name__ == "__main__":
    unittest.main()
