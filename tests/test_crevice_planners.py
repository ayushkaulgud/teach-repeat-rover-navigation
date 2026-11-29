"""Tests for the local planner and the sensing it is given.

The sensor tests exist because of a specific bug.  Marking every cell behind a
return as occupied removed tunnelling through thin obstacles but condemned the
entire far field from one scan, so a 20 m sensor solved nothing while a 3 m
sensor solved everything.  A baseline that gets worse as it sees further is not
a baseline, it is a defect, and the horizon test below fails if it comes back.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from crevice_planners import (BLOCKED, FREE, OCCLUDED, UNKNOWN, SensorModel,
                              astar, drive_local, plan_global)
from crevice_world import Crevice, Layout


def world(crevices=()) -> Layout:
    return Layout(tuple(crevices), np.array((10.0, 1.2)), np.pi / 2,
                  np.array((10.0, 12.8)), 20.0, 14.0, 0.42)


def slit(**overrides) -> Crevice:
    values = dict(cx=10.0, cy=7.0, half_length=4.0, half_width=0.35, angle=0.0)
    values.update(overrides)
    return Crevice(**values)


class TestAStar:
    def test_an_open_grid_gives_a_straight_route(self):
        passable = np.ones((20, 20), bool)
        path = astar(passable, (0, 0), (0, 9))
        assert path is not None and len(path) == 10

    def test_a_blocked_start_or_goal_has_no_route(self):
        passable = np.ones((10, 10), bool)
        passable[0, 0] = False
        assert astar(passable, (0, 0), (5, 5)) is None
        passable[0, 0] = True
        passable[5, 5] = False
        assert astar(passable, (0, 0), (5, 5)) is None

    def test_a_wall_across_the_grid_has_no_route(self):
        passable = np.ones((10, 10), bool)
        passable[5, :] = False
        assert astar(passable, (0, 0), (9, 9)) is None

    def test_a_diagonal_cannot_be_cut_between_two_blocked_cells(self):
        passable = np.ones((3, 3), bool)
        passable[0, 1] = passable[1, 0] = False
        assert astar(passable, (0, 0), (1, 1)) is None


class TestGlobalPlanner:
    def test_it_routes_around_a_slit_without_touching_it(self):
        layout = world([slit()])
        path = plan_global(layout)
        assert path is not None
        assert layout.path_clearance(path) > 0.0

    def test_a_crack_with_no_neck_seals_the_world(self):
        sealed = slit(half_length=14.0)
        assert plan_global(world([sealed])) is None

    def test_a_crack_with_a_neck_is_crossable_through_the_neck(self):
        crack = slit(half_length=14.0, neck_centre=-4.0, neck_half_width=1.2)
        layout = world([crack])
        path = plan_global(layout)
        assert path is not None
        # It has to pass within a neck's width of the neck centre.
        neck = crack.neck_position()
        assert np.min(np.linalg.norm(path - neck, axis=1)) < 1.2


class TestSensor:
    def test_cells_before_a_return_are_free_and_the_return_is_blocked(self):
        layout = world([slit()])
        grid = np.full(layout.grid_shape(0.1), UNKNOWN, np.uint8)
        SensorModel(range_m=5.0).observe(layout, np.array((10.0, 2.0)), grid, 0.1)
        assert grid[layout.to_cell((10.0, 4.0), 0.1)] == FREE
        # The slit's near face is at y = 6.65, which is the cell centred there.
        assert grid[layout.to_cell((10.0, 6.68), 0.1)] == BLOCKED

    def test_the_occlusion_band_behind_a_return_is_bounded(self):
        """A single scan must not condemn the whole far field."""
        layout = world([slit()])
        grid = np.full(layout.grid_shape(0.1), UNKNOWN, np.uint8)
        SensorModel(range_m=20.0, shadow_depth_m=1.0).observe(
            layout, np.array((10.0, 2.0)), grid, 0.1)
        # Just behind the slit: occluded.  Far behind it: still merely unknown.
        assert grid[layout.to_cell((10.0, 7.4), 0.1)] == OCCLUDED
        assert grid[layout.to_cell((10.0, 12.0), 0.1)] == UNKNOWN

    def test_a_later_sighting_clears_an_earlier_shadow(self):
        layout = world([slit()])
        grid = np.full(layout.grid_shape(0.1), UNKNOWN, np.uint8)
        sensor = SensorModel(range_m=6.0)
        sensor.observe(layout, np.array((10.0, 2.0)), grid, 0.1)
        assert grid[layout.to_cell((10.0, 7.5), 0.1)] == OCCLUDED
        sensor.observe(layout, np.array((10.0, 9.0)), grid, 0.1)
        assert grid[layout.to_cell((10.0, 7.5), 0.1)] == FREE


class TestLocalDriving:
    def test_an_empty_world_is_crossed_almost_straight(self):
        layout = world()
        result = drive_local(layout)
        assert result.success
        assert result.distance_m < 1.25 * float(
            np.linalg.norm(layout.goal - layout.start))

    @pytest.mark.parametrize("optimistic", [True, False])
    def test_a_drive_reported_successful_never_touched_an_obstacle(self, optimistic):
        layout = world([slit(), slit(cy=10.0, cx=7.0, angle=0.3)])
        result = drive_local(layout, unknown_is_free=optimistic)
        if result.success:
            assert result.min_clearance_m > 0.0

    def test_a_sealed_world_fails_rather_than_colliding(self):
        layout = world([slit(half_length=14.0)])
        result = drive_local(layout)
        assert not result.success
        assert result.min_clearance_m > 0.0

    def test_seeing_further_does_not_make_the_drive_worse(self):
        """The regression guard: a longer horizon must not lose a solved case."""
        layout = world([slit(), slit(cy=10.0, cx=12.0, angle=-0.2)])
        short = drive_local(layout, sensor=SensorModel(range_m=3.0))
        long = drive_local(layout, sensor=SensorModel(range_m=20.0))
        assert short.success and long.success
        assert long.distance_m <= short.distance_m * 1.15


class TestGuidedDriving:
    """A stored path may bias the planner; it may never override the map."""

    def test_a_guide_through_a_crevice_does_not_drive_the_rover_into_it(self):
        from crevice_planners import guide_cost
        layout = world([slit()])
        straight_through = np.array([layout.start, layout.goal])
        result = drive_local(layout, guide=straight_through, guide_weight=50.0)
        assert result.min_clearance_m > 0.0
        # The penalty field is finite and nonnegative everywhere, so it can
        # only reorder passable cells, never unblock one.
        cost = guide_cost(layout, straight_through, 0.1, weight=3.0)
        assert np.all(np.isfinite(cost)) and cost.min() >= 0.0

    def test_a_guide_is_not_required_and_changes_nothing_when_absent(self):
        layout = world([slit()])
        assert drive_local(layout, guide=None).success == drive_local(layout).success

    def test_a_guide_steers_the_choice_of_route_where_the_map_allows_both(self):
        """Two ways round a slit; the guide decides which one is taken."""
        layout = world([slit()])
        left = np.array([[10.0, 1.2], [4.0, 4.0], [4.0, 10.0], [10.0, 12.8]])
        right = np.array([[10.0, 1.2], [16.0, 4.0], [16.0, 10.0], [10.0, 12.8]])
        went_left = drive_local(layout, guide=left, guide_weight=6.0)
        went_right = drive_local(layout, guide=right, guide_weight=6.0)
        assert went_left.success and went_right.success
        assert went_left.path[:, 0].min() < went_right.path[:, 0].min()
        assert went_right.path[:, 0].max() > went_left.path[:, 0].max()
