"""Geometry and metric tests for the crevice world.

The signed-distance tests matter more than they look.  An earlier version
modelled a necked crack as a notch subtracted from one rectangle, which gives a
distance that is wrong at the reflex corner where the cut meets the slit face.
A planner routed through that corner and reported clearance it did not have, so
these tests pin the exact two-rectangle formulation in place.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from crevice_world import (Crevice, Layout, crossing_offsets, rounded_ends)


def plain_slit(**overrides) -> Crevice:
    values = dict(cx=10.0, cy=7.0, half_length=4.0, half_width=0.35, angle=0.0)
    values.update(overrides)
    return Crevice(**values)


def world(crevices) -> Layout:
    return Layout(tuple(crevices), np.array((10.0, 1.2)), np.pi / 2,
                  np.array((10.0, 12.8)), 20.0, 14.0, 0.42)


class TestSignedDistance:
    def test_centre_of_a_slit_is_inside_by_its_half_width(self):
        assert plain_slit().signed_distance(10.0, 7.0) == pytest.approx(-0.35)

    def test_distance_above_a_slit_is_measured_from_its_face(self):
        assert plain_slit().signed_distance(10.0, 9.0) == pytest.approx(1.65)

    def test_beyond_the_end_the_distance_is_measured_from_the_tip(self):
        assert plain_slit().signed_distance(15.0, 7.0) == pytest.approx(1.0)

    def test_rotation_moves_the_slit_but_not_its_distances(self):
        upright = plain_slit(angle=np.pi / 2)
        assert upright.signed_distance(10.0, 11.0) == pytest.approx(0.0, abs=1e-9)
        assert upright.signed_distance(12.0, 7.0) == pytest.approx(1.65)


class TestNeck:
    def test_a_plain_slit_has_one_span(self):
        assert plain_slit().spans() == ((-4.0, 4.0),)
        assert not plain_slit().has_neck

    def test_a_neck_splits_the_slit_into_two_spans(self):
        crack = plain_slit(neck_centre=1.0, neck_half_width=0.5)
        assert crack.has_neck
        assert crack.spans() == ((-4.0, 0.5), (1.5, 4.0))

    def test_the_neck_centre_is_free_and_exactly_as_wide_as_declared(self):
        crack = plain_slit(neck_centre=1.0, neck_half_width=0.5)
        # Standing in the middle of the neck, the nearest obstacle is the cut
        # face of either piece, which is half the neck width away.
        assert crack.signed_distance(11.0, 7.0) == pytest.approx(0.5)

    def test_the_corner_distance_is_exact_rather_than_approximated(self):
        # The point sits diagonally off the corner at local (1.5, 0.35).  A
        # subtraction-based signed distance understates this badly; the true
        # answer is the plain Euclidean distance to that corner.
        crack = plain_slit(neck_centre=1.0, neck_half_width=0.5)
        got = crack.signed_distance(11.2, 7.75)
        assert got == pytest.approx(float(np.hypot(0.3, 0.4)))

    def test_a_neck_wider_than_the_slit_leaves_no_obstacle_in_the_way(self):
        crack = plain_slit(neck_centre=0.0, neck_half_width=9.0)
        assert crack.signed_distance(10.0, 7.0) > 0.0

    def test_neck_position_is_reported_in_world_coordinates(self):
        crack = plain_slit(angle=np.pi / 2, neck_centre=2.0, neck_half_width=0.5)
        assert crack.neck_position() == pytest.approx(np.array((10.0, 9.0)))
        assert plain_slit().neck_position() is None


class TestLayout:
    def test_walls_count_as_obstacles(self):
        layout = world([plain_slit()])
        assert layout.clearance(0.2, 7.0) < 0.0
        assert layout.clearance(1.0, 7.0) == pytest.approx(0.58)

    def test_a_point_inside_a_slit_has_negative_clearance(self):
        assert world([plain_slit()]).clearance(10.0, 7.0) < 0.0

    def test_path_clearance_finds_the_tightest_point_between_samples(self):
        layout = world([plain_slit()])
        # Endpoints are clear, but the segment between them passes the slit tip.
        path = np.array([[10.0, 4.0], [10.0, 10.0]])
        assert layout.path_clearance(path) < 0.0

    def test_obstacle_points_lie_on_the_slit_boundary(self):
        layout = world([plain_slit()])
        points = layout.obstacle_points()
        assert len(points) > 10
        distance = np.array([plain_slit().signed_distance(x, y) for x, y in points])
        assert np.max(np.abs(distance)) < 1e-6

    def test_free_grid_matches_clearance(self):
        layout = world([plain_slit()])
        grid = layout.free_grid(0.25)
        gx, gy = layout.cell_centres(0.25)
        assert np.array_equal(grid, layout.clearance(gx, gy) > 0.0)


class TestCrossingMetrics:
    def test_the_rounded_end_is_read_where_the_path_crosses_the_centreline(self):
        layout = world([plain_slit()])
        around_the_right = np.array([[15.0, 4.0], [15.0, 7.0], [15.0, 10.0]])
        around_the_left = np.array([[5.0, 4.0], [5.0, 7.0], [5.0, 10.0]])
        assert rounded_ends(layout, around_the_right) == (1,)
        assert rounded_ends(layout, around_the_left) == (-1,)

    def test_a_path_that_never_crosses_gets_no_side(self):
        layout = world([plain_slit()])
        assert rounded_ends(layout, np.array([[5.0, 2.0], [15.0, 2.0]])) == (0,)
        assert np.isnan(crossing_offsets(layout, np.array([[5.0, 2.0], [15.0, 2.0]]))[0])

    def test_the_crossing_offset_is_a_fraction_of_half_length(self):
        layout = world([plain_slit()])          # half_length 4, centred at x=10
        crossing = np.array([[12.0, 4.0], [12.0, 10.0]])
        assert crossing_offsets(layout, crossing)[0] == pytest.approx(0.5)

    def test_the_crossing_offset_recovers_a_rotated_neck(self):
        crack = plain_slit(angle=np.radians(25.0), neck_centre=1.6,
                           neck_half_width=0.6)
        layout = world([crack])
        neck = crack.neck_position()
        normal = np.array((-np.sin(crack.angle), np.cos(crack.angle)))
        through = np.array([neck - 2.0 * normal, neck + 2.0 * normal])
        assert crossing_offsets(layout, through)[0] == pytest.approx(
            crack.neck_centre / crack.half_length, abs=1e-6)
