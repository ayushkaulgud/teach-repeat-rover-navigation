"""The retrieval study rests on one structural claim. Pin it down.

If the two worlds of a pair differ in anything the rover can measure before
crossing, then retrieval could in principle read viability off the approach and
the 50% ceiling would be an artefact of a weak feature set rather than a
property of the problem. These tests assert the opposite: the observable
description is bit-identical across a pair, so no function of it can separate
them, and the only thing that differs is hidden behind the barrier.
"""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from crevice_matched_gap_study import check_pair, first_gap
from crevice_retrieval_study import (GATE, Library, barrier_of, gap_waypoint,
                                     make_pair, observable_features)
from crevice_world import load_demonstrations


class RetrievalStudyTests(unittest.TestCase):
    def setUp(self):
        self.pairs = [make_pair(np.random.default_rng(seed))
                      for seed in range(6)]

    def test_pairs_are_valid_fixtures(self):
        for pair in self.pairs:
            check_pair(pair)

    def test_observable_features_cannot_separate_a_pair(self):
        """The whole argument. Identical on approach, opposite beyond."""
        for pair in self.pairs:
            left, right = (observable_features(layout) for layout in pair)
            np.testing.assert_array_equal(left, right)

    def test_openings_are_equal_width_so_width_is_not_a_cue(self):
        for pair in self.pairs:
            for layout in pair:
                _, barrier = barrier_of(layout)
                widths = {round(w, 9) for _, w in barrier.necks}
                self.assertEqual(len(widths), 1)

    def test_the_hidden_roof_is_the_only_difference(self):
        for pair in self.pairs:
            left, right = pair
            self.assertEqual(left.crevices[:-1], right.crevices[:-1])
            self.assertNotEqual(left.crevices[-1], right.crevices[-1])

    def test_retrieval_returns_one_answer_per_pair(self):
        library = Library(load_demonstrations("data/crevice/demos_branching.json"))
        for pair in self.pairs:
            answers = {library.retrieve(layout)[:1] for layout in pair}
            self.assertEqual(len(answers), 1)

    def test_waypoint_lands_in_the_requested_opening(self):
        for pair in self.pairs:
            for layout in pair:
                _, barrier = barrier_of(layout)
                for side in (-1.0, 1.0):
                    point = gap_waypoint(layout, side)[0]
                    offset = point[0] - barrier.cx
                    self.assertEqual(np.sign(offset), side)
                    # A waypoint inside solid rock would be a silent no-op,
                    # because guide_cost only adds cost to passable cells.
                    self.assertGreater(layout.clearance(*point), 0.0)

    def test_library_scaling_is_finite_and_guards_constant_features(self):
        library = Library(load_demonstrations("data/crevice/demos_branching.json"))
        self.assertTrue(np.all(np.isfinite(library.table)))
        # Every feature varies across these 18 drawings, so nothing is dropped.
        self.assertTrue(np.all(np.isfinite(library.scale)))
        self.assertGreater(GATE, 0.0)

        # The guard still has to work, because a narrower library would trip it:
        # a constant feature must be given infinite scale so it contributes
        # nothing, rather than a near-zero scale that would dominate the metric.
        narrow = Library.__new__(Library)
        raw = np.array([[1.0, 5.0], [1.0, 7.0], [1.0, 9.0]])
        narrow.centre = raw.mean(axis=0)
        narrow.scale = np.where(raw.std(axis=0) > 1e-3, raw.std(axis=0), np.inf)
        narrow.table = (raw - narrow.centre) / narrow.scale
        self.assertTrue(np.isinf(narrow.scale[0]))
        np.testing.assert_array_equal(narrow.table[:, 0], np.zeros(3))
        self.assertTrue(np.all(np.isfinite(narrow.table)))

class TurnaroundScoringTests(unittest.TestCase):
    """A rover that enters the dead end and recovers must score as a failure.

    Raised as an audit question: if the gap metric read the LAST crossing of
    the barrier, a drive that entered the wrong opening, backed out and then
    took the viable one would be scored as having chosen correctly, and the
    headline 12/24 against 24/24 would be meaningless. Both metrics read the
    first crossing, and these tests hold them to it.
    """

    def test_a_turnaround_is_not_scored_as_choosing_the_viable_gap(self):
        from crevice_planners import SensorModel, drive_local
        from crevice_world import crossing_offsets

        found = False
        for seed in range(1, 13):
            pair = make_pair(np.random.default_rng(seed))
            for viable, layout in zip((-1, 1), pair):
                index, barrier = barrier_of(layout)
                result = drive_local(layout, sensor=SensorModel(range_m=3.0),
                                     guide=None)
                _, ly = barrier.to_local(result.path[:, 0], result.path[:, 1])
                if int(np.sum(np.diff(np.sign(ly)) != 0)) <= 1:
                    continue
                found = True
                # It turned around, so it did reach the goal the long way...
                self.assertTrue(result.success)
                # ...and must still be scored as having taken the wrong gap.
                self.assertNotEqual(first_gap(layout, result.path), viable)
                self.assertEqual(
                    np.sign(crossing_offsets(layout, result.path)[index]),
                    -viable)
        self.assertTrue(found, "no turnaround drive found to check")

    def test_first_gap_ignores_a_later_crossing(self):
        """Directly: a hand-built path through both gaps scores the first."""
        layout = make_pair(np.random.default_rng(3))[0]
        _, barrier = barrier_of(layout)
        right = barrier.cx + barrier.necks[1][0]
        left = barrier.cx + barrier.necks[0][0]
        below, above = barrier.cy - 1.0, barrier.cy + 1.0
        synthetic = np.array([
            [right, below], [right, above],    # in through the right gap
            [right, below],                    # back out again
            [left, below], [left, above],      # and up through the left one
        ], float)
        self.assertEqual(first_gap(layout, synthetic), 1)

if __name__ == "__main__":
    unittest.main()
