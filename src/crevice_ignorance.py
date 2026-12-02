"""Knowing that you cannot tell, which is observable even when the answer is not.

Predicting which opening is viable is information-blocked at short range: on
paired worlds the belief is bit-identical and no function of it can separate
them. Predicting *whether the question is answerable from here* is a different
problem and is not blocked, because "two ways on, nothing known beyond either,
and enough unseen space behind each to hide something that ends the mission"
is a property of the belief itself.

That distinction is the whole reason a rover can know to ask for help without
knowing what it would be told.

``ambiguity`` reads only the believed occupancy grid. It never consults the
layout, the truth, or anything the sensor did not put there. Everything it
returns is something an onboard planner could compute for itself.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import BLOCKED, FREE, OCCLUDED, UNKNOWN
from crevice_world import DEFAULT_RESOLUTION_M as RES

Array = np.ndarray
NEIGHBOURS = ndimage.generate_binary_structure(2, 2)


@dataclass(frozen=True)
class Ambiguity:
    """What the rover can say about its own ignorance at one moment."""

    ambiguous: bool
    ways_on: int                  # frontier groups that could lead onward
    hidden_area_m2: tuple[float, ...]   # unseen space behind each, descending
    goal_known_reachable: bool
    reason: str

    @property
    def worst_hidden_m2(self) -> float:
        return self.hidden_area_m2[0] if self.hidden_area_m2 else 0.0


def ambiguity(grid: Array, goal_cell: tuple[int, int], *,
              resolution: float = RES, rover_radius: float = 0.42,
              min_hidden_m2: float = 2.0, min_ways: int = 2) -> Ambiguity:
    """Is the rover at a branch it cannot resolve from what it has sensed?

    ``min_hidden_m2`` is the size of unseen region worth worrying about: a
    pocket smaller than the rover plus a margin cannot hide a trap that matters.
    Set from the footprint rather than tuned, so the detector is not fitted to
    the worlds it is tested on.
    """
    free = grid == FREE
    solid = np.isin(grid, (BLOCKED, OCCLUDED))
    unknown = grid == UNKNOWN

    inflation = int(np.ceil(rover_radius / resolution))
    blocked = ndimage.binary_dilation(solid, NEIGHBOURS, iterations=inflation)

    # Can the goal already be reached without entering unseen ground? If so
    # there is nothing to be uncertain about and no reason to ask anyone.
    known_ok = free & ~blocked
    labels, _ = ndimage.label(known_ok, NEIGHBOURS)
    goal_reachable = bool(labels[goal_cell] != 0 and (labels == labels[goal_cell]).any())

    # Ways on: groups of reachable free ground that touch unseen ground.
    touches_unknown = ndimage.binary_dilation(unknown, NEIGHBOURS) & known_ok
    groups, n_groups = ndimage.label(touches_unknown, NEIGHBOURS)

    # Unseen ground behind each way on, so a branch that leads somewhere small
    # is not treated like one that leads somewhere that could swallow a rover.
    hidden_labels, n_hidden = ndimage.label(unknown & ~blocked, NEIGHBOURS)
    cell_area = resolution * resolution
    behind: list[float] = []
    for group in range(1, n_groups + 1):
        edge = ndimage.binary_dilation(groups == group, NEIGHBOURS)
        touched = set(np.unique(hidden_labels[edge])) - {0}
        area = sum(float((hidden_labels == h).sum()) * cell_area for h in touched)
        if area >= min_hidden_m2:
            behind.append(area)
    behind.sort(reverse=True)

    ways = len(behind)
    if goal_reachable:
        return Ambiguity(False, ways, tuple(behind), True,
                         "the goal is already reachable through sensed ground")
    if ways < min_ways:
        return Ambiguity(False, ways, tuple(behind), False,
                         f"only {ways} way on, so there is nothing to choose")
    return Ambiguity(True, ways, tuple(behind), False,
                     f"{ways} ways on, none sensed through, "
                     f"largest unseen region {behind[0]:.1f} m2")


def mouth_poses(grid: Array, position: Array, goal: Array, *,
                resolution: float = RES, rover_radius: float = 0.42,
                standoff_m: float = 0.75) -> list[np.ndarray]:
    """Where to stand to look at each way on, nearest first.

    Picked off the belief alone: the reachable free cell in each frontier group
    that sits closest to the goal, pulled back toward the rover so the pose is
    a place to look from rather than a place already committed to.
    """
    free = grid == FREE
    solid = np.isin(grid, (BLOCKED, OCCLUDED))
    inflation = int(np.ceil(rover_radius / resolution))
    blocked = ndimage.binary_dilation(solid, NEIGHBOURS, iterations=inflation)
    known_ok = free & ~blocked
    touches = ndimage.binary_dilation(grid == UNKNOWN, NEIGHBOURS) & known_ok
    groups, n_groups = ndimage.label(touches, NEIGHBOURS)

    poses: list[tuple[float, np.ndarray]] = []
    for group in range(1, n_groups + 1):
        cells = np.argwhere(groups == group)
        if not len(cells):
            continue
        world = (cells[:, ::-1] + 0.5) * resolution
        pick = world[int(np.argmin(np.linalg.norm(world - goal, axis=1)))]
        back = pick - position
        norm = float(np.linalg.norm(back))
        if norm > 1e-6:
            pick = pick - back / norm * standoff_m
        poses.append((float(np.linalg.norm(pick - position)), pick))
    poses.sort(key=lambda item: item[0])
    return [pose for _, pose in poses]
