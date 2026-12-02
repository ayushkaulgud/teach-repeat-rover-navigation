"""Terrain a range sensor cannot see, and the orbital map that might flag it.

Every hazard in this study so far has been geometry, and geometry stops being
hidden once the sensor reaches past it. That is why a stored manoeuvre was
worth 10.9 m of driving at a 2 m horizon and only 1.3 m at 6 m: the rover
eventually sees the thing the human was telling it about. Taken seriously, the
finding is bounded by sensor technology rather than by anything about
demonstrations.

Soft ground is not like that. Loose regolith, a dust-filled hollow, a crust
that bears no load all return a clean flat surface to a range sensor at any
range, because the property that matters is not shape. Spirit ended its
mission on ground that looked drivable. So this module adds a hazard that no
horizon recovers, which is the only kind for which a stored manoeuvre can keep
its value permanently.

It also adds the thing that makes the comparison fair. If a human avoids a
trap because they saw it in an orbital image, and the planner is given only
its own sensor, then any win by the demonstration is the information and not
the judgment. ``OrbitalSurvey`` builds the same map the human looked at and
hands it to the planner, degraded the four ways a real one is:

    cell_m           ground sample distance. A trap that occupies less than
                     half an orbital cell is not represented at all.
    recall           the chance of flagging one orbital cell that is mostly
                     soft. NOT the fraction of soft ground that ends up
                     flagged: that is emergent from cell size against trap
                     size, and has to be measured off the finished map. At
                     1 m cells over patches of radius 0.5 to 1.3 m a recall of
                     0.80 delivers about 0.57 on the ground, because patch
                     edges fall in cells that are not mostly soft.
    false_positive   how much firm ground gets flagged as soft.
    offset_m         registration error between the orbital frame and the
                     rover's own. A map three metres out can be worse than no
                     map, which is the same failure that turns a detour into a
                     collision in the drift study.

The arms this supports are a ladder of terrain knowledge rather than a human
against a handicapped robot: no knowledge, imperfect orbital knowledge, and
perfect knowledge. What the ladder measures is how much of the first-to-last
gap an imperfect map actually closes, which is the question of when a human is
worth calling.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Optional

import numpy as np
from scipy import ndimage

from crevice_world import DEFAULT_RESOLUTION_M, Crevice, Layout

Array = np.ndarray


@dataclass(frozen=True)
class SoftGround:
    """A patch of ground that looks firm to a range sensor and is not.

    Deliberately NOT part of ``Layout.clearance``. The signed-distance field is
    what the sensor raycasts against and what the planner inflates, so putting
    soft ground in it would make the hazard visible and defeat the entire
    purpose. It is checked against the truth as the rover drives instead.
    """

    cx: float
    cy: float
    radius: float

    def contains(self, x: float, y: float) -> bool:
        return float(np.hypot(x - self.cx, y - self.cy)) <= self.radius


@dataclass(frozen=True)
class TerrainWorld:
    """A geometric layout plus soft ground the sensor cannot report."""

    layout: Layout
    soft: tuple[SoftGround, ...] = ()

    def trapped(self, x: float, y: float) -> bool:
        return any(patch.contains(x, y) for patch in self.soft)

    def soft_mask(self, resolution: float = DEFAULT_RESOLUTION_M) -> Array:
        """The truth, rasterised at the rover's own resolution."""
        xs, ys = self.layout.cell_centres(resolution)
        mask = np.zeros(xs.shape, bool)
        for patch in self.soft:
            mask |= (np.hypot(xs - patch.cx, ys - patch.cy) <= patch.radius)
        return mask

    def firm_route_exists(self, resolution: float = DEFAULT_RESOLUTION_M) -> bool:
        """Is there a route that avoids every trap, for a body of this size?

        Checked on the footprint-inflated grid, not on cell centres: a gap the
        rover cannot fit through is not a route, and a world whose only firm
        path is impassable would score every arm as a loss and measure nothing.
        """
        blocked = self.blocked_mask(resolution)
        passable = ~blocked
        start = self.layout.to_cell(self.layout.start, resolution)
        goal = self.layout.to_cell(self.layout.goal, resolution)
        if not passable[start] or not passable[goal]:
            return False
        labels, _ = ndimage.label(passable,
                                 ndimage.generate_binary_structure(2, 2))
        return bool(labels[start] == labels[goal] != 0)

    def blocked_mask(self, resolution: float = DEFAULT_RESOLUTION_M) -> Array:
        """Hard geometry and soft ground together, inflated by the footprint."""
        xs, ys = self.layout.cell_centres(resolution)
        rock = self.layout.clearance(xs, ys) <= 0.0
        inflation = int(np.ceil(self.layout.rover_radius / resolution))
        structure = ndimage.generate_binary_structure(2, 2)
        return ndimage.binary_dilation(rock | self.soft_mask(resolution),
                                       structure, iterations=inflation)


@dataclass(frozen=True)
class OrbitalSurvey:
    """An imperfect overhead hazard map, in the four ways real ones are."""

    cell_m: float = 1.0
    recall: float = 0.8
    false_positive: float = 0.05
    offset_m: tuple[float, float] = (0.0, 0.0)

    def flags(self, world: TerrainWorld, rng: np.random.Generator,
              resolution: float = DEFAULT_RESOLUTION_M) -> Array:
        """Flagged-as-soft cells, in the rover's frame, at its resolution.

        Built at the orbital resolution and then upsampled, so the resolution
        floor is a property of the map rather than something added afterwards:
        a trap covering less than half an orbital cell leaves no trace in it
        and cannot be recovered by any amount of downstream processing.
        """
        truth = world.soft_mask(resolution)
        rows, cols = truth.shape
        block = max(int(round(self.cell_m / resolution)), 1)

        # Coarsen by mean occupancy, then threshold at half a cell.
        pad_r = (-rows) % block
        pad_c = (-cols) % block
        padded = np.pad(truth.astype(float), ((0, pad_r), (0, pad_c)))
        coarse = padded.reshape(padded.shape[0] // block, block,
                                padded.shape[1] // block, block).mean(axis=(1, 3))
        truly_soft = coarse > 0.5

        detected = np.where(
            truly_soft,
            rng.random(truly_soft.shape) < self.recall,
            rng.random(truly_soft.shape) < self.false_positive)

        upsampled = np.repeat(np.repeat(detected, block, axis=0), block, axis=1)
        upsampled = upsampled[:rows, :cols]

        shift = (int(round(self.offset_m[1] / resolution)),
                 int(round(self.offset_m[0] / resolution)))
        if shift != (0, 0):
            upsampled = np.roll(upsampled, shift, axis=(0, 1))
            # A rolled map wraps, which would invent hazards on the far edge.
            if shift[0] > 0:
                upsampled[:shift[0], :] = False
            elif shift[0] < 0:
                upsampled[shift[0]:, :] = False
            if shift[1] > 0:
                upsampled[:, :shift[1]] = False
            elif shift[1] < 0:
                upsampled[:, shift[1]:] = False
        return upsampled

    def describe(self) -> str:
        return (f"{self.cell_m:g} m/cell, recall {self.recall:.2f}, "
                f"fp {self.false_positive:.2f}, "
                f"offset {np.hypot(*self.offset_m):.1f} m")


def prior_cost(flags: Array, resolution: float = DEFAULT_RESOLUTION_M,
               *, weight: float = 6.0, falloff_m: float = 0.6) -> Array:
    """Flagged ground as an additive cost, highest inside and fading outside.

    A step function at the flag boundary makes A* hug the edge of a suspected
    trap, which is the opposite of what a standoff is for. The exponential
    falloff keeps a margin without making the surrounding area impassable.
    """
    if not flags.any():
        return np.zeros(flags.shape, float)
    distance = ndimage.distance_transform_edt(~flags) * resolution
    return weight * np.exp(-distance / max(falloff_m, 1e-6))


def keepout(flags: Array, layout: Layout,
            resolution: float = DEFAULT_RESOLUTION_M) -> Array:
    """Flagged ground as hard no-go, inflated by the rover footprint."""
    inflation = int(np.ceil(layout.rover_radius / resolution))
    return ndimage.binary_dilation(
        flags, ndimage.generate_binary_structure(2, 2), iterations=inflation)


def open_terrain(rng: np.random.Generator, *, patches: int = 7,
                 radius_m: tuple[float, float] = (0.5, 1.3),
                 rocks: int = 4, width: float = 20.0, height: float = 14.0,
                 attempts: int = 200) -> Optional[TerrainWorld]:
    """Ground strewn with invisible traps AND rock the sensor can see.

    The rock is not decoration and was not in the first version of this, which
    was a mistake worth recording. With no hard geometry anywhere, a longer
    sensor has nothing to discover: the believed grid fills in with free space,
    ``unknown_is_free`` already treated it as free, and the drive comes out
    byte-identical at 3, 4 and 6 m. A horizon sweep on such a world reports
    that sensing does not help, which is true and vacuous, because there was
    nothing there to sense.

    With rock present the sweep means something. Sensing range genuinely helps
    the rover route around geometry, and genuinely cannot help it avoid soft
    ground at any range, so the contrast between the two is measurable in one
    world instead of asserted.

    A firm route avoiding every trap is guaranteed to exist, so no trial is
    unwinnable.
    """
    start = np.array((rng.uniform(2.0, width - 2.0), 1.2))
    goal = np.array((rng.uniform(2.0, width - 2.0), height - 1.2))

    for _ in range(attempts):
        stone = []
        for _ in range(rocks):
            centre = np.array((rng.uniform(3.0, width - 3.0),
                               rng.uniform(3.5, height - 3.5)))
            if min(np.linalg.norm(centre - start),
                   np.linalg.norm(centre - goal)) < 2.5:
                continue
            stone.append(Crevice(float(centre[0]), float(centre[1]),
                                 float(rng.uniform(1.2, 2.8)),
                                 float(rng.uniform(0.25, 0.5)),
                                 float(rng.uniform(0.0, np.pi))))
        base = Layout(tuple(stone), start, np.pi / 2, goal, width, height)
        if base.clearance(*start) <= 0.0 or base.clearance(*goal) <= 0.0:
            continue

        soft = []
        for _ in range(patches):
            radius = rng.uniform(*radius_m)
            centre = np.array((rng.uniform(radius, width - radius),
                               rng.uniform(3.0, height - 3.0)))
            # A trap on the start or the goal makes the trial unwinnable
            # rather than hard. One buried inside rock is invisible to every
            # arm equally and measures nothing.
            if min(np.linalg.norm(centre - start),
                   np.linalg.norm(centre - goal)) < radius + 1.2:
                continue
            if base.clearance(float(centre[0]), float(centre[1])) <= 0.0:
                continue
            soft.append(SoftGround(float(centre[0]), float(centre[1]),
                                   float(radius)))

        world = TerrainWorld(base, tuple(soft))
        if (len(world.soft) >= max(patches - 3, 1)
                and len(stone) >= max(rocks - 2, 1)
                and world.firm_route_exists()):
            return world
    return None
