"""The 2-D crevice world the recorder draws and the planners drive.

A layout is a handful of rotated rectangular slits in a bounded plane, plus a
start pose and a goal.  ``tools/crevice_recorder.html`` writes exactly this
structure into every exported demonstration, so the geometry a human saw while
dragging and the geometry a planner is scored against are the same object.

The rover is a disk.  Clearance is the signed distance from its centre to the
nearest obstacle surface minus its radius, which makes collision a single
comparison against zero and gives every planner the same notion of safety.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Sequence

import numpy as np

Array = np.ndarray

DEFAULT_ROVER_RADIUS_M = 0.42
DEFAULT_RESOLUTION_M = 0.10


@dataclass(frozen=True)
class Crevice:
    """A rotated rectangular slit, optionally with one crossable neck.

    ``neck_centre`` is the neck's position along the slit's own long axis, in
    metres from the slit centre, and ``neck_half_width`` is half its extent
    along that axis.  A slit that spans wall to wall with a single neck cannot
    be walked around, which is what makes a stored manoeuvre necessary rather
    than merely convenient: a straight slit with free ends is convex, and a
    planner can always round a convex obstacle.
    """

    cx: float
    cy: float
    half_length: float
    half_width: float
    angle: float
    neck_centre: Optional[float] = None
    neck_half_width: float = 0.0

    @classmethod
    def from_dict(cls, raw: dict) -> "Crevice":
        neck = raw.get("neck_centre", raw.get("gap_centre"))
        return cls(
            cx=float(raw["cx"]),
            cy=float(raw["cy"]),
            half_length=float(raw["half_length"]),
            half_width=float(raw["half_width"]),
            angle=float(raw["angle"]),
            neck_centre=None if neck is None else float(neck),
            neck_half_width=float(raw.get("neck_half_width",
                                          raw.get("gap_half_width", 0.0))),
            extra_necks=tuple((float(c), float(w))
                              for c, w in raw.get("extra_necks", ())),
        )

    extra_necks: tuple[tuple[float, float], ...] = ()
    """Further (centre, half-width) necks beyond the first.

    A crack with one neck poses no question: there is exactly one way through
    and a planner that can see finds it, so a stored manoeuvre has nothing to
    contribute. Measured on the single-neck demonstrations, guiding the planner
    changed neither its success rate nor where it crossed, to three decimals.
    A second neck is what creates a choice, and a choice is the only thing a
    demonstration can carry that sensing cannot supply.
    """

    @property
    def necks(self) -> tuple[tuple[float, float], ...]:
        first = (() if self.neck_centre is None or self.neck_half_width <= 0.0
                 else ((float(self.neck_centre), self.neck_half_width),))
        return first + tuple(self.extra_necks)

    @property
    def has_neck(self) -> bool:
        return bool(self.necks)

    def neck_position(self) -> Optional[Array]:
        """World position of the neck's centre, if the slit has one."""
        if not self.has_neck:
            return None
        ca, sa = np.cos(self.angle), np.sin(self.angle)
        return (np.array((self.cx, self.cy))
                + float(self.neck_centre) * np.array((ca, sa)))

    def to_local(self, x: Array, y: Array) -> tuple[Array, Array]:
        """Map world points into the slit's own frame (long axis along +x)."""
        ca, sa = np.cos(-self.angle), np.sin(-self.angle)
        dx, dy = np.asarray(x, float) - self.cx, np.asarray(y, float) - self.cy
        return dx * ca - dy * sa, dx * sa + dy * ca

    @staticmethod
    def _box(ex: Array, ey: Array) -> Array:
        return (np.hypot(np.maximum(ex, 0.0), np.maximum(ey, 0.0))
                + np.minimum(np.maximum(ex, ey), 0.0))

    def spans(self) -> tuple[tuple[float, float], ...]:
        """The slit's solid extents along its own long axis.

        A plain slit is one interval.  A necked crack is two, which is how the
        neck is modelled: as the absence of obstacle between two rectangles
        rather than as a notch subtracted from one.  Subtraction makes the
        signed distance inexact at the reflex corner where the cut meets the
        slit face, and a planner that routes through that corner then reports a
        clearance it does not have.  Two rectangles are exact everywhere.
        """
        if not self.has_neck:
            return ((-self.half_length, self.half_length),)
        gaps = sorted((centre - half, centre + half) for centre, half in self.necks)
        pieces: list[tuple[float, float]] = []
        cursor = -self.half_length
        for lo, hi in gaps:
            if lo > cursor:
                pieces.append((cursor, min(lo, self.half_length)))
            cursor = max(cursor, hi)
        if cursor < self.half_length:
            pieces.append((cursor, self.half_length))
        pieces = [(lo, hi) for lo, hi in pieces if hi > lo]
        return tuple(pieces)

    def signed_distance(self, x: Array, y: Array) -> Array:
        """Signed distance to the slit boundary; negative inside the slit."""
        lx, ly = self.to_local(x, y)
        ey = np.abs(ly) - self.half_width
        distances = [
            self._box(np.abs(lx - 0.5 * (lo + hi)) - 0.5 * (hi - lo), ey)
            for lo, hi in self.spans()
        ]
        if not distances:
            return np.full_like(lx, np.inf)
        return distances[0] if len(distances) == 1 else np.minimum.reduce(distances)

    def ends(self) -> tuple[Array, Array]:
        """World positions of the two slit ends, negative-x end first."""
        ca, sa = np.cos(self.angle), np.sin(self.angle)
        axis = np.array((ca, sa))
        centre = np.array((self.cx, self.cy))
        return centre - self.half_length * axis, centre + self.half_length * axis


@dataclass(frozen=True)
class Layout:
    crevices: tuple[Crevice, ...]
    start: Array            # (x, y)
    start_heading: float    # radians
    goal: Array             # (x, y)
    width: float
    height: float
    rover_radius: float = DEFAULT_ROVER_RADIUS_M

    @classmethod
    def from_dict(cls, raw: dict, *,
                  rover_radius: float = DEFAULT_ROVER_RADIUS_M) -> "Layout":
        start = raw["start"]
        goal = raw["goal"]
        heading = start.get("heading_rad")
        if heading is None:
            heading = np.radians(float(start.get("heading_deg", 90.0)))
        return cls(
            crevices=tuple(Crevice.from_dict(c) for c in raw["crevices"]),
            start=np.array((float(start["x"]), float(start["y"]))),
            start_heading=float(heading),
            goal=np.array((float(goal["x"]), float(goal["y"]))),
            width=float(raw.get("world", {}).get("width", 20.0)),
            height=float(raw.get("world", {}).get("height", 14.0)),
            rover_radius=float(rover_radius),
        )

    def replace_start(self, x: float, y: float, heading: float) -> "Layout":
        return Layout(self.crevices, np.array((x, y)), float(heading), self.goal,
                      self.width, self.height, self.rover_radius)

    # -- geometry ---------------------------------------------------------

    def obstacle_distance(self, x: Array, y: Array) -> Array:
        """Signed distance to the nearest obstacle surface, walls included."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        wall = np.minimum.reduce([x, y, self.width - x, self.height - y])
        if not self.crevices:
            return wall
        slits = np.min([c.signed_distance(x, y) for c in self.crevices], axis=0)
        return np.minimum(wall, slits)

    def clearance(self, x: Array, y: Array) -> Array:
        """Distance from the rover's hull to the nearest obstacle."""
        return self.obstacle_distance(x, y) - self.rover_radius

    def is_free(self, x: Array, y: Array) -> Array:
        return self.clearance(x, y) > 0.0

    def path_clearance(self, path: Array, *, resolution: float = 0.02) -> float:
        """Minimum hull clearance along a polyline, sampled by arc length."""
        path = np.asarray(path, float)
        if len(path) < 2:
            return float(self.clearance(path[0, 0], path[0, 1]))
        segment = np.linalg.norm(np.diff(path, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(segment)]
        if arc[-1] < 1e-9:
            return float(self.clearance(path[0, 0], path[0, 1]))
        query = np.arange(0.0, arc[-1], resolution)
        query = np.r_[query, arc[-1]]
        xs = np.interp(query, arc, path[:, 0])
        ys = np.interp(query, arc, path[:, 1])
        return float(np.min(self.clearance(xs, ys)))

    # -- grids ------------------------------------------------------------

    def grid_shape(self, resolution: float) -> tuple[int, int]:
        return (int(round(self.height / resolution)),
                int(round(self.width / resolution)))

    def cell_centres(self, resolution: float) -> tuple[Array, Array]:
        rows, cols = self.grid_shape(resolution)
        xs = (np.arange(cols) + 0.5) * resolution
        ys = (np.arange(rows) + 0.5) * resolution
        return np.meshgrid(xs, ys)

    def free_grid(self, resolution: float = DEFAULT_RESOLUTION_M) -> Array:
        """Boolean grid of cells whose centre the rover hull can occupy."""
        gx, gy = self.cell_centres(resolution)
        return self.clearance(gx, gy) > 0.0

    def to_cell(self, point: Sequence[float], resolution: float) -> tuple[int, int]:
        rows, cols = self.grid_shape(resolution)
        col = int(np.clip(point[0] / resolution, 0, cols - 1))
        row = int(np.clip(point[1] / resolution, 0, rows - 1))
        return row, col

    def to_point(self, cell: Sequence[int], resolution: float) -> Array:
        return np.array(((cell[1] + 0.5) * resolution, (cell[0] + 0.5) * resolution))

    # -- obstacle point cloud for DMP coupling ----------------------------

    def obstacle_points(self, *, spacing: float = 0.25,
                        include_walls: bool = False) -> Array:
        """Sample the slit boundaries, which is what a planar scan would see."""
        points: list[Array] = []
        for c in self.crevices:
            n_short = max(int(round(2 * c.half_width / spacing)) + 1, 2)
            v = np.linspace(-c.half_width, c.half_width, n_short)
            ca, sa = np.cos(c.angle), np.sin(c.angle)
            rot = np.array(((ca, -sa), (sa, ca)))
            for left, right in c.spans():
                u = np.linspace(left, right, max(int(np.ceil((right - left) / spacing)) + 1, 2))
                local = np.vstack([
                    np.column_stack((u, np.full_like(u, -c.half_width))),
                    np.column_stack((u, np.full_like(u, c.half_width))),
                    np.column_stack((np.full_like(v, left), v)),
                    np.column_stack((np.full_like(v, right), v)),
                ])
                points.append(local @ rot.T + np.array((c.cx, c.cy)))
        if include_walls:
            for axis, extent, other in ((0, self.width, self.height),
                                        (1, self.height, self.width)):
                t = np.arange(0.0, other + spacing, spacing)
                for value in (0.0, extent):
                    column = np.full_like(t, value)
                    points.append(np.column_stack((column, t)) if axis == 0
                                  else np.column_stack((t, column)))
        if not points:
            return np.zeros((0, 2))
        return np.unique(np.round(np.vstack(points), 6), axis=0)


@dataclass(frozen=True)
class Demonstration:
    index: int
    layout: Layout
    path: Array             # (n, 2) in metres
    times: Array            # (n,) in seconds
    recorded_sides: tuple[int, ...]

    @property
    def length_m(self) -> float:
        return float(np.sum(np.linalg.norm(np.diff(self.path, axis=0), axis=1)))

    @property
    def n_crevices(self) -> int:
        return len(self.layout.crevices)


def crossing_offsets(layout: Layout, path: Array) -> tuple[float, ...]:
    """Where along each slit the path crossed it, as a fraction of half-length.

    Measured in the slit's own frame, so -1 is its negative-x end, +1 its
    positive-x end and 0 its centre.  This is the quantity a stored manoeuvre
    has to reproduce on a slit of different length and angle: a necked crack
    has exactly one place it can be crossed, and the demonstration is what says
    where that place is relative to the crack itself.  NaN means the path never
    crossed that slit's centreline.
    """
    path = np.asarray(path, float)
    offsets: list[float] = []
    for c in layout.crevices:
        lx, ly = c.to_local(path[:, 0], path[:, 1])
        crossings = np.flatnonzero(np.diff(np.sign(ly)) != 0)
        if not len(crossings):
            offsets.append(float("nan"))
            continue
        k = int(crossings[0])
        denominator = abs(ly[k]) + abs(ly[k + 1])
        f = abs(ly[k]) / denominator if denominator > 1e-12 else 0.5
        offsets.append(float((lx[k] + f * (lx[k + 1] - lx[k])) / max(c.half_length, 1e-9)))
    return tuple(offsets)


def rounded_ends(layout: Layout, path: Array) -> tuple[int, ...]:
    """Which end of each slit the path rounded: -1 negative-x end, +1 positive.

    The slit's own long axis is the only frame in which "which way round" is a
    well-posed question.  A path that never crosses a slit's centreline gets 0,
    because it passed the slit without committing to a side.
    """
    path = np.asarray(path, float)
    sides: list[int] = []
    for c in layout.crevices:
        lx, ly = c.to_local(path[:, 0], path[:, 1])
        crossings = np.flatnonzero(np.diff(np.sign(ly)) != 0)
        if not len(crossings):
            sides.append(0)
            continue
        k = int(crossings[0])
        denominator = abs(ly[k]) + abs(ly[k + 1])
        f = abs(ly[k]) / denominator if denominator > 1e-12 else 0.5
        crossing_x = lx[k] + f * (lx[k + 1] - lx[k])
        sides.append(1 if crossing_x > 0.0 else -1)
    return tuple(sides)


def load_demonstrations(path: str | Path, *,
                        rover_radius: float = DEFAULT_ROVER_RADIUS_M
                        ) -> list[Demonstration]:
    raw = json.loads(Path(path).read_text())
    demos: list[Demonstration] = []
    for index, entry in enumerate(raw["demos"], start=1):
        layout = Layout.from_dict(entry["layout"], rover_radius=rover_radius)
        points = np.array([[p["x"], p["y"]] for p in entry["points"]], float)
        times = np.array([p["t"] for p in entry["points"]], float)
        if len(times) and times[0] > 1.0:  # recorder may log milliseconds
            times = (times - times[0]) / 1000.0
        demos.append(Demonstration(
            index=index,
            layout=layout,
            path=points,
            times=times,
            recorded_sides=tuple(int(s) for s in entry.get("sides", ())),
        ))
    return demos


def layout_signature(layout: Layout) -> tuple:
    """Identity of a layout's obstacle field, ignoring start pose and goal."""
    return tuple(sorted(
        (round(c.cx, 3), round(c.cy, 3), round(c.half_length, 3),
         round(c.half_width, 3), round(c.angle, 4))
        for c in layout.crevices
    ))


def group_by_layout(demos: Iterable[Demonstration]) -> dict[tuple, list[Demonstration]]:
    groups: dict[tuple, list[Demonstration]] = {}
    for demo in demos:
        groups.setdefault(layout_signature(demo.layout), []).append(demo)
    return groups
