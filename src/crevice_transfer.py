"""Five ways to re-use a human crevice manoeuvre on a layout nobody demonstrated.

The question is not whether a path can be found.  A global planner with the
whole map finds one, and `crevice_autonomy_probe.py` measures where a local
planner cannot.  The question is whether a stored human manoeuvre still works
when the start pose moved and the hazard is similar rather than identical, and
what representation it has to be stored in for that to hold.

The five:

1. ``raw_waypoints``        Replay the demonstrated coordinates as recorded.
2. ``anchored_waypoints``   Rigidly place the demonstration at the new start
                            pose, then replay.  This is visual teach-and-repeat
                            with a perfect map prior.
3. ``local_astar``          Plan locally from what the sensor has seen.  The
                            control that answers "did we need the human at all".
4. ``dmp_start_goal``       One DMP in the start-to-goal frame, with the
                            Hoffmann velocity-dependent obstacle coupling.
5. ``dmp_obstacle_frame``   One DMP per crevice, each fitted in that crevice's
                            own frame and scaled by its half-length, chained
                            through subgoals carried over from the demonstration.

Method 5 exists because the Hoffmann coupling is symmetric in the obstacle's
normal: it pushes away from a slit but holds no opinion about which end to round.
The human's choice of end is not symmetric.  Whether that choice survives the
transfer is the metric that separates a representation that captured intent from
one that merely avoided a collision.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Sequence

import numpy as np

from crevice_planners import SensorModel, drive_local, plan_global
from crevice_world import (DEFAULT_RESOLUTION_M, Crevice, Demonstration, Layout,
                           rounded_ends)
from dmp import DiscreteDMP2D, DMPParameters, HoffmannObstacleCoupling

Array = np.ndarray

METHODS = (
    # Nothing stored.
    "local_astar",
    # Stored and replayed blind, which is what the first version of this study
    # measured and is not what any teach-and-repeat system does.
    "raw_waypoints", "anchored_waypoints",
    "dmp_hoffmann", "dmp_start_goal", "dmp_crevice_frame",
    # Stored and used to bias a planner that can still see.
    "guided_waypoints", "guided_start_goal", "guided_crevice_frame",
)

# The coupling term is a separate arm rather than a fixed part of the DMP
# methods, because on a necked crack it is not a refinement, it is the whole
# outcome. Measured on the layouts the demonstrations were drawn on, where a
# DMP should reproduce its own demonstration almost exactly: without coupling
# the generated path stays within 0.10 to 0.26 m of the human's and drives
# cleanly, and with coupling it leaves by 2.6 to 4.5 m and ends inside the
# crack. Hoffmann steering turns away from whatever it approaches, which is
# what going around an obstacle requires and the opposite of what threading a
# gap requires. Holding it fixed inside every DMP arm would have reported that
# as a failure of the DMP.


# ---------------------------------------------------------------------------
# Crevice-frame segmentation
# ---------------------------------------------------------------------------

def _crossing_indices(crevice: Crevice, path: Array) -> list[int]:
    lx, ly = crevice.to_local(path[:, 0], path[:, 1])
    del lx
    return [int(k) for k in np.flatnonzero(np.diff(np.sign(ly)) != 0)]


def order_crevices(layout: Layout, path: Array) -> list[int]:
    """Crevices in the order the demonstrated path crossed their centrelines.

    A crevice the path never crossed is appended at the end, ordered by how
    close the path came, so that chaining still has a defined sequence.
    """
    path = np.asarray(path, float)
    crossed: list[tuple[int, int]] = []
    skipped: list[tuple[float, int]] = []
    for index, crevice in enumerate(layout.crevices):
        crossings = _crossing_indices(crevice, path)
        if crossings:
            crossed.append((crossings[0], index))
        else:
            distance = float(np.min(crevice.signed_distance(path[:, 0], path[:, 1])))
            skipped.append((distance, index))
    return [i for _, i in sorted(crossed)] + [i for _, i in sorted(skipped)]


def segment_at_crossings(layout: Layout, path: Array,
                         order: Sequence[int]) -> list[Array]:
    """Split a path into one segment per crevice, cut midway between crossings."""
    path = np.asarray(path, float)
    cuts: list[int] = []
    previous = 0
    for index in order[:-1]:
        crossings = _crossing_indices(layout.crevices[index], path)
        here = crossings[0] if crossings else previous
        nxt_order = order[order.index(index) + 1]
        nxt_crossings = _crossing_indices(layout.crevices[nxt_order], path)
        nxt = nxt_crossings[0] if nxt_crossings else len(path) - 1
        cuts.append(int(np.clip((here + nxt) // 2, previous + 2, len(path) - 3)))
        previous = cuts[-1]
    bounds = [0, *cuts, len(path) - 1]
    return [path[bounds[i]:bounds[i + 1] + 1] for i in range(len(bounds) - 1)]


def _crevice_frame(crevice: Crevice) -> tuple[Array, Array, float]:
    """Origin, rotation (local->world) and scale of a crevice's own frame."""
    ca, sa = np.cos(crevice.angle), np.sin(crevice.angle)
    rotation = np.array(((ca, -sa), (sa, ca)))
    return np.array((crevice.cx, crevice.cy)), rotation, max(crevice.half_length, 1e-6)


def to_crevice_frame(crevice: Crevice, points: Array) -> Array:
    origin, rotation, scale = _crevice_frame(crevice)
    return (np.asarray(points, float) - origin) @ rotation / scale


def from_crevice_frame(crevice: Crevice, points: Array) -> Array:
    origin, rotation, scale = _crevice_frame(crevice)
    return np.asarray(points, float) * scale @ rotation.T + origin


# ---------------------------------------------------------------------------
# Stored manoeuvres
# ---------------------------------------------------------------------------

@dataclass
class StartGoalManoeuvre:
    """A single DMP fitted in the demonstration's start-to-goal frame."""

    dmp: DiscreteDMP2D
    demo_index: int

    @classmethod
    def learn(cls, demo: Demonstration,
              parameters: DMPParameters = DMPParameters()) -> "StartGoalManoeuvre":
        return cls(DiscreteDMP2D.fit(demo.path, parameters), demo.index)

    def reference(self, layout: Layout, *, samples: int = 1001,
                  coupling: bool = True) -> Array:
        obstacles = layout.obstacle_points()
        steering = (HoffmannObstacleCoupling(
            obstacles, body_radius=layout.rover_radius, influence_distance=1.8)
            if coupling and len(obstacles) else None)
        return self.dmp.rollout(layout.start, layout.goal, samples=samples,
                                coupling=steering)


@dataclass
class ObstacleFrameManoeuvre:
    """One DMP per crevice, each in that crevice's own length-normalised frame.

    Each segment also stores where it ended in the *next* crevice's frame, so a
    new layout's subgoals are carried over as relative placements rather than as
    absolute coordinates.
    """

    dmps: list[DiscreteDMP2D]
    exit_points: list[Array]          # segment end in the next crevice's frame
    final_offset: Array               # last segment end relative to the goal
    demo_index: int
    n_crevices: int

    @classmethod
    def learn(cls, demo: Demonstration,
              parameters: DMPParameters = DMPParameters()) -> "ObstacleFrameManoeuvre":
        layout = demo.layout
        order = order_crevices(layout, demo.path)
        segments = segment_at_crossings(layout, demo.path, order)
        dmps: list[DiscreteDMP2D] = []
        exits: list[Array] = []
        for position, (index, segment) in enumerate(zip(order, segments)):
            crevice = layout.crevices[index]
            local = to_crevice_frame(crevice, segment)
            dmps.append(DiscreteDMP2D.fit(local, parameters))
            if position + 1 < len(order):
                nxt = layout.crevices[order[position + 1]]
                exits.append(to_crevice_frame(nxt, segment[-1]))
        return cls(dmps, exits,
                   final_offset=demo.path[-1] - layout.goal,
                   demo_index=demo.index, n_crevices=len(layout.crevices))

    def reference(self, layout: Layout, *, samples_per_segment: int = 401,
                  coupling: bool = True) -> Optional[Array]:
        if len(layout.crevices) != self.n_crevices:
            return None
        order = order_crevices(layout, _goal_ray(layout))
        obstacles = layout.obstacle_points()
        pieces: list[Array] = []
        position = layout.start.astype(float).copy()
        for step, index in enumerate(order):
            crevice = layout.crevices[index]
            if step + 1 < len(order):
                nxt = layout.crevices[order[step + 1]]
                target = from_crevice_frame(nxt, self.exit_points[step])
            else:
                target = layout.goal + self.final_offset
            local_start = to_crevice_frame(crevice, position)
            local_goal = to_crevice_frame(crevice, target)
            if np.linalg.norm(local_goal - local_start) < 1e-6:
                continue
            steering = None
            if coupling and len(obstacles):
                local_obstacles = to_crevice_frame(crevice, obstacles)
                _, _, scale = _crevice_frame(crevice)
                steering = HoffmannObstacleCoupling(
                    local_obstacles, body_radius=layout.rover_radius / scale,
                    influence_distance=1.8 / scale)
            local_path = self.dmps[step].rollout(
                local_start, local_goal, samples=samples_per_segment,
                coupling=steering)
            world = from_crevice_frame(crevice, local_path)
            pieces.append(world if not pieces else world[1:])
            position = world[-1]
        if not pieces:
            return None
        path = np.vstack(pieces)
        return np.vstack([path, layout.goal]) if np.linalg.norm(
            path[-1] - layout.goal) > 1e-6 else path


def _goal_ray(layout: Layout, samples: int = 200) -> Array:
    """The straight start-to-goal line, used only to order crevices on a new layout."""
    t = np.linspace(0.0, 1.0, samples)[:, None]
    return layout.start + t * (layout.goal - layout.start)


# ---------------------------------------------------------------------------
# Rigid replay
# ---------------------------------------------------------------------------

def anchor_path(demo: Demonstration, layout: Layout) -> Array:
    """Rotate and translate the demonstration onto the new start pose."""
    source = demo.path - demo.path[0]
    delta = layout.start_heading - demo.layout.start_heading
    ca, sa = np.cos(delta), np.sin(delta)
    rotation = np.array(((ca, -sa), (sa, ca)))
    return source @ rotation.T + layout.start


# ---------------------------------------------------------------------------
# Following a reference
# ---------------------------------------------------------------------------

@dataclass
class DriveResult:
    success: bool
    reason: str
    path: Array
    distance_m: float
    min_clearance_m: float
    sides: tuple[int, ...] = field(default_factory=tuple)
    reference_min_clearance_m: float = float("nan")
    cross_track_rmse_m: float = float("nan")


def follow(layout: Layout, reference: Array, *, lookahead_m: float = 0.6,
           step_m: float = 0.05, goal_tolerance_m: float = 0.3,
           max_curvature: float = 2.5, budget_multiple: float = 3.0) -> DriveResult:
    """Pure-pursuit a reference path with a bounded-curvature disk rover.

    The follower is deliberately plain: every method is tracked by the same one,
    so differences in outcome come from the reference, not from the controller.
    """
    reference = np.asarray(reference, float)
    position = layout.start.astype(float).copy()
    heading = float(layout.start_heading)
    travelled = [position.copy()]
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(reference, axis=0), axis=1))]
    budget = budget_multiple * max(arc[-1], 1.0)
    distance = 0.0
    errors: list[float] = []
    reference_clearance = layout.path_clearance(reference)

    while distance <= budget:
        separation = np.linalg.norm(reference - position, axis=1)
        nearest = int(np.argmin(separation))
        errors.append(float(separation[nearest]))
        target_arc = arc[nearest] + lookahead_m
        if target_arc >= arc[-1]:
            target = reference[-1]
        else:
            target = np.array([np.interp(target_arc, arc, reference[:, axis])
                               for axis in range(2)])
        to_target = target - position
        if np.linalg.norm(to_target) < 1e-9:
            break
        desired = float(np.arctan2(to_target[1], to_target[0]))
        error = (desired - heading + np.pi) % (2 * np.pi) - np.pi
        turn = float(np.clip(error, -max_curvature * step_m, max_curvature * step_m))
        heading += turn
        position = position + step_m * np.array((np.cos(heading), np.sin(heading)))
        travelled.append(position.copy())
        distance += step_m
        if layout.clearance(position[0], position[1]) <= 0.0:
            return DriveResult(False, "collision", np.asarray(travelled), distance,
                               layout.path_clearance(np.asarray(travelled)),
                               reference_min_clearance_m=reference_clearance,
                               cross_track_rmse_m=float(np.sqrt(np.mean(np.square(errors)))))
        if np.linalg.norm(position - layout.goal) <= goal_tolerance_m:
            driven = np.asarray(travelled)
            return DriveResult(True, "reached the goal", driven, distance,
                               layout.path_clearance(driven),
                               rounded_ends(layout, driven),
                               reference_clearance,
                               float(np.sqrt(np.mean(np.square(errors)))))
    driven = np.asarray(travelled)
    return DriveResult(False, "exceeded travel budget", driven, distance,
                       layout.path_clearance(driven),
                       reference_min_clearance_m=reference_clearance,
                       cross_track_rmse_m=float(np.sqrt(np.mean(np.square(errors)))))


# ---------------------------------------------------------------------------
# Dispatch
# ---------------------------------------------------------------------------

@dataclass
class Library:
    """Everything learned from one demonstration, in all representations."""

    demo: Demonstration
    start_goal: StartGoalManoeuvre
    obstacle_frame: ObstacleFrameManoeuvre

    @classmethod
    def learn(cls, demo: Demonstration,
              parameters: DMPParameters = DMPParameters()) -> "Library":
        return cls(demo, StartGoalManoeuvre.learn(demo, parameters),
                   ObstacleFrameManoeuvre.learn(demo, parameters))


def run_method(method: str, library: Library, layout: Layout, *,
               sensor: SensorModel = SensorModel(),
               resolution: float = DEFAULT_RESOLUTION_M) -> DriveResult:
    if method.startswith("guided_") or method == "local_astar":
        guide = None
        if method == "guided_waypoints":
            guide = library.demo.path
        elif method == "guided_start_goal":
            guide = library.start_goal.reference(layout, coupling=False)
        elif method == "guided_crevice_frame":
            guide = library.obstacle_frame.reference(layout, coupling=False)
            if guide is None:
                return DriveResult(False, "no stored manoeuvre for this crevice count",
                                   np.asarray([layout.start]), 0.0, float("nan"))
        elif method != "local_astar":
            raise ValueError(f"unknown method {method!r}")
        result = drive_local(layout, sensor=sensor, resolution=resolution,
                             guide=guide)
        return DriveResult(result.success, result.reason, result.path,
                           result.distance_m, result.min_clearance_m,
                           rounded_ends(layout, result.path) if result.success else (),
                           float("nan"), 0.0)
    if method == "raw_waypoints":
        reference = library.demo.path
    elif method == "anchored_waypoints":
        reference = anchor_path(library.demo, layout)
    elif method == "dmp_hoffmann":
        reference = library.start_goal.reference(layout, coupling=True)
    elif method == "dmp_start_goal":
        reference = library.start_goal.reference(layout, coupling=False)
    elif method == "dmp_crevice_frame":
        reference = library.obstacle_frame.reference(layout, coupling=False)
        if reference is None:
            return DriveResult(False, "no stored manoeuvre for this crevice count",
                               np.asarray([layout.start]), 0.0, float("nan"))
    else:
        raise ValueError(f"unknown method {method!r}")
    return follow(layout, reference)


def global_reference(layout: Layout, *,
                     resolution: float = DEFAULT_RESOLUTION_M) -> Optional[Array]:
    """The feasibility ceiling: A* that already knows the whole map."""
    return plan_global(layout, resolution=resolution)
