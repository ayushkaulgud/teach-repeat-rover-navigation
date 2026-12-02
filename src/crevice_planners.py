"""Planners that drive the crevice world, and the sensing they are given.

Two of these exist to establish the premise rather than to win.  A global A*
that is handed the whole map is the upper bound: anything it cannot solve is
not a localisation or learning problem, it is an impossible layout.  A local
planner that only knows what it has seen is the realistic autonomy baseline,
and the gap between the two is the regime in which a stored human manoeuvre is
worth having at all.

The local planner treats unobserved cells as free, which is the standard
optimistic frontier assumption and the one ENav-style local planning makes.
That assumption is what makes long slits dangerous: the planner commits to the
nearer end of a slit whose actual end lies past the sensing horizon, and
discovers its mistake only after driving to it.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np
from scipy import ndimage

from crevice_world import DEFAULT_RESOLUTION_M, Layout

Array = np.ndarray

UNKNOWN, FREE, BLOCKED, OCCLUDED = 0, 1, 2, 3

_NEIGHBOURS = tuple(
    (dr, dc, float(np.hypot(dr, dc)))
    for dr in (-1, 0, 1) for dc in (-1, 0, 1) if (dr, dc) != (0, 0)
)


def astar(passable: Array, start_cell: tuple[int, int], goal_cell: tuple[int, int],
          *, cost: Optional[Array] = None) -> Optional[Array]:
    """Eight-connected A* over a boolean passability grid.

    Returns cell indices as an (n, 2) array of (row, col), or None.  ``cost``
    optionally adds a per-cell penalty, used to keep paths off the obstacle
    surface rather than shaving it.
    """
    rows, cols = passable.shape
    if not passable[start_cell] or not passable[goal_cell]:
        return None
    goal_r, goal_c = goal_cell
    came: dict[tuple[int, int], tuple[int, int]] = {}
    best = np.full(passable.shape, np.inf)
    best[start_cell] = 0.0
    heap = [(0.0, start_cell)]
    while heap:
        _, cell = heapq.heappop(heap)
        if cell == goal_cell:
            path = [cell]
            while path[-1] != start_cell:
                path.append(came[path[-1]])
            return np.array(path[::-1])
        r, c = cell
        here = best[r, c]
        for dr, dc, step in _NEIGHBOURS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols) or not passable[nr, nc]:
                continue
            if dr and dc and not (passable[r, nc] and passable[nr, c]):
                continue  # no cutting a diagonal between two blocked cells
            tentative = here + step + (0.0 if cost is None else float(cost[nr, nc]))
            if tentative < best[nr, nc] - 1e-12:
                best[nr, nc] = tentative
                came[(nr, nc)] = cell
                heapq.heappush(heap, (tentative + np.hypot(goal_r - nr, goal_c - nc),
                                      (nr, nc)))
    return None


def plan_global(layout: Layout, *, resolution: float = DEFAULT_RESOLUTION_M,
                clearance_bonus: float = 2.0) -> Optional[Array]:
    """A* with the complete map: the feasibility reference for a layout."""
    free = layout.free_grid(resolution)
    gx, gy = layout.cell_centres(resolution)
    clearance = layout.clearance(gx, gy)
    # Mild preference for the middle of a corridor over scraping its edge.
    cost = clearance_bonus * np.exp(-np.maximum(clearance, 0.0) / 0.5)
    cells = astar(free, layout.to_cell(layout.start, resolution),
                  layout.to_cell(layout.goal, resolution), cost=cost)
    if cells is None:
        return None
    return (cells[:, ::-1] + 0.5) * resolution


@dataclass
class SensorModel:
    """A 360-degree planar range sensor with a hard horizon."""

    range_m: float = 5.0
    n_rays: int = 360
    step_m: float = 0.05
    shadow_depth_m: float = 1.0
    """How far behind a return counts as occupied rather than merely unseen.

    A costmap that marks everything behind a return as occupied condemns the
    whole far field from a single scan, and a longer-range sensor then does
    worse than a short-range one, which is nonsense.  A costmap that marks
    nothing lets a planner route through the far half of an obstacle thinner
    than its own inflation radius.  A short band does neither: it covers the
    depth of a plausible obstacle and leaves the rest unknown.
    """

    def observe(self, layout: Layout, position: Array, grid: Array,
                resolution: float, record_offset: Optional[Array] = None) -> None:
        """Mark cells FREE up to the first return on each ray, then BLOCKED.

        ``record_offset`` separates where the rover *is* from where it *thinks
        it is*. Rays are cast from the true position, because that is where the
        laser physically is, and the returns are written into the grid shifted
        by the offset, because the rover can only file what it sees against its
        own estimate of its pose. The consequence is the one that matters: a
        drifted rover builds a map that is wrong in world coordinates but
        internally consistent with its own belief, so it stays correctly placed
        relative to what it has seen and wrongly placed relative to anything
        stored in world coordinates beforehand.
        """
        angles = np.linspace(0.0, 2 * np.pi, self.n_rays, endpoint=False)
        depths = np.arange(self.step_m, self.range_m + self.step_m, self.step_m)
        xs = position[0] + np.outer(np.cos(angles), depths)
        ys = position[1] + np.outer(np.sin(angles), depths)
        solid = layout.obstacle_distance(xs, ys) <= 0.0
        if record_offset is not None:
            xs = xs + float(record_offset[0])
            ys = ys + float(record_offset[1])
        rows, cols = grid.shape
        r = np.clip((ys / resolution).astype(int), 0, rows - 1)
        c = np.clip((xs / resolution).astype(int), 0, cols - 1)
        # First solid sample per ray; everything nearer is free, that one blocked.
        hit = np.where(solid.any(axis=1), solid.argmax(axis=1), len(depths))
        index = np.arange(len(depths))
        visible = index[None, :] < hit[:, None]
        grid[r[visible], c[visible]] = FREE
        struck = hit < len(depths)
        if struck.any():
            ray = np.flatnonzero(struck)
            # Space past the first return is in shadow.  Marking it occluded
            # rather than leaving it unknown is what stops a planner driving
            # through the far half of an obstacle thinner than its own
            # inflation radius, which a purely optimistic grid will happily do.
            depth = max(int(round(self.shadow_depth_m / self.step_m)), 1)
            shadow = ((index[None, :] > hit[:, None])
                      & (index[None, :] <= hit[:, None] + depth))
            shadow[~struck] = False
            shadowed = shadow & (grid[r, c] == UNKNOWN)
            grid[r[shadowed], c[shadowed]] = OCCLUDED
            grid[r[ray, hit[ray]], c[ray, hit[ray]]] = BLOCKED


@dataclass
class DriftModel:
    """Pose error that grows with distance driven, optionally corrected.

    The growth is a random walk in each axis, so error grows as the square root
    of distance rather than linearly, which is what odometry on a rover
    actually does. ``correction_interval_m`` and ``correction_residual_m``
    stand in for registering against a stored map: every so often the estimate
    snaps back to within the residual, which is roughly what the closed-loop
    ICP work measured on this project, 0.10 m when it holds lock.

    Nothing here models losing lock. That failure branch is real and was
    measured, and leaving it out makes these results optimistic.
    """

    metres_per_sqrt_m: float = 0.05
    correction_interval_m: float = float("inf")
    correction_residual_m: float = 0.10
    seed: int = 0

    def __post_init__(self) -> None:
        self._rng = np.random.default_rng(self.seed)
        self._offset = np.zeros(2)
        self._since_correction = 0.0

    @property
    def offset(self) -> Array:
        return self._offset.copy()

    def advance(self, distance: float) -> None:
        if distance <= 0.0:
            return
        self._offset = self._offset + self._rng.normal(
            0.0, self.metres_per_sqrt_m * np.sqrt(distance), 2)
        self._since_correction += distance
        if self._since_correction >= self.correction_interval_m:
            self._since_correction = 0.0
            direction = self._rng.normal(0.0, 1.0, 2)
            norm = float(np.linalg.norm(direction)) or 1.0
            self._offset = direction / norm * self.correction_residual_m


@dataclass
class LocalPlannerResult:
    success: bool
    reason: str
    path: Array
    distance_m: float
    min_clearance_m: float
    replans: int
    known_fraction: float
    pose_error_m: float = 0.0
    sides: tuple[int, ...] = field(default_factory=tuple)
    # The belief the rover finished with. Carried out so a drive can be
    # continued rather than restarted: an information-seeking policy visits a
    # vantage point and then goes on, and it has to keep what it learned there.
    grid: Optional[Array] = None


def _frontier_targets(grid: Array, passable: Array, start_cell: tuple[int, int],
                      goal_cell: tuple[int, int]
                      ) -> Optional[list[tuple[int, int]]]:
    """Observed-free cells nearest the goal that still touch unknown space.

    A conservative planner cannot route through territory it has not seen, so
    when the goal is not yet reachable through observed-free cells it drives to
    the frontier that looks most promising and senses again.
    """
    free = (grid == FREE) & passable
    if not free.any():
        return None
    unknown = grid == UNKNOWN
    touching = free & ndimage.binary_dilation(
        unknown, ndimage.generate_binary_structure(2, 2))
    if not touching.any():
        return None
    # Reachability comes from one connected-component pass rather than from
    # trying candidates with A* until one works.  Testing the forty nearest
    # frontiers that way cost up to forty searches per replan and made a
    # single hard drive take a minute.
    components, _ = ndimage.label(passable,
                                  ndimage.generate_binary_structure(2, 2))
    here = components[start_cell]
    if here == 0:
        return None
    candidates = np.argwhere(touching & (components == here))
    if not len(candidates):
        return None
    distance = np.hypot(candidates[:, 0] - goal_cell[0],
                        candidates[:, 1] - goal_cell[1])
    # Component connectivity allows a diagonal step between two blocked cells
    # that A* refuses, so hand back a few candidates rather than one and let
    # the caller fall through.  Failing the baseline on that technicality
    # would make it look worse than it is.
    picks: list[tuple[int, int]] = []
    for index in np.argsort(distance):
        cell = (int(candidates[index, 0]), int(candidates[index, 1]))
        if cell != start_cell:
            picks.append(cell)
        if len(picks) == 5:
            break
    return picks or None


def guide_cost(layout: Layout, guide: Array, resolution: float, *,
               weight: float, falloff_m: float = 1.5) -> Array:
    """A per-cell penalty that grows with distance from a stored path.

    This is how a demonstration is allowed to influence a planner that can
    still see. The stored path never makes a blocked cell passable, so the
    rover cannot be led into a crack; it only makes cells near the manoeuvre
    cheaper, so where the map offers several ways through, the planner prefers
    the one that was shown to it. Comparing blind replay of a stored path
    against a planner that senses is not the interesting comparison and is not
    what any teach-and-repeat system does.
    """
    rows, cols = layout.grid_shape(resolution)
    on_path = np.zeros((rows, cols), bool)
    guide = np.asarray(guide, float)
    if len(guide) == 1:
        on_path[layout.to_cell(guide[0], resolution)] = True
    elif len(guide) > 1:
        segment = np.linalg.norm(np.diff(guide, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(segment)]
        if arc[-1] > 1e-9:
            query = np.arange(0.0, arc[-1], resolution * 0.5)
            xs = np.interp(query, arc, guide[:, 0])
            ys = np.interp(query, arc, guide[:, 1])
            r = np.clip((ys / resolution).astype(int), 0, rows - 1)
            c = np.clip((xs / resolution).astype(int), 0, cols - 1)
            on_path[r, c] = True
    if not on_path.any():
        return np.zeros((rows, cols))
    distance = ndimage.distance_transform_edt(~on_path) * resolution
    return weight * (1.0 - np.exp(-distance / falloff_m))


def drive_local(layout: Layout, *, sensor: SensorModel = SensorModel(),
                resolution: float = DEFAULT_RESOLUTION_M,
                commit_m: float = 0.8, goal_tolerance_m: float = 0.3,
                budget_multiple: float = 4.0, unknown_is_free: bool = True,
                guide: Optional[Array] = None, guide_weight: float = 3.0,
                drift: Optional[DriftModel] = None,
                prior_cost: Optional[Array] = None,
                prior_blocked: Optional[Array] = None,
                initial_grid: Optional[Array] = None,
                stop_when: Optional[Callable[[Array, Array], bool]] = None,
                trap: Optional[Callable[[float, float], bool]] = None,
                max_replans: int = 400) -> LocalPlannerResult:
    """Sense, plan, drive a little, repeat.

    ``prior_cost`` is an extra additive cost grid in the rover's own frame,
    for terrain knowledge that did not come from the range sensor: an orbital
    hazard map, say. It is added to any guide cost rather than replacing it, so
    a rover can hold a stored manoeuvre and a terrain prior at once.

    ``prior_blocked`` is the same knowledge asserted as no-go rather than as
    cost. A hazard map has to be thresholded somewhere to be used this way, and
    the pair of arms exists to show that the threshold is the problem: loose
    enough to admit safe ground drives into traps, tight enough to exclude
    traps refuses ground that was fine. It is believed, not sensed, so it is
    kept out of the collision check and only steers the plan.

    ``initial_grid`` starts the drive from a belief the rover already holds
    instead of from nothing, and the finished belief comes back on the result.
    Chaining legs this way is what lets a policy go and look at something and
    then carry on knowing it, rather than forgetting at every leg boundary.

    ``stop_when`` is checked against the belief and the pose after every scan
    and ends the leg early when it returns true. A policy that goes to look at
    something has to be able to break off on noticing it needs to, and doing
    that by reimplementing this loop elsewhere is how the bugs in it get
    duplicated. The leg ends as a non-failure so the caller can continue.

    ``trap`` is terrain that ends the drive without being an obstacle. Soft
    ground returns a clean surface to a range sensor and bears no load, so it
    cannot be modelled as geometry: it has to be checked against the truth as
    the rover drives, exactly like a collision, and reported separately from
    one because being bogged down is not the same failure as hitting a wall.

    ``unknown_is_free`` picks the frontier assumption, and both are reported
    because neither is obviously the right baseline.  Optimistic planning is
    fast and is what ENav-style local planning does, but it can clip an
    obstacle thinner than the sensing geometry resolves, so its inflated
    footprint is grown across unobserved space behind every return to keep that
    from happening.  Conservative planning refuses to enter unobserved space at
    all and explores to the frontier instead, which never collides but can
    spend its whole budget searching.
    """
    grid = (np.full(layout.grid_shape(resolution), UNKNOWN, dtype=np.uint8)
            if initial_grid is None else np.asarray(initial_grid).copy())
    if grid.shape != layout.grid_shape(resolution):
        raise ValueError("initial_grid does not match the layout and resolution")
    position = layout.start.astype(float).copy()
    travelled = [position.copy()]
    goal_cell = layout.to_cell(layout.goal, resolution)
    straight = float(np.linalg.norm(layout.goal - layout.start))
    budget = budget_multiple * max(straight, 1.0)
    inflation = int(np.ceil(layout.rover_radius / resolution))
    dynamic_guide = callable(guide)

    def combine(guide_field: Optional[Array]) -> Optional[Array]:
        """Stored manoeuvre and terrain prior are added, not substituted.

        A rover can hold both at once, and the interesting arm of the terrain
        study is exactly the one that does. Keeping them separate also keeps
        their weights independent, so neither can be tuned to rescue the other.
        """
        layers = [f for f in (guide_field, prior_cost) if f is not None]
        if not layers:
            return None
        return layers[0] if len(layers) == 1 else sum(layers[1:], layers[0])

    cost = combine(None if guide is None or dynamic_guide else
                   guide_cost(layout, guide, resolution, weight=guide_weight))
    distance = 0.0
    replans = 0

    def offset() -> Array:
        return np.zeros(2) if drift is None else drift.offset

    def finish(success: bool, reason: str) -> LocalPlannerResult:
        path = np.asarray(travelled)
        known = float(np.mean(grid != UNKNOWN))
        return LocalPlannerResult(
            success=success, reason=reason, path=path, distance_m=distance,
            min_clearance_m=layout.path_clearance(path) if len(path) > 1
            else float(layout.clearance(*path[0])),
            replans=replans, known_fraction=known,
            pose_error_m=float(np.linalg.norm(offset())), grid=grid.copy())

    while replans < max_replans:
        believed = position + offset()
        sensor.observe(layout, position, grid, resolution, record_offset=offset())
        if stop_when is not None and stop_when(grid, position.copy()):
            return finish(False, "stopped to look")
        if dynamic_guide:
            # Re-fitted every replan, because the whole point of a guide
            # expressed against the hazard is that it is placed from what the
            # rover can see now rather than from where it thinks it is.
            fitted = guide(grid, believed, resolution)
            cost = combine(None if fitted is None else
                           guide_cost(layout, fitted, resolution,
                                      weight=guide_weight))
        solid = (grid == BLOCKED) | (grid == OCCLUDED)
        blocked = ndimage.binary_dilation(
            solid, ndimage.generate_binary_structure(2, 2), iterations=inflation)
        passable = ~blocked
        if prior_blocked is not None:
            # Already footprint-inflated by whoever built it: inflating twice
            # would quietly make the strict arm stricter than it claims.
            passable &= ~prior_blocked
        if not unknown_is_free:
            passable &= (grid == FREE)
        start_cell = layout.to_cell(believed, resolution)
        if not passable[start_cell]:
            passable[start_cell] = True  # never declare the current pose illegal
        cells = astar(passable, start_cell, goal_cell, cost=cost)
        replans += 1
        if cells is None:
            # Occlusion can seal the goal off from where the rover is standing.
            # A planner that gives up there is being treated unfairly: the
            # honest baseline drives to the frontier to see more, and only
            # fails once no frontier remains.
            for target in _frontier_targets(grid, passable, start_cell,
                                            goal_cell) or ():
                cells = astar(passable, start_cell, target, cost=cost)
                if cells is not None:
                    break
        if cells is None:
            return finish(False, "no plan: every route to the goal is blocked")
        waypoints = (cells[:, ::-1] + 0.5) * resolution
        # Drive along the plan for commit_m, checking the true world as we go.
        remaining = commit_m
        for target in waypoints[1:]:
            # The plan is expressed where the rover believes it is, so what it
            # can actually execute is the displacement, applied to where it
            # really is.
            step = target - (position + offset())
            length = float(np.linalg.norm(step))
            if length < 1e-9:
                continue
            take = min(length, remaining)
            samples = max(int(np.ceil(take / 0.02)), 1)
            for k in range(1, samples + 1):
                probe = position + step / length * (take * k / samples)
                if layout.clearance(probe[0], probe[1]) <= 0.0:
                    travelled.append(probe)
                    return finish(False, "collision while following the local plan")
                if trap is not None and trap(float(probe[0]), float(probe[1])):
                    travelled.append(probe)
                    return finish(False, "bogged down in soft ground")
            position = position + step / length * take
            travelled.append(position.copy())
            distance += take
            remaining -= take
            if drift is not None:
                drift.advance(take)
            # The rover stops when it believes it has arrived. Whether it
            # really has is measured against the truth, which is the whole
            # point of running this with a drifting estimate.
            if np.linalg.norm(position + offset() - layout.goal) <= goal_tolerance_m:
                arrived = float(np.linalg.norm(position - layout.goal))
                return finish(arrived <= goal_tolerance_m,
                              "reached the goal" if arrived <= goal_tolerance_m
                              else f"believed it had arrived, {arrived:.2f} m away")
            if distance > budget:
                return finish(False, f"exceeded travel budget of {budget:.1f} m")
            if remaining <= 1e-9:
                break
    return finish(False, f"exceeded {max_replans} replans")
