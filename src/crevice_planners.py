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
from typing import Optional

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
                resolution: float) -> None:
        """Mark cells FREE up to the first return on each ray, then BLOCKED."""
        angles = np.linspace(0.0, 2 * np.pi, self.n_rays, endpoint=False)
        depths = np.arange(self.step_m, self.range_m + self.step_m, self.step_m)
        xs = position[0] + np.outer(np.cos(angles), depths)
        ys = position[1] + np.outer(np.sin(angles), depths)
        solid = layout.obstacle_distance(xs, ys) <= 0.0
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
class LocalPlannerResult:
    success: bool
    reason: str
    path: Array
    distance_m: float
    min_clearance_m: float
    replans: int
    known_fraction: float
    sides: tuple[int, ...] = field(default_factory=tuple)


def _frontier_target(grid: Array, passable: Array, start_cell: tuple[int, int],
                     goal_cell: tuple[int, int]) -> Optional[tuple[int, int]]:
    """The observed-free cell nearest the goal that still touches unknown space.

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
    candidates = np.argwhere(touching)
    if not len(candidates):
        return None
    distance = np.hypot(candidates[:, 0] - goal_cell[0],
                        candidates[:, 1] - goal_cell[1])
    order = np.argsort(distance)
    for index in order[:40]:
        cell = (int(candidates[index, 0]), int(candidates[index, 1]))
        if cell != start_cell and astar(passable, start_cell, cell) is not None:
            return cell
    return None


def drive_local(layout: Layout, *, sensor: SensorModel = SensorModel(),
                resolution: float = DEFAULT_RESOLUTION_M,
                commit_m: float = 0.8, goal_tolerance_m: float = 0.3,
                budget_multiple: float = 4.0, unknown_is_free: bool = True,
                max_replans: int = 400) -> LocalPlannerResult:
    """Sense, plan, drive a little, repeat.

    ``unknown_is_free`` picks the frontier assumption, and both are reported
    because neither is obviously the right baseline.  Optimistic planning is
    fast and is what ENav-style local planning does, but it can clip an
    obstacle thinner than the sensing geometry resolves, so its inflated
    footprint is grown across unobserved space behind every return to keep that
    from happening.  Conservative planning refuses to enter unobserved space at
    all and explores to the frontier instead, which never collides but can
    spend its whole budget searching.
    """
    grid = np.full(layout.grid_shape(resolution), UNKNOWN, dtype=np.uint8)
    position = layout.start.astype(float).copy()
    travelled = [position.copy()]
    goal_cell = layout.to_cell(layout.goal, resolution)
    straight = float(np.linalg.norm(layout.goal - layout.start))
    budget = budget_multiple * max(straight, 1.0)
    inflation = int(np.ceil(layout.rover_radius / resolution))
    distance = 0.0
    replans = 0

    def finish(success: bool, reason: str) -> LocalPlannerResult:
        path = np.asarray(travelled)
        known = float(np.mean(grid != UNKNOWN))
        return LocalPlannerResult(
            success=success, reason=reason, path=path, distance_m=distance,
            min_clearance_m=layout.path_clearance(path) if len(path) > 1
            else float(layout.clearance(*path[0])),
            replans=replans, known_fraction=known)

    while replans < max_replans:
        sensor.observe(layout, position, grid, resolution)
        solid = (grid == BLOCKED) | (grid == OCCLUDED)
        blocked = ndimage.binary_dilation(
            solid, ndimage.generate_binary_structure(2, 2), iterations=inflation)
        passable = ~blocked
        if not unknown_is_free:
            passable &= (grid == FREE)
        start_cell = layout.to_cell(position, resolution)
        if not passable[start_cell]:
            passable[start_cell] = True  # never declare the current pose illegal
        cells = astar(passable, start_cell, goal_cell)
        replans += 1
        if cells is None:
            # Occlusion can seal the goal off from where the rover is standing.
            # A planner that gives up there is being treated unfairly: the
            # honest baseline drives to the frontier to see more, and only
            # fails once no frontier remains.
            target = _frontier_target(grid, passable, start_cell, goal_cell)
            if target is not None:
                cells = astar(passable, start_cell, target)
        if cells is None:
            return finish(False, "no plan: every route to the goal is blocked")
        waypoints = (cells[:, ::-1] + 0.5) * resolution
        # Drive along the plan for commit_m, checking the true world as we go.
        remaining = commit_m
        for target in waypoints[1:]:
            step = target - position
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
            position = position + step / length * take
            travelled.append(position.copy())
            distance += take
            remaining -= take
            if np.linalg.norm(position - layout.goal) <= goal_tolerance_m:
                return finish(True, "reached the goal")
            if distance > budget:
                return finish(False, f"exceeded travel budget of {budget:.1f} m")
            if remaining <= 1e-9:
                break
        if np.linalg.norm(position - layout.goal) <= goal_tolerance_m:
            return finish(True, "reached the goal")
    return finish(False, f"exceeded {max_replans} replans")
