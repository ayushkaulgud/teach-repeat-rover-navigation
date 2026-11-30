"""What the rover actually knows when it commits to a gap.

Every other figure in this study draws the world as it is. That flatters the
rover: it makes the gap choice look like a decision between two visible
options, when the measurement says otherwise. At a 3 m horizon the rover
reaches the crack having sensed nothing at all of the roof that decides which
gap is viable, and with only one of the two gaps inside sensor range. It does
not pick the wrong gap. It picks the only gap it can see.

These figures draw the rover's believed occupancy grid instead, with the true
geometry showing faintly underneath, so the gap between what is there and what
is known is the thing on the page.

    slide_belief_paths.png      one world, belief at commit, guided vs not
    slide_belief_horizons.png   the same world at 2, 3, 4 and 6 m
    crevice_belief.gif          the belief filling in as the rover drives

Usage:
    python src/crevice_belief_visuals.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import (BLOCKED, DEFAULT_RESOLUTION_M, FREE, OCCLUDED,
                              UNKNOWN, SensorModel, drive_local)
from crevice_matched_gap_study import first_gap
from crevice_retrieval_study import barrier_of, gap_waypoint, make_pair

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/crevice"

SURFACE = "#fbf6ea"
INK = "#1d2321"
MUTED = "#6c7471"
HAZARD = "#c9b9a0"
TEAL, OCHRE, INDIGO, RED = "#00897a", "#b07a2a", "#6b72cc", "#c04a45"

FOG = "#2a3330"          # what unknown space is painted with
HORIZONS = (2.0, 3.0, 4.0, 6.0)
WORLD_SEED = 3           # a pair whose geometry reads clearly at this size


class Recorder:
    """Keep the believed grid at every scan, so the drive can be replayed."""

    def __init__(self, sensor: SensorModel):
        self.sensor = sensor
        self.frames: list[tuple[np.ndarray, np.ndarray]] = []
        self.commit: tuple[np.ndarray, np.ndarray] | None = None
        self._crossed = False

    def observe(self, layout, position, grid, resolution, record_offset=None):
        self.sensor.observe(layout, position, grid, resolution, record_offset)
        position = np.asarray(position, float).copy()
        self.frames.append((position, grid.copy()))
        # The commit is the last scan before the FIRST crossing, not the last
        # scan that happens to be south of the crack. A rover that takes the
        # dead end comes back south again, by which time it has sensed the
        # whole pocket, and reading the commit off that frame would show the
        # rover knowing exactly what it did not know when it chose.
        _, barrier = barrier_of(layout)
        if not self._crossed:
            if position[1] >= barrier.cy - barrier.half_width:
                self._crossed = True
            else:
                self.commit = (position, grid.copy())

    def at_commit(self, layout):
        return self.commit if self.commit is not None else self.frames[0]


def draw_truth(ax, layout, *, over_fog: bool = True) -> None:
    """The real geometry: filled under the fog, outlined over it.

    The outline has to sit above the fog or the figure cannot make its point.
    The whole argument is the difference between what is there and what has
    been sensed, and that is unreadable if the unsensed geometry is invisible.
    """
    for crevice in layout.crevices:
        angle = crevice.angle
        rotation = np.array(((np.cos(angle), -np.sin(angle)),
                             (np.sin(angle), np.cos(angle))))
        for lo, hi in crevice.spans():
            corners = np.array([[lo, -crevice.half_width],
                                [hi, -crevice.half_width],
                                [hi, crevice.half_width],
                                [lo, crevice.half_width]])
            world = corners @ rotation.T + np.array((crevice.cx, crevice.cy))
            ax.fill(world[:, 0], world[:, 1], color=HAZARD, zorder=1)
            if over_fog:
                ax.plot(np.r_[world[:, 0], world[0, 0]],
                        np.r_[world[:, 1], world[0, 1]], color="#8a7a5e",
                        linewidth=1.1, zorder=2.6, alpha=0.9,
                        linestyle=(0, (3, 2)))


def draw_belief(ax, layout, grid, resolution: float) -> None:
    """Fog over unknown cells, solid over cells sensed as blocked."""
    rows, cols = grid.shape
    extent = (0.0, cols * resolution, 0.0, rows * resolution)

    veil = np.zeros((rows, cols, 4), float)
    rgb = np.array([int(FOG[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    veil[..., :3] = rgb
    veil[..., 3] = np.where(grid == UNKNOWN, 0.82, 0.0)
    ax.imshow(veil, extent=extent, origin="lower", zorder=2,
              interpolation="nearest")

    solid = np.zeros((rows, cols, 4), float)
    hz = np.array([int(HAZARD[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    solid[..., :3] = hz * 0.72
    solid[..., 3] = np.where(np.isin(grid, (BLOCKED, OCCLUDED)), 0.95, 0.0)
    ax.imshow(solid, extent=extent, origin="lower", zorder=2.1,
              interpolation="nearest")


def frame_axes(ax, layout) -> None:
    ax.set_facecolor(SURFACE)
    ax.set_xlim(0, layout.width)
    ax.set_ylim(0, layout.height)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ax.spines.values():
        side.set_color("#ddd6c6")


def sensor_ring(ax, position, horizon: float, colour: str) -> None:
    ring = plt.Circle(tuple(position), horizon, fill=False, color=colour,
                      linewidth=1.3, linestyle=(0, (4, 3)), alpha=0.75,
                      zorder=4)
    ax.add_patch(ring)


def run(layout, horizon: float, guide):
    recorder = Recorder(SensorModel(range_m=horizon))
    result = drive_local(layout, sensor=recorder, guide=guide)
    return recorder, result


def roof_of(layout):
    return layout.crevices[-1]


# ---------------------------------------------------------------- figure one

def figure_paths(layout, viable: int) -> None:
    """Belief at the moment of commit, with both drives over it."""
    _, barrier = barrier_of(layout)
    horizon = 3.0
    guide = gap_waypoint(layout, float(viable))
    unguided_rec, unguided = run(layout, horizon, None)
    guided_rec, guided = run(layout, horizon, guide)

    pos, grid = unguided_rec.at_commit(layout)

    fig, ax = plt.subplots(figsize=(9.0, 6.4))
    fig.set_facecolor(SURFACE)
    frame_axes(ax, layout)
    draw_truth(ax, layout)
    draw_belief(ax, layout, grid, DEFAULT_RESOLUTION_M)
    sensor_ring(ax, pos, horizon, INK)

    ax.plot(unguided.path[:, 0], unguided.path[:, 1], color=TEAL,
            linewidth=2.2, zorder=3, label="Nothing stored")
    ax.plot(guided.path[:, 0], guided.path[:, 1], color=OCHRE,
            linewidth=2.2, zorder=3, label="Guided by a prior visit")
    ax.plot(guide[0, 0], guide[0, 1], marker="*", markersize=16, color=OCHRE,
            markeredgecolor=SURFACE, markeredgewidth=1.2, zorder=5,
            label="The whole stored manoeuvre: one waypoint")

    ax.plot(*layout.start, marker="o", markersize=9, color=INK, zorder=5)
    ax.annotate("start", layout.start, xytext=(10, -2),
                textcoords="offset points", color=INK, fontsize=9)
    ax.plot(*layout.goal, marker="*", markersize=15, color=INK, zorder=5)
    ax.annotate("goal", layout.goal, xytext=(10, 0),
                textcoords="offset points", color=INK, fontsize=9)

    roof = roof_of(layout)
    ax.annotate("the roof that makes one gap a dead end\nnot one cell of it "
                "has been sensed",
                (roof.cx, roof.cy), xytext=(0, 34),
                textcoords="offset points", ha="center", color=RED,
                fontsize=8.5, fontweight="bold", zorder=6)

    for neck, _ in barrier.necks:
        gx = barrier.cx + neck
        reach = float(np.hypot(gx - pos[0], barrier.cy - pos[1]))
        inside = reach <= horizon
        ax.annotate(f"{reach:.1f} m away\n{'in range' if inside else 'UNSEEN'}",
                    (gx, barrier.cy), xytext=(0, -58),
                    textcoords="offset points", ha="center",
                    color=INK if inside else RED, fontsize=8.5,
                    fontweight="bold" if not inside else "normal", zorder=7,
                    bbox=dict(boxstyle="round,pad=0.3", facecolor=SURFACE,
                              edgecolor="none", alpha=0.88))

    known_beyond, roof_known = knowledge(layout, grid)
    fig.suptitle("The rover does not pick the wrong gap. It picks the only "
                 "gap it can see.", x=0.012, ha="left", color=INK,
                 fontsize=13, fontweight="bold")
    fig.text(0.012, 0.915,
             f"Belief at the last scan before it crosses, 3 m sensor. Dark is "
             f"unsensed. Dashed outlines are geometry that is there but has "
             f"not been seen.", color=MUTED, fontsize=9)
    fig.text(0.012, 0.878,
             f"{known_beyond:.0f}% of the far side known, {roof_known} cells "
             f"of the roof. Unguided then drives "
             f"{unguided.distance_m:.1f} m against the guided "
             f"{guided.distance_m:.1f} m.", color=MUTED, fontsize=9)
    ax.legend(frameon=False, fontsize=9, labelcolor=INK, loc="lower left")
    fig.subplots_adjust(top=0.845, bottom=0.03, left=0.02, right=0.98)
    fig.savefig(OUT / "slide_belief_paths.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)
    return unguided, guided


def knowledge(layout, grid) -> tuple[float, int]:
    _, barrier = barrier_of(layout)
    roof = roof_of(layout)
    xs, ys = layout.cell_centres(DEFAULT_RESOLUTION_M)
    known = grid != UNKNOWN
    beyond = ys > barrier.cy + barrier.half_width
    band = (np.abs(ys - roof.cy) < 0.6) & (np.abs(xs - roof.cx) < roof.half_length)
    return 100 * float((known & beyond).sum()) / float(beyond.sum()), int((known & band).sum())


# ---------------------------------------------------------------- figure two

def figure_horizons(layout, viable: int) -> None:
    """The same commit moment at four sensing horizons."""
    fig, axes = plt.subplots(1, 4, figsize=(15.2, 4.5))
    fig.set_facecolor(SURFACE)
    _, barrier = barrier_of(layout)

    for ax, horizon in zip(axes, HORIZONS):
        recorder, result = run(layout, horizon, None)
        pos, grid = recorder.at_commit(layout)
        frame_axes(ax, layout)
        draw_truth(ax, layout)
        draw_belief(ax, layout, grid, DEFAULT_RESOLUTION_M)
        sensor_ring(ax, pos, horizon, INK)
        ax.plot(result.path[:, 0], result.path[:, 1], color=TEAL,
                linewidth=1.8, zorder=3)
        ax.plot(*layout.start, marker="o", markersize=6, color=INK, zorder=5)

        in_range = sum(1 for c, _ in barrier.necks
                       if np.hypot(barrier.cx + c - pos[0],
                                   barrier.cy - pos[1]) <= horizon)
        beyond, roof_cells = knowledge(layout, grid)
        ax.set_title(f"{horizon:.0f} m sensor", loc="left", color=INK,
                     fontsize=11, fontweight="bold", pad=6)
        ax.set_xlabel(f"{in_range} of 2 gaps in range\n"
                      f"{beyond:.0f}% of the far side known\n"
                      f"{roof_cells} roof cells known",
                      color=MUTED, fontsize=8.5, labelpad=6)

    fig.suptitle("The second gap and the dead end arrive together, at 6 m",
                 x=0.008, ha="left", color=INK, fontsize=13.5,
                 fontweight="bold")
    fig.text(0.008, 0.90, "Same world, same commit moment. Below 6 m the rover "
             "commits with one gap in range and no knowledge of the roof. At "
             "6 m both arrive at once, which is where the unguided success "
             "rate jumps from 12/24 to 19/24 and where the planner first "
             "overrules a wrong stored manoeuvre.", color=MUTED, fontsize=9)
    fig.subplots_adjust(top=0.80, bottom=0.16, left=0.01, right=0.99,
                        wspace=0.06)
    fig.savefig(OUT / "slide_belief_horizons.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)


# -------------------------------------------------------------------- the gif

def animate(layout, viable: int) -> None:
    """The belief filling in, guided against unguided, side by side."""
    horizon = 3.0
    guide = gap_waypoint(layout, float(viable))
    left_rec, left_res = run(layout, horizon, None)
    right_rec, right_res = run(layout, horizon, guide)
    n = max(len(left_rec.frames), len(right_rec.frames))

    fig, axes = plt.subplots(1, 2, figsize=(11.0, 5.6))
    fig.set_facecolor(SURFACE)

    def walk(rec, res) -> list[int]:
        """Map each scan to its index along the driven path.

        The trail has to be the real path, not the scan positions joined up:
        scans are ~0.8 m apart, so a polyline through them cuts every corner
        and under-reports the distance driven by a few per cent. A figure and
        a gif of the same drive disagreeing on how far it went is the kind of
        thing that gets a result doubted for no reason.
        """
        cuts, index = [], 0
        for position, _ in rec.frames:
            while (index + 1 < len(res.path)
                   and np.linalg.norm(res.path[index + 1] - position)
                   <= np.linalg.norm(res.path[index] - position)):
                index += 1
            cuts.append(index)
        cuts[-1] = len(res.path) - 1
        return cuts

    progress = {id(left_rec): walk(left_rec, left_res),
                id(right_rec): walk(right_rec, right_res)}

    def draw(index: int) -> None:
        for ax, rec, res, title, colour, star in (
                (axes[0], left_rec, left_res, "Nothing stored", TEAL, None),
                (axes[1], right_rec, right_res, "Guided by a prior visit",
                 OCHRE, guide)):
            ax.clear()
            frame_axes(ax, layout)
            draw_truth(ax, layout)
            step = min(index, len(rec.frames) - 1)
            pos, grid = rec.frames[step]
            draw_belief(ax, layout, grid, DEFAULT_RESOLUTION_M)
            sensor_ring(ax, pos, horizon, INK)
            cut = progress[id(rec)][step]
            trail = res.path[:cut + 1]
            if len(trail) > 1:
                ax.plot(trail[:, 0], trail[:, 1], color=colour, linewidth=2.2,
                        zorder=3)
            ax.plot(pos[0], pos[1], marker="o", markersize=7, color=colour,
                    markeredgecolor=SURFACE, markeredgewidth=1.4, zorder=5)
            if star is not None:
                ax.plot(star[0, 0], star[0, 1], marker="*", markersize=15,
                        color=OCHRE, markeredgecolor=SURFACE,
                        markeredgewidth=1.1, zorder=5)
            ax.plot(*layout.goal, marker="*", markersize=13, color=INK,
                    zorder=5)
            driven = float(np.sum(np.linalg.norm(np.diff(trail, axis=0), axis=1))) \
                if len(trail) > 1 else 0.0
            ax.set_title(f"{title}   ·   {driven:5.1f} m driven   "
                         f"({100 * driven / res.distance_m:3.0f}% of "
                         f"{res.distance_m:.1f} m)",
                         loc="left", color=INK, fontsize=10, fontweight="bold",
                         pad=6)
        fig.suptitle("Same world, same sensor. One of them was told which gap "
                     "goes through.", x=0.01, ha="left", color=INK,
                     fontsize=12.5, fontweight="bold")
        fig.subplots_adjust(top=0.88, bottom=0.02, left=0.01, right=0.99,
                            wspace=0.05)

    # Hold the last frame so the finished routes are readable before it loops.
    order = list(range(n)) + [n - 1] * 8
    anim = animation.FuncAnimation(fig, lambda i: draw(order[i]),
                                   frames=len(order), interval=420)
    anim.save(OUT / "crevice_belief.gif",
              writer=animation.PillowWriter(fps=2.6),
              savefig_kwargs={"facecolor": SURFACE})
    plt.close(fig)
    return left_res, right_res


def pick_world(seed: int):
    """The world of the pair where the unguided rover takes the dead end.

    Not cherry-picking in any meaningful sense: by construction exactly one
    world of each pair is the one the rover gets wrong, because the pair is
    built so the same approach leads to opposite answers. Choosing it by
    measurement rather than by index keeps the figure honest if the generator
    is ever retuned, and the other world is the one where the unguided rover
    is accidentally right and the picture shows nothing.
    """
    pair = make_pair(np.random.default_rng(seed))
    for viable, layout in zip((-1, 1), pair):
        recorder, result = run(layout, 3.0, None)
        if first_gap(layout, result.path) != viable:
            return layout, viable
    raise ValueError(f"pair {seed} has no world the unguided rover gets wrong")


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    layout, viable = pick_world(WORLD_SEED)
    _, barrier = barrier_of(layout)

    unguided, guided = figure_paths(layout, viable)
    figure_horizons(layout, viable)
    left, right = animate(layout, viable)

    print(f"unguided drove {unguided.distance_m:.2f} m, "
          f"guided drove {guided.distance_m:.2f} m "
          f"(saving {unguided.distance_m - guided.distance_m:.2f} m)")
    for name in ("slide_belief_paths.png", "slide_belief_horizons.png",
                 "crevice_belief.gif"):
        print(f"  wrote {OUT / name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
