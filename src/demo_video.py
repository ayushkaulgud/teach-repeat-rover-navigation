"""The demo video for the final report.

A single mp4 that shows the system running and then states what the runs
established. Scenes:

    1  title
    2  the hazard, with the layout visible to the viewer only
    3  the drive: nothing stored against a prior visit, belief filling in
    4  the belief at the moment of commitment, and why range cannot fix it
    5  the paired worlds, and the ceiling they impose
    6  what else could supply the missing bit: an orbital map
    7  the rule

Usage:
    python src/demo_video.py [outfile.mp4]
"""

from __future__ import annotations

import sys
import textwrap
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import crevice_belief_visuals as bv
from crevice_planners import DEFAULT_RESOLUTION_M
from crevice_retrieval_study import barrier_of, gap_waypoint, make_pair

ROOT = Path(__file__).resolve().parents[1]

FPS = 24
W, H = 12.80, 7.20          # 1280x720 at dpi 100
PAPER = "#f7f3ec"
INK = "#1a1614"
MUTED = "#554f49"
TEAL = "#126e82"
OCHRE = "#b3541e"
RED = "#b3241e"
FOG = "#3a4340"
HORIZON = 3.0


def seconds(n: float) -> int:
    return int(round(n * FPS))


class Film:
    """A list of scenes, each a (frames, draw) pair, rendered in order."""

    def __init__(self):
        self.scenes: list[tuple[int, callable]] = []

    def add(self, length_s: float, draw) -> None:
        self.scenes.append((seconds(length_s), draw))

    @property
    def total(self) -> int:
        return sum(n for n, _ in self.scenes)

    def draw(self, index: int, fig) -> None:
        for n, fn in self.scenes:
            if index < n:
                fn(fig, index, n)
                return
            index -= n
        self.scenes[-1][1](fig, self.scenes[-1][0] - 1, self.scenes[-1][0])


# ------------------------------------------------------------- caption band

def caption(fig, headline: str, body: str = "", *, fade: float = 1.0) -> None:
    fig.text(0.035, 0.125, textwrap.fill(headline, 76), color=INK,
             fontsize=21, fontweight="bold", alpha=fade, va="bottom",
             linespacing=1.3)
    if body:
        fig.text(0.035, 0.028, textwrap.fill(body, 112), color=MUTED,
                 fontsize=14.5, alpha=fade, va="bottom", linespacing=1.35)


def ease(i: int, n: int, *, up: float = 0.12, down: float = 0.08) -> float:
    """Fade a scene in and out so cuts are not jarring."""
    a = min(1.0, i / max(1.0, up * n))
    b = min(1.0, (n - i) / max(1.0, down * n))
    return float(min(a, b))


def world_axes(fig, rect=(0.03, 0.26, 0.94, 0.68)):
    ax = fig.add_axes(rect)
    ax.set_facecolor(PAPER)
    return ax


# ------------------------------------------------------------------- scenes

def build(layout, viable: int) -> Film:
    bv.SURFACE = PAPER
    bv.FOG = FOG
    bv.INK = INK

    guide = gap_waypoint(layout, float(viable))
    left_rec, left_res = bv.run(layout, HORIZON, None)
    right_rec, right_res = bv.run(layout, HORIZON, guide)
    commit_pos, commit_grid = left_rec.at_commit(layout)
    _, barrier = barrier_of(layout)
    roof = bv.roof_of(layout)

    def walk(rec, res):
        cuts, index = [], 0
        for position, _ in rec.frames:
            while (index + 1 < len(res.path)
                   and np.linalg.norm(res.path[index + 1] - position)
                   <= np.linalg.norm(res.path[index] - position)):
                index += 1
            cuts.append(index)
        cuts[-1] = len(res.path) - 1
        return cuts

    cuts = {"l": walk(left_rec, left_res), "r": walk(right_rec, right_res)}
    film = Film()

    # --- 1. title -----------------------------------------------------------
    def title(fig, i, n):
        f = ease(i, n, up=0.18, down=0.12)
        fig.text(0.5, 0.60, "When is a stored human manoeuvre\nworth having?",
                 ha="center", va="center", color=INK, fontsize=38,
                 fontweight="bold", alpha=f, linespacing=1.25)
        fig.text(0.5, 0.33, "Teach-and-repeat crevice crossing for a rover "
                 "that cannot see what is on the other side",
                 ha="center", color=MUTED, fontsize=17, alpha=f)
        fig.text(0.5, 0.22, "Ayush Kaulgud  ·  UT Austin FRI, Space and "
                 "Robotics", ha="center", color=MUTED, fontsize=14, alpha=f)
    film.add(4.5, title)

    # --- 2. the hazard ------------------------------------------------------
    def hazard(fig, i, n):
        f = ease(i, n)
        ax = world_axes(fig)
        bv.frame_axes(ax, layout)
        bv.draw_truth(ax, layout, over_fog=False)
        ax.plot(*layout.start, marker="o", markersize=11, color=INK, zorder=5)
        ax.annotate("start", layout.start, xytext=(14, -4),
                    textcoords="offset points", color=INK, fontsize=14)
        ax.plot(*layout.goal, marker="*", markersize=19, color=INK, zorder=5)
        ax.annotate("goal", layout.goal, xytext=(14, 0),
                    textcoords="offset points", color=INK, fontsize=14)
        if i > 0.35 * n:
            ax.annotate("this opening is a dead end", (roof.cx, roof.cy),
                        xytext=(0, 26), textcoords="offset points",
                        ha="center", color=RED, fontsize=15,
                        fontweight="bold", zorder=6)
        for ax_ in (ax,):
            ax_.set_alpha(f)
        caption(fig, "A crevice with two ways through. One of them closes.",
                "You can see that. The rover cannot: the roof that makes it a "
                "dead end sits 4.7 m past the crack, and the sensor reaches "
                "3 m.", fade=f)
    film.add(7.0, hazard)

    # --- 3. the drive -------------------------------------------------------
    scans = max(len(left_rec.frames), len(right_rec.frames))
    per_scan = 5

    def drive(fig, i, n):
        f = ease(i, n, up=0.04, down=0.05)
        step = min(scans - 1, i // per_scan)
        axes = [fig.add_axes((0.03, 0.26, 0.455, 0.66)),
                fig.add_axes((0.515, 0.26, 0.455, 0.66))]
        for ax, rec, res, key, name, colour, star in (
                (axes[0], left_rec, left_res, "l", "nothing stored", TEAL, None),
                (axes[1], right_rec, right_res, "r", "guided by a prior visit",
                 OCHRE, guide)):
            bv.frame_axes(ax, layout)
            bv.draw_truth(ax, layout)
            s = min(step, len(rec.frames) - 1)
            pos, grid = rec.frames[s]
            bv.draw_belief(ax, layout, grid, DEFAULT_RESOLUTION_M)
            bv.sensor_ring(ax, pos, HORIZON, INK)
            trail = res.path[:cuts[key][s] + 1]
            if len(trail) > 1:
                ax.plot(trail[:, 0], trail[:, 1], color=colour, linewidth=2.6,
                        zorder=3)
            ax.plot(pos[0], pos[1], marker="o", markersize=9, color=colour,
                    markeredgecolor=PAPER, markeredgewidth=1.6, zorder=5)
            if star is not None:
                ax.plot(star[0, 0], star[0, 1], marker="*", markersize=18,
                        color=OCHRE, markeredgecolor=PAPER,
                        markeredgewidth=1.2, zorder=5)
            ax.plot(*layout.goal, marker="*", markersize=15, color=INK,
                    zorder=5)
            driven = (float(np.sum(np.linalg.norm(np.diff(trail, axis=0),
                                                  axis=1)))
                      if len(trail) > 1 else 0.0)
            ax.set_title(f"{name}   ·   {driven:4.1f} m driven", loc="left",
                         color=INK, fontsize=15, fontweight="bold", pad=8)
        caption(fig, "Same world, same sensor. One of them was told which way "
                "through.",
                "The stored manoeuvre is a single waypoint. It is added as a "
                "cost to cells the planner already judged passable, so it "
                "reranks routes and never opens a wall.", fade=f)
    film.add(per_scan * scans / FPS + 2.0, drive)

    # --- 4. why range does not fix it --------------------------------------
    def why(fig, i, n):
        f = ease(i, n)
        ax = world_axes(fig)
        bv.frame_axes(ax, layout)
        bv.draw_truth(ax, layout)
        bv.draw_belief(ax, layout, commit_grid, DEFAULT_RESOLUTION_M)
        bv.sensor_ring(ax, commit_pos, HORIZON, INK)
        ax.plot(left_res.path[:, 0], left_res.path[:, 1], color=TEAL,
                linewidth=2.2, alpha=0.35, zorder=3)
        ax.annotate("roof: not one cell sensed", (roof.cx, roof.cy),
                    xytext=(0, 24), textcoords="offset points", ha="center",
                    color=RED, fontsize=15, fontweight="bold", zorder=6)
        for neck, _ in barrier.necks:
            gx = barrier.cx + neck
            reach = float(np.hypot(gx - commit_pos[0],
                                   barrier.cy - commit_pos[1]))
            inside = reach <= HORIZON
            ax.annotate(f"{reach:.1f} m\n{'in range' if inside else 'UNSEEN'}",
                        (gx, barrier.cy), xytext=(0, -62),
                        textcoords="offset points", ha="center",
                        color=INK if inside else RED, fontsize=13,
                        fontweight="normal" if inside else "bold", zorder=7,
                        bbox=dict(boxstyle="round,pad=0.3", facecolor=PAPER,
                                  edgecolor="none", alpha=0.9))
        caption(fig, "The rover does not pick the wrong way. It picks the "
                "only way it can see.",
                "Belief at the last scan before it commits. 4% of the far "
                "side known, zero cells of the roof. A longer sensor does not "
                "fix this: the pocket rate is flat at 50, 60 and 46% across "
                "3, 5 and 8 m.", fade=f)
    film.add(9.0, why)

    # --- 5. the ceiling -----------------------------------------------------
    pair = make_pair(np.random.default_rng(7))
    pair_data = []
    for lay, side in zip(pair, (-1.0, 1.0)):
        rec, res = bv.run(lay, HORIZON, None)
        pair_data.append((lay, side, *rec.at_commit(lay)))

    def ceiling(fig, i, n):
        f = ease(i, n)
        for k, (lay, side, pos, grid) in enumerate(pair_data):
            ax = fig.add_axes((0.045 + k * 0.48, 0.28, 0.43, 0.63))
            bv.frame_axes(ax, lay)
            bv.draw_truth(ax, lay)
            bv.draw_belief(ax, lay, grid, DEFAULT_RESOLUTION_M)
            bv.sensor_ring(ax, pos, HORIZON, INK)
            r = bv.roof_of(lay)
            ax.annotate("dead end", (r.cx, r.cy), xytext=(0, 0),
                        textcoords="offset points", ha="center", va="center",
                        color=RED, fontsize=13, fontweight="bold", zorder=6)
            _, bar = barrier_of(lay)
            good = bar.cx + min(bar.necks,
                                key=lambda t: abs(np.sign(t[0]) - side))[0]
            ax.annotate("", xy=(good, bar.cy + 1.6), xytext=(good, bar.cy - 1.2),
                        arrowprops=dict(arrowstyle="-|>", color=TEAL, lw=2.0,
                                        shrinkA=0, shrinkB=0), zorder=6)
            ax.plot(*lay.goal, marker="*", markersize=13, color=INK, zorder=5)
            ax.set_title(f"world {'AB'[k]}", loc="center", color=INK,
                         fontsize=15, fontweight="bold", pad=8)
        caption(fig, "Two worlds the rover cannot tell apart, with opposite "
                "right answers.",
                "At the moment it commits, the believed grids are identical: "
                "0 of 28,000 cells differ. Any rule that reads the belief "
                "answers the same in both. 50% is a ceiling, not a "
                "measurement.", fade=f)
    film.add(10.0, ceiling)

    # --- 6. what else supplies the bit --------------------------------------
    def orbital(fig, i, n):
        f = ease(i, n)
        ax = fig.add_axes((0.10, 0.34, 0.80, 0.55))
        ax.set_facecolor(PAPER)
        names = ["sensor\nonly", "+ orbital map\nas a cost",
                 "+ orbital map\nas a keep-out", "perfect\nknowledge"]
        vals = [7, 22, 13, 24]
        cols = [MUTED, TEAL, OCHRE, INK]
        grow = min(1.0, (i / n) * 2.2)
        ax.bar(names, [v * grow for v in vals], color=cols, width=0.56,
               zorder=3)
        for x, v in enumerate(vals):
            if grow > 0.75:
                ax.text(x, v * grow + 0.7, f"{v}/24", ha="center", color=INK,
                        fontsize=15, fontweight="bold")
        ax.set_ylim(0, 27)
        ax.set_ylabel("worlds reached, of 24", fontsize=13, color=MUTED)
        ax.tick_params(labelsize=13, colors=MUTED)
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", color="#ded6c8", linewidth=0.8, zorder=0)
        ax.set_axisbelow(True)
        caption(fig, "A human is not the only source of the missing bit.",
                "Against soft ground no sensor can report, an orbital map "
                "wrong about half the ground closes 88% of the gap. The same "
                "map asserted as a keep-out reached 0 of 48 at fine "
                "resolution.", fade=f)
    film.add(9.0, orbital)

    # --- 7. the rule --------------------------------------------------------
    def rule(fig, i, n):
        f = ease(i, n, up=0.10, down=0.16)
        fig.text(0.5, 0.80, "A stored human manoeuvre is worth keeping only "
                 "where the\ndeciding fact is hidden from the rover and "
                 "recoverable by nobody else.",
                 ha="center", va="top", color=INK, fontsize=24,
                 fontweight="bold", alpha=f, linespacing=1.4)
        lines = [
            ("Let autonomy run", "when a wrong guess costs distance."),
            ("Call a human", "when a wrong guess cannot be undone."),
            ("Watch registration", "an unregistered prior is the dangerous "
             "case, not the useless one."),
            ("Never threshold", "give autonomy a cost surface, never a "
             "keep-out map."),
        ]
        for k, (head, tail) in enumerate(lines):
            y = 0.50 - k * 0.095
            step = min(1.0, max(0.0, (i / n) * 4.4 - k * 0.7))
            fig.text(0.135, y, f"{k + 1}.", color=OCHRE, fontsize=17,
                     fontweight="bold", alpha=f * step)
            fig.text(0.168, y, head, color=INK, fontsize=17,
                     fontweight="bold", alpha=f * step)
            fig.text(0.375, y, tail, color=MUTED, fontsize=16,
                     alpha=f * step)
        fig.text(0.5, 0.07, "7,082 simulated drives  ·  99 regression tests  "
                 "·  four claims withdrawn along the way",
                 ha="center", color=MUTED, fontsize=13, alpha=f)
    film.add(10.0, rule)

    return film


def main() -> int:
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "results/crevice/demo.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)

    layout, viable = bv.pick_world(bv.WORLD_SEED)
    film = build(layout, viable)
    total = film.total
    print(f"{total} frames, {total / FPS:.1f} s at {FPS} fps")

    fig = plt.figure(figsize=(W, H), dpi=100)
    fig.set_facecolor(PAPER)

    def render(i: int):
        fig.clear()
        fig.set_facecolor(PAPER)
        film.draw(i, fig)
        if i % 120 == 0:
            print(f"  frame {i}/{total}", flush=True)
        return []

    anim = animation.FuncAnimation(fig, render, frames=total, interval=1000 / FPS)
    anim.save(out, writer=animation.FFMpegWriter(
        fps=FPS, bitrate=4200, codec="libx264",
        extra_args=["-pix_fmt", "yuv420p", "-preset", "medium"]),
        savefig_kwargs={"facecolor": PAPER})
    plt.close(fig)
    print(f"wrote {out} ({out.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
