"""Print-ready figures for the IEEE final report.

The slide figures in crevice_*_visuals.py are built for a 1920 px projector:
cream surface, a bold title baked into the image, large type. None of that
survives reduction to a 3.4 in journal column, and the baked-in titles would
duplicate the LaTeX captions.

This module rebuilds the two figures the paper needs, on white, at column
width, with type sized so that it is legible at print scale, and with the
titles left out so the captions carry them.

    figs/fig_belief.pdf         what the rover knows when it commits
    figs/fig_substitution.pdf   stored knowledge against sensing range

Usage:
    python src/paper_figures.py [outdir]
"""

from __future__ import annotations

import csv
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import crevice_belief_visuals as bv
from crevice_planners import DEFAULT_RESOLUTION_M, UNKNOWN
from crevice_retrieval_study import barrier_of, gap_waypoint

ROOT = Path(__file__).resolve().parents[1]

# Print palette. Distinguishable in colour and, because the two series also
# differ in dash pattern and marker, in greyscale and for colour-blind readers.
INK = "#1a1a1a"
MUTED = "#5a5a5a"
TEAL = "#126e82"
OCHRE = "#b3541e"
RED = "#b3241e"
FOG = "#3c4442"
PAPER = "#ffffff"


def use_print_style() -> None:
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["DejaVu Serif", "Times New Roman"],
        "font.size": 7.0,
        "axes.labelsize": 7.5,
        "axes.titlesize": 7.5,
        "xtick.labelsize": 7.0,
        "ytick.labelsize": 7.0,
        "legend.fontsize": 6.8,
        "axes.linewidth": 0.6,
        "xtick.major.width": 0.6,
        "ytick.major.width": 0.6,
        "lines.linewidth": 1.4,
        "savefig.facecolor": PAPER,
        "figure.facecolor": PAPER,
        "pdf.fonttype": 42,
    })


# ------------------------------------------------------- figure: the belief

def figure_belief(outdir: Path) -> None:
    """Belief at the last scan before the first crossing, column width."""
    layout, viable = bv.pick_world(bv.WORLD_SEED)
    _, barrier = barrier_of(layout)
    horizon = 3.0
    guide = gap_waypoint(layout, float(viable))

    unguided_rec, unguided = bv.run(layout, horizon, None)
    _, guided = bv.run(layout, horizon, guide)
    pos, grid = unguided_rec.at_commit(layout)

    # Paint the fog on white. The slide version uses a near-black fog, which
    # eats toner and swallows the legend at column width; a mid grey keeps the
    # sensed/unsensed contrast while staying readable in print and greyscale.
    bv.SURFACE = PAPER
    bv.FOG = "#8d9794"
    bv.INK = INK

    fig, ax = plt.subplots(figsize=(3.4, 2.5))
    bv.frame_axes(ax, layout)
    ax.set_facecolor(PAPER)
    bv.draw_truth(ax, layout)
    bv.draw_belief(ax, layout, grid, DEFAULT_RESOLUTION_M)
    bv.sensor_ring(ax, pos, horizon, INK)

    ax.plot(unguided.path[:, 0], unguided.path[:, 1], color=TEAL,
            linewidth=1.5, zorder=3, label="nothing stored")
    ax.plot(guided.path[:, 0], guided.path[:, 1], color=OCHRE,
            linewidth=1.5, linestyle=(0, (5, 2)), zorder=3,
            label="guided by a prior visit")
    ax.plot(guide[0, 0], guide[0, 1], marker="*", markersize=9, color=OCHRE,
            markeredgecolor=PAPER, markeredgewidth=0.7, zorder=5,
            label="the whole stored manoeuvre")

    ax.plot(*layout.start, marker="o", markersize=4, color=INK, zorder=5)
    ax.annotate("start", layout.start, xytext=(5, -1),
                textcoords="offset points", color=INK, fontsize=6.4)
    ax.plot(*layout.goal, marker="*", markersize=7, color=INK, zorder=5)
    ax.annotate("goal", layout.goal, xytext=(5, 0),
                textcoords="offset points", color=INK, fontsize=6.4)

    roof = bv.roof_of(layout)
    ax.annotate("roof: never sensed", (roof.cx, roof.cy), xytext=(0, 14),
                textcoords="offset points", ha="center", color=RED,
                fontsize=6.4, fontweight="bold", zorder=6)

    for neck, _ in barrier.necks:
        gx = barrier.cx + neck
        reach = float(np.hypot(gx - pos[0], barrier.cy - pos[1]))
        inside = reach <= horizon
        ax.annotate(f"{reach:.1f} m\n{'in range' if inside else 'UNSEEN'}",
                    (gx, barrier.cy), xytext=(0, -27),
                    textcoords="offset points", ha="center",
                    color=INK if inside else RED, fontsize=6.2,
                    fontweight="normal" if inside else "bold", zorder=7,
                    bbox=dict(boxstyle="round,pad=0.18", facecolor=PAPER,
                              edgecolor="none", alpha=0.92))

    # Crop to the action. The world is 20x14 m but the drives and the hazard
    # occupy a sub-region, and the empty margin costs legibility at 3.4 in.
    xs = np.r_[unguided.path[:, 0], guided.path[:, 0],
               layout.start[0], layout.goal[0], roof.cx,
               pos[0] - horizon, pos[0] + horizon]
    ys = np.r_[unguided.path[:, 1], guided.path[:, 1],
               layout.start[1], layout.goal[1], roof.cy,
               pos[1] - horizon, pos[1] + horizon]
    set_crop(ax, xs, ys, layout, pad=1.6, aspect=3.4 / 2.5)

    # The legend goes under the axes: inside the frame it lands on fog and
    # becomes unreadable once the figure is reduced to a column.
    ax.legend(frameon=False, fontsize=6.2, labelcolor=INK,
              loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=2,
              handlelength=1.9, borderpad=0.15, labelspacing=0.3,
              columnspacing=1.2)
    fig.savefig(outdir / "fig_belief.pdf", bbox_inches="tight", pad_inches=0.01)
    plt.close(fig)

    known, roof_cells = bv.knowledge(layout, grid)
    print(f"  belief: {known:.0f}% of far side known, {roof_cells} roof cells, "
          f"unguided {unguided.distance_m:.1f} m vs guided "
          f"{guided.distance_m:.1f} m")


def set_crop(ax, xs, ys, layout, *, pad: float, aspect: float) -> None:
    """Crop to the content, then widen the short side to the figure's aspect.

    Equal-aspect axes keep whichever range is larger, so a crop taken straight
    from the content leaves a band of empty fog on one side. Matching the crop
    to the figure's own aspect removes it.
    """
    x0, x1 = float(xs.min()) - pad, float(xs.max()) + pad
    y0, y1 = float(ys.min()) - pad, float(ys.max()) + pad
    w, h = x1 - x0, y1 - y0
    if w / h < aspect:
        grow = (h * aspect - w) / 2.0
        x0, x1 = x0 - grow, x1 + grow
    else:
        grow = (w / aspect - h) / 2.0
        y0, y1 = y0 - grow, y1 + grow
    ax.set_xlim(max(0.0, x0), min(layout.width, x1))
    ax.set_ylim(max(0.0, y0), min(layout.height, y1))


# -------------------------------------------------- figure: the paired worlds

def figure_pair(outdir: Path) -> None:
    """Two worlds the rover cannot tell apart, with opposite right answers."""
    import numpy.random as npr

    from crevice_retrieval_study import make_pair

    bv.SURFACE = PAPER
    bv.FOG = "#8d9794"
    bv.INK = INK

    worlds = make_pair(npr.default_rng(7))
    horizon = 3.0

    fig, axes = plt.subplots(1, 2, figsize=(3.4, 2.05))
    grids, panels = [], []
    for ax, layout, viable, name in zip(axes, worlds, (-1.0, 1.0),
                                        ("world A", "world B")):
        rec, drive = bv.run(layout, horizon, None)
        pos, grid = rec.at_commit(layout)
        grids.append(np.array(grid))
        panels.append((ax, layout, viable, name, pos, grid, drive))

    # One crop for both panels. Cropping each to its own content would move
    # the two beliefs relative to the frame and quietly undo the point of the
    # figure, which is that they are the same picture.
    layout0 = panels[0][1]
    xs = np.r_[[p[4][0] for p in panels], layout0.start[0], layout0.goal[0],
               layout0.crevices[0].cx - 6.0, layout0.crevices[0].cx + 6.0]
    ys = np.r_[[p[4][1] for p in panels], layout0.start[1], layout0.goal[1],
               bv.roof_of(layout0).cy + 1.0]

    for ax, layout, viable, name, pos, grid, drive in panels:
        bv.frame_axes(ax, layout)
        ax.set_facecolor(PAPER)
        bv.draw_truth(ax, layout)
        bv.draw_belief(ax, layout, grid, DEFAULT_RESOLUTION_M)
        bv.sensor_ring(ax, pos, horizon, INK)

        roof = bv.roof_of(layout)
        ax.annotate("dead\nend", (roof.cx, roof.cy), xytext=(0, 0),
                    textcoords="offset points", ha="center", va="center",
                    color=RED, fontsize=5.6, fontweight="bold", zorder=6)
        # the opening that does lead through, which the belief cannot show
        _, barrier = barrier_of(layout)
        good = barrier.cx + min(barrier.necks,
                                key=lambda n: abs(np.sign(n[0]) - viable))[0]
        ax.annotate("", xy=(good, barrier.cy + 1.3), xytext=(good, barrier.cy - 1.0),
                    arrowprops=dict(arrowstyle="-|>", color=TEAL, lw=1.1,
                                    shrinkA=0, shrinkB=0), zorder=6)
        ax.annotate("way through", (good, barrier.cy + 1.4), xytext=(0, 2),
                    textcoords="offset points", ha="center", color=TEAL,
                    fontsize=5.6, fontweight="bold", zorder=6)

        ax.plot(*layout.goal, marker="*", markersize=6, color=INK, zorder=5)
        ax.plot(*layout.start, marker="o", markersize=3, color=INK, zorder=5)
        ax.set_title(name, fontsize=6.8, color=INK, pad=2.0)
        set_crop(ax, xs, ys, layout, pad=1.5, aspect=1.7 / 1.85)

    identical = bool(np.array_equal(grids[0], grids[1]))
    differing = int(np.count_nonzero(grids[0] != grids[1]))
    fig.subplots_adjust(wspace=0.06)
    fig.savefig(outdir / "fig_pair.pdf", bbox_inches="tight", pad_inches=0.01)
    plt.close(fig)
    print(f"  pair: believed grids identical at commit = {identical} "
          f"({differing} cells differ of {grids[0].size})")


# ------------------------------------------------- figure: the substitution

def figure_substitution(outdir: Path) -> None:
    """Median driving saved or lost against sensor horizon."""
    path = ROOT / "master_data/data/crevice/retrieval.csv"
    rows = list(csv.DictReader(open(path)))

    deltas: dict[tuple[str, float], list[float]] = defaultdict(list)
    for r in rows:
        v = r["distance_delta_vs_none_m"]
        if v in ("", "nan"):
            continue
        deltas[(r["arm"], float(r["sensor_range_m"]))].append(float(v))

    horizons = sorted({h for _, h in deltas})
    series = [("revisit", "a prior visit to this place", TEAL, "o", "-"),
              ("stale", "a hazard that looked alike", OCHRE, "s", (0, (5, 2)))]

    fig, ax = plt.subplots(figsize=(3.4, 2.1))
    for arm, label, colour, marker, dash in series:
        ys = [st.median(deltas[(arm, h)]) for h in horizons]
        ax.plot(horizons, ys, color=colour, marker=marker, markersize=3.6,
                linestyle=dash, label=label, zorder=3)
        for h, y in zip(horizons, ys):
            ax.annotate(f"{y:+.1f}", (h, y), xytext=(0, 5 if y > 0 else -11),
                        textcoords="offset points", ha="center",
                        fontsize=5.8, color=colour)

    ax.axhline(0.0, color=MUTED, linewidth=0.7, zorder=1)
    ax.annotate("no better than planning fresh", (horizons[-1], 0),
                xytext=(-2, 3), textcoords="offset points", ha="right",
                fontsize=5.8, color=MUTED)
    ax.set_xlabel("sensor horizon (m)")
    ax.set_ylabel("median driving vs unguided (m)")
    ax.set_xticks(horizons)
    ax.set_ylim(-14.5, 14.5)
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", color="#dddddd", linewidth=0.5, zorder=0)
    ax.set_axisbelow(True)
    ax.legend(frameon=False, loc="upper center", handlelength=2.2,
              borderpad=0.15, labelspacing=0.25, ncol=2, columnspacing=1.4,
              bbox_to_anchor=(0.5, -0.30))
    fig.tight_layout(pad=0.15)
    fig.savefig(outdir / "fig_substitution.pdf", bbox_inches="tight",
                pad_inches=0.01)
    plt.close(fig)

    for arm, label, *_ in series:
        vals = ", ".join(f"{st.median(deltas[(arm, h)]):+.2f}" for h in horizons)
        print(f"  {arm:8s} at {horizons}: {vals}")


def main() -> int:
    outdir = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "figs"
    outdir.mkdir(parents=True, exist_ok=True)
    use_print_style()
    print("building print figures")
    figure_substitution(outdir)
    figure_belief(outdir)
    figure_pair(outdir)
    print(f"wrote to {outdir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
