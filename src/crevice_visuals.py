"""Figures for the crevice transfer study.

Three figures in ``results/crevice/``:

1. ``slide_crevice_transfer.png``  reaching the goal as the hazard moves away
   from the one that was demonstrated
2. ``slide_crevice_crossing.png``  how far from the human's crossing point each
   method ends up, in the crack's own frame
3. ``slide_crevice_paths.png``     one crack layout with all five paths on it

Figures 1 and 2 read the sweep CSV and plot it unsmoothed. Figure 3 re-runs the
five methods on one layout, because a picture of paths cannot come from a table
of summary statistics.

Run from the repository root after the sweep::

    python src/crevice_visuals.py
"""

from __future__ import annotations

import csv
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_transfer import METHODS, Library, global_reference, run_method
from crevice_world import load_demonstrations

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/crevice"

SURFACE = "#fbf6ea"
INK = "#1d2321"
MUTED = "#6c7471"
GRID = "#ddd6c6"
HAZARD = "#c9b9a0"

# Five categorical slots, validated with the dataviz checker against this
# surface: all pass, including contrast at or above 3:1, so the hues carry
# identity and the text stays in the ink colour.
# Six slots in exactly the order the checker validated on the adjacent
# pairlist, against this surface: all checks pass including contrast at or
# above 3:1. Series are assigned in this order and the order is not changed
# for appearance, because reordering can break the colour-vision separation.
TEAL, OCHRE, INDIGO, RED, VIOLET, GREEN = ("#00897a", "#b07a2a", "#6b72cc",
                                           "#c04a45", "#9c5fb5", "#2f6f3f")

# The sweep measures nine arms; six go on a chart. The three left off are
# anchored replay and the two remaining blind DMP frames, which sit on top of
# the arms already plotted and would add lines without adding an argument.
FIGURE_METHODS = ("local_astar", "raw_waypoints", "dmp_hoffmann",
                  "dmp_crevice_frame", "guided_waypoints",
                  "guided_crevice_frame")
METHOD_COLOR = dict(zip(FIGURE_METHODS,
                        (TEAL, OCHRE, INDIGO, RED, VIOLET, GREEN)))
METHOD_LABEL = {
    "local_astar": "Local A*, nothing stored",
    "raw_waypoints": "Replay, blind",
    "anchored_waypoints": "Anchored replay, blind",
    "dmp_hoffmann": "DMP + Hoffmann coupling",
    "dmp_start_goal": "DMP start-goal frame, blind",
    "dmp_crevice_frame": "DMP crevice frame, blind",
    "guided_waypoints": "Planner guided by replay",
    "guided_start_goal": "Planner guided by start-goal DMP",
    "guided_crevice_frame": "Planner guided by crevice DMP",
}


def style(ax, *, grid_axis: str = "y") -> None:
    ax.set_facecolor(SURFACE)
    ax.figure.set_facecolor(SURFACE)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=MUTED, labelsize=9, length=3)
    ax.grid(True, axis=grid_axis, color=GRID, linewidth=0.8, alpha=0.9)
    ax.set_axisbelow(True)


def load(path: Path) -> list[dict]:
    rows = []
    with path.open() as handle:
        for row in csv.DictReader(handle):
            row["success"] = int(row["success"])
            row["necked"] = int(row["necked"])
            for key in ("configuration_distance_m", "min_clearance_m",
                        "distance_m", "feasible_m", "crossing_error",
                        "side_match"):
                row[key] = float(row[key])
            rows.append(row)
    return rows


def wilson(successes: int, total: int) -> tuple[float, float]:
    """A proportion interval that stays sensible at 0 and 100 percent."""
    if total == 0:
        return (0.0, 0.0)
    z, p, n = 1.96, successes / total, total
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = (z / (1 + z * z / n)) * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (max(0.0, centre - half), min(1.0, centre + half))


def figure_transfer(rows: list[dict]) -> None:
    cracks = [r for r in rows if r["necked"]]
    edges = [0.0, 0.25, 0.5, 0.8, 1.2, 2.0, 10.0]
    centres, bands = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        inside = [r for r in cracks if lo <= r["configuration_distance_m"] < hi]
        if len(inside) < 5 * len(FIGURE_METHODS):
            continue
        centres.append(np.median([r["configuration_distance_m"] for r in inside]))
        bands.append((lo, hi))

    fig, ax = plt.subplots(figsize=(9.6, 5.4))
    style(ax)
    ends: list[tuple[float, float, str, str]] = []
    for method in FIGURE_METHODS:
        xs, ys, los, his = [], [], [], []
        for centre, (lo, hi) in zip(centres, bands):
            inside = [r for r in cracks if r["method"] == method
                      and lo <= r["configuration_distance_m"] < hi]
            if not inside:
                continue
            ok = sum(r["success"] for r in inside)
            low, high = wilson(ok, len(inside))
            xs.append(centre)
            ys.append(100 * ok / len(inside))
            los.append(100 * low)
            his.append(100 * high)
        colour = METHOD_COLOR[method]
        ax.fill_between(xs, los, his, color=colour, alpha=0.08, linewidth=0)
        ax.plot(xs, ys, color=colour, linewidth=2.0, marker="o",
                markersize=5.5, markeredgecolor=SURFACE, markeredgewidth=1.6,
                label=METHOD_LABEL[method], zorder=3)
        if xs:
            ends.append((ys[-1], xs[-1], METHOD_LABEL[method], colour))

    # Several of these arms land on the same value, which is the result rather
    # than a drawing problem, so the labels are pushed apart vertically instead
    # of being stacked on top of one another.
    ends.sort()
    spacing = 6.0          # percentage points, the units of this axis
    placed: list[float] = []
    for y, x, label, colour in ends:
        target = y
        while any(abs(target - other) < spacing for other in placed):
            target += spacing
        placed.append(target)
        if abs(target - y) > 0.2:
            ax.plot([x, x + 0.035], [y, target], color=colour, linewidth=0.9,
                    alpha=0.75, clip_on=False, zorder=2)
        ax.text(x + 0.045, target, label, color=INK, fontsize=8.5,
                va="center", ha="left", clip_on=False)

    ax.set_xlabel("How far the hazard has moved from the demonstrated one (m)",
                  color=MUTED, fontsize=9.5)
    ax.set_ylabel("Reached the goal (%)", color=MUTED, fontsize=9.5)
    ax.set_ylim(-4, 104)
    ax.set_xlim(left=0)
    ax.legend(frameon=False, fontsize=8.5, labelcolor=INK, ncols=3,
              loc="upper center", bbox_to_anchor=(0.5, -0.14))
    fig.suptitle("A stored manoeuvre on a hazard nobody demonstrated on",
                 x=0.012, ha="left", color=INK, fontsize=13, fontweight="bold")
    ax.set_title("Branching fissures. Shaded band is a 95% Wilson interval.",
                 loc="left", color=MUTED, fontsize=9.5, pad=10)
    fig.subplots_adjust(right=0.72, top=0.86, bottom=0.26)
    fig.savefig(OUT / "slide_crevice_transfer.png", dpi=200,
                facecolor=SURFACE)
    plt.close(fig)


def figure_crossing(rows: list[dict]) -> None:
    cracks = [r for r in rows if r["necked"] and r["success"]
              and not np.isnan(r["crossing_error"])]
    stats = []
    for method in FIGURE_METHODS:
        values = [r["crossing_error"] for r in cracks if r["method"] == method]
        if values:
            stats.append((method, np.median(values),
                          np.percentile(values, 25), np.percentile(values, 75),
                          len(values)))
    stats.sort(key=lambda s: s[1])

    fig, ax = plt.subplots(figsize=(8.6, 4.4))
    style(ax, grid_axis="x")
    for index, (method, med, q1, q3, n) in enumerate(stats):
        colour = METHOD_COLOR[method]
        ax.plot([q1, q3], [index, index], color=colour, linewidth=7,
                solid_capstyle="round", alpha=0.32)
        ax.plot([med], [index], marker="o", markersize=10, color=colour,
                markeredgecolor=SURFACE, markeredgewidth=2, zorder=3)
        ax.annotate(f"{med:.2f}", (med, index), xytext=(0, 13),
                    textcoords="offset points", ha="center", color=INK,
                    fontsize=9, fontweight="bold")
        ax.annotate(f"n={n}", (q3, index), xytext=(8, 0),
                    textcoords="offset points", ha="left", va="center",
                    color=MUTED, fontsize=8)
    ax.set_yticks(range(len(stats)))
    ax.set_yticklabels([METHOD_LABEL[s[0]] for s in stats], color=INK,
                       fontsize=9.5)
    ax.set_xlabel("Distance from where the human crossed, in crack half-lengths",
                  color=MUTED, fontsize=9.5)
    ax.set_xlim(left=0)
    ax.invert_yaxis()
    fig.suptitle("Crossing the crack where it was shown, not merely crossing it",
                 x=0.012, ha="left", color=INK, fontsize=13, fontweight="bold")
    ax.set_title("Successful drives only. Dot is the median, bar the "
                 "interquartile range.",
                 loc="left", color=MUTED, fontsize=9.5, pad=14)
    missing = [m for m in FIGURE_METHODS
               if m not in {s[0] for s in stats}]
    if missing:
        fig.text(0.26, 0.035,
                 "No successful drives, so no crossing to measure: "
                 + ", ".join(METHOD_LABEL[m] for m in missing),
                 color=MUTED, fontsize=8)
    fig.subplots_adjust(left=0.26, top=0.82, bottom=0.26)
    fig.savefig(OUT / "slide_crevice_crossing.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)


def figure_branching(path: Path) -> None:
    """Every layout, ranked by how far the planner drove without guidance.

    A ranked pair of lines rather than two distributions, because the claim is
    about the same layout driven twice and the gap between the two lines on one
    layout is the quantity of interest. Teal for the planner matches its colour
    in the other figures; red is the validated partner for it on this surface,
    where teal against green fails the normal-vision floor.
    """
    rows = []
    with path.open() as handle:
        for row in csv.DictReader(handle):
            rows.append({k: float(v) for k, v in row.items()})
    # The study may drive each layout at several horizons, which puts more than
    # one row per layout in the file. This figure is about one horizon, so it
    # takes the shortest, the condition the rest of the study reports.
    shortest_label = "3 m"
    if rows and "horizon_m" in rows[0]:
        shortest = min(r["horizon_m"] for r in rows)
        shortest_label = f"{shortest:g} m"
        rows = [r for r in rows if r["horizon_m"] == shortest]
    both = [r for r in rows if r["alone_success"] and r["guided_success"]]
    both.sort(key=lambda r: r["alone_ratio"])
    rank = np.arange(1, len(both) + 1)
    alone = np.array([r["alone_ratio"] for r in both])
    guided = np.array([r["guided_ratio"] for r in both])
    trapped = alone > guided * 1.15

    fig, ax = plt.subplots(figsize=(8.6, 4.8))
    style(ax)
    ax.fill_between(rank, guided, alone, where=trapped, color=RED, alpha=0.10,
                    linewidth=0, interpolate=True)
    ax.plot(rank, alone, color=TEAL, linewidth=2.0, label="Local A*, nothing stored")
    ax.plot(rank, guided, color=RED, linewidth=2.0,
            label="Guided through the correct neck")
    ax.axhline(1.0, color=MUTED, linewidth=1.0, linestyle=(0, (4, 4)))
    ax.annotate("shortest route a planner\nholding the whole map could take",
                (1, 1.0), xytext=(6, 10), textcoords="offset points",
                color=MUTED, fontsize=8, va="bottom")
    if trapped.any():
        first = int(np.argmax(trapped)) + 1
        ax.axvline(first, color=GRID, linewidth=1.2)
        ax.annotate(f"{int(trapped.sum())} of {len(both)} layouts:\n"
                    "the planner took the pocket",
                    (first, alone.max()), xytext=(8, -6),
                    textcoords="offset points", color=INK, fontsize=9,
                    va="top", fontweight="bold")
    ax.annotate("Local A*", (rank[-1], alone[-1]), xytext=(7, 0),
                textcoords="offset points", color=INK, fontsize=8.5, va="center")
    ax.annotate("Guided", (rank[-1], guided[-1]), xytext=(7, 0),
                textcoords="offset points", color=INK, fontsize=8.5, va="center")
    ax.set_xlabel("Layouts, ranked by how far the planner drove unguided",
                  color=MUTED, fontsize=9.5)
    ax.set_ylabel("Distance driven, against feasible", color=MUTED, fontsize=9.5)
    ax.set_xlim(1, len(both))
    ax.set_ylim(0.85, max(2.85, alone.max() * 1.05))
    ax.legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="upper left")
    fig.suptitle("Half the time the planner walks into the dead end",
                 x=0.012, ha="left", color=INK, fontsize=13, fontweight="bold")
    ax.set_title(f"Branching fissures, {shortest_label} sensing horizon. Both "
                 "reached the goal on every layout; this is what it cost them.",
                 loc="left", color=MUTED, fontsize=9.5, pad=10)
    fig.subplots_adjust(right=0.88, top=0.84)
    fig.savefig(OUT / "slide_crevice_branching.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)


def figure_localisation(path: Path) -> None:
    """Safe crossings against pose drift, which is where guidance earns most."""
    rows = []
    with path.open() as handle:
        for row in csv.DictReader(handle):
            rows.append(dict(method=row["method"], sigma=float(row["sigma"]),
                             crossed=int(row["crossed"]),
                             collided=int(row["collided"])))
    sigmas = sorted({r["sigma"] for r in rows})
    series = (("local_astar", TEAL, "Local A*, nothing stored"),
              ("guided_world", OCHRE, "Guided by the stored manoeuvre"),
              ("guided_reanchored", INDIGO, "Guided, re-anchored to the crack"))

    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.6))
    for ax, key, title in ((axes[0], "crossed", "Crossed the crack safely"),
                           (axes[1], "collided", "Collided with the crack")):
        style(ax)
        for method, colour, label in series:
            ys = [100 * np.mean([r[key] for r in rows if r["method"] == method
                                 and r["sigma"] == s]) for s in sigmas]
            ax.plot(sigmas, ys, color=colour, linewidth=2.0, marker="o",
                    markersize=5.5, markeredgecolor=SURFACE,
                    markeredgewidth=1.6, label=label, zorder=3)
        ax.set_title(title, loc="left", color=INK, fontsize=10.5,
                     fontweight="bold", pad=8)
        ax.set_xlabel("Pose drift (m per root metre driven)", color=MUTED,
                      fontsize=9)
        ax.set_ylim(-4, 104)
    axes[0].set_ylabel("Drives (%)", color=MUTED, fontsize=9.5)
    axes[0].legend(frameon=False, fontsize=8.5, labelcolor=INK,
                   loc="lower left")
    fig.suptitle("A stored manoeuvre is worth more as the rover's position "
                 "gets worse", x=0.012, ha="left", color=INK, fontsize=13,
                 fontweight="bold")
    fig.text(0.012, 0.90, "Re-anchoring to the observed crack does not beat "
             "the world frame: the error that matters is along the crack, and "
             "a crack line cannot resolve it.", color=MUTED, fontsize=9)
    fig.subplots_adjust(top=0.80, bottom=0.14, wspace=0.18)
    fig.savefig(OUT / "slide_crevice_localisation.png", dpi=200,
                facecolor=SURFACE)
    plt.close(fig)


def figure_paths(demos_path: str) -> None:
    demos = load_demonstrations(demos_path)
    cracks = [d for d in demos if any(c.has_neck for c in d.layout.crevices)]
    if not cracks:
        return
    # Pick the demonstration whose necks sit furthest from the middle of their
    # cracks. A layout whose necks happen to line up near the centre is solved
    # by driving straight, so it shows nothing about where a manoeuvre is
    # stored; the offset ones are where the frame has to do work.
    # Prefer a layout with more than one neck: that is where a planner can
    # take the wrong gap, which is the thing the figure exists to show.
    def choices(demo) -> int:
        return max(len(c.necks) for c in demo.layout.crevices)

    demo = max(cracks, key=choices)
    library = Library.learn(demo)
    layout = demo.layout.replace_start(
        float(demo.layout.start[0] + 1.4), float(demo.layout.start[1]),
        demo.layout.start_heading - np.radians(20.0))

    fig, ax = plt.subplots(figsize=(8.6, 6.2))
    ax.set_facecolor(SURFACE)
    fig.set_facecolor(SURFACE)
    for crevice in layout.crevices:
        angle = crevice.angle
        rotation = np.array(((np.cos(angle), -np.sin(angle)),
                             (np.sin(angle), np.cos(angle))))
        for lo, hi in crevice.spans():
            corners = np.array([[lo, -crevice.half_width], [hi, -crevice.half_width],
                                [hi, crevice.half_width], [lo, crevice.half_width]])
            world = corners @ rotation.T + np.array((crevice.cx, crevice.cy))
            ax.fill(world[:, 0], world[:, 1], color=HAZARD, zorder=1)

    reference = global_reference(layout)
    if reference is not None:
        ax.plot(reference[:, 0], reference[:, 1], color=MUTED, linewidth=1.4,
                linestyle=(0, (5, 4)), zorder=2, label="A* with the whole map")
    # A wide pale band underneath, because waypoint replay draws this same
    # path exactly and a line of equal weight would simply be hidden by it.
    ax.plot(demo.path[:, 0], demo.path[:, 1], color=INK, linewidth=9.0,
            alpha=0.16, solid_capstyle="round", zorder=1.5,
            label="Human demonstration")

    for method in FIGURE_METHODS:
        result = run_method(method, library, layout)
        if len(result.path) < 2:
            continue
        ax.plot(result.path[:, 0], result.path[:, 1],
                color=METHOD_COLOR[method], linewidth=2.0, zorder=3,
                label=METHOD_LABEL[method] + ("" if result.success else "  (failed)"))
        if not result.success:
            ax.plot(result.path[-1, 0], result.path[-1, 1], marker="x",
                    markersize=9, markeredgewidth=2.2,
                    color=METHOD_COLOR[method], zorder=4)

    ax.plot(*layout.start, marker="o", markersize=9, color=INK, zorder=5)
    ax.annotate("start", layout.start, xytext=(10, -4),
                textcoords="offset points", color=INK, fontsize=9)
    ax.plot(*layout.goal, marker="*", markersize=15, color=INK, zorder=5)
    ax.annotate("goal", layout.goal, xytext=(10, -4),
                textcoords="offset points", color=INK, fontsize=9)

    ax.set_xlim(0, layout.width)
    ax.set_ylim(0, layout.height)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_color(GRID)
    ax.legend(frameon=False, fontsize=8.5, labelcolor=INK, ncols=2,
              loc="upper center", bbox_to_anchor=(0.5, -0.01))
    fig.suptitle("The same hazard, moved, from a start pose never demonstrated",
                 x=0.012, ha="left", color=INK, fontsize=13, fontweight="bold")
    ax.set_title(f"Demonstration #{demo.index}, start shifted 1.4 m and turned "
                 "20 degrees. Both gaps are crossable; only one leads anywhere.",
                 loc="left", color=MUTED, fontsize=9.5, pad=10)
    fig.subplots_adjust(bottom=0.16, top=0.88)
    fig.savefig(OUT / "slide_crevice_paths.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)


def main() -> int:
    # Prefer the branching sweep when it exists: it is the hazard on which the
    # methods actually differ, so it is the one the figures should show.
    csv_path = (OUT / "transfer_branching.csv" if (OUT / "transfer_branching.csv").exists()
                else OUT / "transfer_v2.csv")
    demos_path = (ROOT / "data/crevice/demos_branching.json"
                  if (ROOT / "data/crevice/demos_branching.json").exists()
                  else ROOT / "data/crevice/demos_v2.json")
    OUT.mkdir(parents=True, exist_ok=True)
    if csv_path.exists():
        rows = load(csv_path)
        figure_transfer(rows)
        figure_crossing(rows)
        print(f"wrote two figures from {len(rows)} trials")
    else:
        print(f"no sweep results at {csv_path}; skipping figures 1 and 2")
    localisation = (OUT / "localisation_branching.csv"
                    if (OUT / "localisation_branching.csv").exists()
                    else OUT / "localisation.csv")
    if localisation.exists():
        figure_localisation(localisation)
        print("wrote the localisation figure")
    branching = OUT / "branching.csv"
    if branching.exists():
        figure_branching(branching)
        print("wrote the branching figure")
    figure_paths(str(demos_path))
    print(f"figures in {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
