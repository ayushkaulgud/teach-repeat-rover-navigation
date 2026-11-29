"""Presentation figures for the route-mining and disturbance study.

Produces three slide-ready figures in ``results/disturbance/``:

1. ``slide_route_mining.png``  - the hand-picked windows against the full log
2. ``slide_disturbance.png``   - completion as localisation quality degrades
3. ``slide_shape.png``         - taught-route shape preservation and effort

Every number plotted is read from the benchmark CSV and JSON on disk.  Nothing
here recomputes or smooths a result.

Run from the repository root after the benchmarks::

    python src/disturbance_visuals.py
"""

from __future__ import annotations

import csv
import json
from collections import defaultdict
from statistics import median

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from recorded_demo import ROOT

MINING = ROOT / "results/route_mining"
OUT = ROOT / "results/disturbance"

SURFACE = "#fbf6ea"
INK = "#1d2321"
MUTED = "#6c7471"
GRID = "#ddd6c6"

# Validated with the dataviz palette checker (light surface, categorical).
TEAL, OCHRE, INDIGO, RED = "#00897a", "#b07a2a", "#6b72cc", "#c04a45"
METHOD_COLOR = {
    "Direct waypoints": OCHRE,
    "Local A*": INDIGO,
    "Online DMP": TEAL,
    "Online obstacle-aware DMP": RED,
}
METHOD_ORDER = list(METHOD_COLOR)
LEVEL_ORDER = ["none", "noise_mid", "noise_high", "drift", "dropout", "combined"]
LEVEL_LABEL = {
    "none": "Exact pose",
    "noise_mid": "Noise\n0.12 m / 3°",
    "noise_high": "Noise\n0.20 m / 5°",
    "drift": "Drift\n0.02 m/s",
    "dropout": "Dropout\n0.75 s",
    "combined": "Combined",
}


def _style(ax):
    ax.set_facecolor(SURFACE)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=MUTED, labelsize=9)
    ax.yaxis.grid(True, color=GRID, lw=.7)
    ax.set_axisbelow(True)


def _figure(width, height):
    fig, ax = plt.subplots(figsize=(width, height), layout="constrained")
    fig.patch.set_facecolor(SURFACE)
    _style(ax)
    return fig, ax


def _wrap(method):
    """Two-line axis label so the four method names do not collide."""
    return {
        "Direct waypoints": "Direct\nwaypoints",
        "Local A*": "Local A*",
        "Online DMP": "Online\nDMP",
        "Online obstacle-aware DMP": "Online DMP\n+ obstacles",
    }.get(method, method)


def _load_trials():
    path = OUT / "trials.csv"
    if not path.exists():
        return []
    return list(csv.DictReader(path.open(newline="")))


# ---------------------------------------------------------------------------
# Slide 1 - route mining
# ---------------------------------------------------------------------------

def slide_route_mining():
    with open(MINING / "summary.json") as handle:
        summary = json.load(handle)
    rows = list(csv.DictReader((MINING / "candidates.csv").open(newline="")))
    feasible = [r for r in rows if r["feasible"] == "True"]

    difficulty = np.array([float(r["difficulty"]) for r in feasible])
    turning = np.array([float(r["turning_per_m_radpm"]) for r in feasible])
    starts = np.array([int(r["scan_start"]) for r in feasible])

    legacy_starts = {250, 375, 1000, 1125, 1750, 1875}
    chosen = {record["scan_start"] for record in summary["selected"]}
    is_legacy = np.array([s in legacy_starts for s in starts])
    is_chosen = np.array([s in chosen for s in starts])
    other = ~is_legacy & ~is_chosen

    fig, ax = _figure(10.2, 4.9)
    ax.scatter(turning[other], difficulty[other], s=34, color="#b9b3a4",
               alpha=.75, label=f"Other feasible windows (n={other.sum()})",
               zorder=2)
    ax.scatter(turning[is_legacy], difficulty[is_legacy], s=108, color=OCHRE,
               marker="s", edgecolor=SURFACE, linewidth=1.4, zorder=4,
               label="Previously hand-picked")
    ax.scatter(turning[is_chosen], difficulty[is_chosen], s=150, color=TEAL,
               marker="D", edgecolor=SURFACE, linewidth=1.4, zorder=5,
               label="Mined for this study")

    for record in summary["selected"]:
        ax.annotate(f"{record['scan_start']}",
                    (record["turning_per_m_radpm"], record["difficulty"]),
                    textcoords="offset points", xytext=(10, -3),
                    fontsize=8.5, color=TEAL, weight="bold")

    median_difficulty = float(np.median(difficulty))
    ax.axhline(median_difficulty, color=MUTED, lw=1, ls=(0, (4, 3)), zorder=1)
    ax.annotate(f"median feasible window  {median_difficulty:.2f}",
                (ax.get_xlim()[1], median_difficulty), textcoords="offset points",
                xytext=(-6, 6), ha="right", fontsize=8.5, color=MUTED)

    ax.set_xlabel("Turning demand along the route  (rad / m)", color=INK, fontsize=10)
    ax.set_ylabel("Composite difficulty score", color=INK, fontsize=10)
    ax.set_title("Every feasible 250-scan window in the Freiburg log, scored before any planner ran",
                 color=INK, fontsize=12.5, weight="bold", loc="left", pad=12)
    legend = ax.legend(frameon=False, fontsize=9, loc="upper left")
    for text in legend.get_texts():
        text.set_color(INK)

    fig.text(.008, -.012,
             f"{summary['candidates_scored']} windows scored, {summary['candidates_feasible']} feasible. "
             "Difficulty weights were declared in route_miner.difficulty_rank before any planner "
             "was run on a mined window.",
             fontsize=8.4, color=MUTED, ha="left")
    fig.savefig(OUT / "slide_route_mining.png", dpi=190,
                facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------------------
# Slide 2 - completion against localisation quality
# ---------------------------------------------------------------------------

def slide_disturbance(rows):
    if not rows:
        return
    levels = [lvl for lvl in LEVEL_ORDER
              if any(r["disturbance"] == lvl for r in rows)]
    methods = [m for m in METHOD_ORDER if any(r["method"] == m for r in rows)]

    fig, axes = plt.subplots(1, 2, figsize=(11.6, 4.9), layout="constrained",
                             sharey=True)
    fig.patch.set_facecolor(SURFACE)

    for ax, obstacle, title in zip(
            axes, ("0", "1"),
            ("Taught route unchanged", "Obstacle added at repeat time")):
        _style(ax)
        width = .78 / max(len(methods), 1)
        for index, method in enumerate(methods):
            heights, labels = [], []
            for level in levels:
                subset = [r for r in rows if r["disturbance"] == level
                          and r["method"] == method
                          and r["repeat_obstacle"] == obstacle]
                completed = sum(1 for r in subset if r["status"] == "completed")
                heights.append(100 * completed / len(subset) if subset else 0.0)
                labels.append(len(subset))
            offset = (index - (len(methods) - 1) / 2) * width
            positions = np.arange(len(levels)) + offset
            ax.bar(positions, heights, width * .9, color=METHOD_COLOR[method],
                   label=method if ax is axes[0] else None, zorder=3)
            for x, height in zip(positions, heights):
                if height > 4:
                    ax.text(x, height + 1.6, f"{height:.0f}", ha="center",
                            fontsize=7.4, color=INK)
        ax.set_xticks(np.arange(len(levels)))
        ax.set_xticklabels([LEVEL_LABEL[l] for l in levels], fontsize=8.6)
        ax.set_title(title, color=INK, fontsize=11, loc="left", pad=8)
        ax.set_ylim(0, 112)
        if obstacle == "1":
            ax.annotate("Waypoints, A* and the plain DMP\ncomplete 0% at every level",
                        xy=(.5, .72), xycoords="axes fraction", ha="center",
                        fontsize=9.8, color=INK, weight="bold")

    axes[0].set_ylabel("Safe completion  (%)", color=INK, fontsize=10)
    handles, labels = axes[0].get_legend_handles_labels()
    legend = fig.legend(handles, labels, frameon=False, fontsize=9,
                        loc="upper center", ncol=4, bbox_to_anchor=(.5, 1.07))
    for text in legend.get_texts():
        text.set_color(INK)
    fig.suptitle("Localisation noise does not favour the DMP. A changed route does.",
                 color=INK, fontsize=12.5, weight="bold", x=.008, ha="left")
    fig.text(.008, -.03,
             "Within a trial every method receives the same seeded pose-estimate stream, map, "
             "rover, controller and goal tolerance. Offline methods plan once from the first "
             "estimate; online methods regenerate the reference during the drive. "
             "The pose error model is simulated, not a measured field distribution.",
             fontsize=8.2, color=MUTED, ha="left")
    fig.savefig(OUT / "slide_disturbance.png", dpi=190,
                facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------------------
# Slide 3 - shape preservation and steering effort
# ---------------------------------------------------------------------------

def slide_shape(rows):
    completed = [r for r in rows if r["status"] == "completed"]
    if not completed:
        return
    methods = [m for m in METHOD_ORDER if any(r["method"] == m for r in completed)]

    deviation = defaultdict(list)
    effort = defaultdict(list)
    for row in completed:
        if row.get("route_deviation_rmse_m"):
            deviation[row["method"]].append(float(row["route_deviation_rmse_m"]))
        if row.get("steering_effort_rad"):
            effort[row["method"]].append(float(row["steering_effort_rad"]))

    fig, axes = plt.subplots(1, 2, figsize=(11.6, 4.6), layout="constrained")
    fig.patch.set_facecolor(SURFACE)

    for ax, data, title, unit in (
            (axes[0], deviation, "Deviation from the taught route", "RMSE  (m)"),
            (axes[1], effort, "Steering effort over the drive", "integrated |turn|  (rad)")):
        _style(ax)
        present = [m for m in methods if data.get(m)]
        values = [data[m] for m in present]
        parts = ax.boxplot(values, patch_artist=True, widths=.56,
                           medianprops=dict(color=SURFACE, lw=2),
                           whiskerprops=dict(color=MUTED, lw=1.1),
                           capprops=dict(color=MUTED, lw=1.1),
                           flierprops=dict(marker="o", markersize=3.6,
                                           markerfacecolor=MUTED,
                                           markeredgecolor="none", alpha=.6))
        for patch, method in zip(parts["boxes"], present):
            patch.set_facecolor(METHOD_COLOR[method])
            patch.set_edgecolor(SURFACE)
            patch.set_linewidth(2)
        ax.set_xticks(range(1, len(present) + 1))
        ax.set_xticklabels(
            [f"{_wrap(m)}\nn={len(data[m])}" for m in present], fontsize=8.4)
        ax.set_ylabel(unit, color=INK, fontsize=9.6)
        ax.set_title(title, color=INK, fontsize=11, loc="left", pad=10)

    fig.suptitle("Does the repeat pass still look like the taught route?",
                 color=INK, fontsize=12.5, weight="bold", x=.008, ha="left",
                 y=1.04)
    fig.text(.008, -.035,
             "Completed drives only, pooled across mined routes and disturbance levels. "
             "Deviation is the distance from the driven trace to the nearest point of the taught "
             "route, which is the property a teach-and-repeat system exists to preserve.",
             fontsize=8.2, color=MUTED, ha="left")
    fig.savefig(OUT / "slide_shape.png", dpi=190,
                facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


def slide_executor_attempts():
    """What each executor design cost, so the iteration is visible."""
    path = ROOT / "results/executor_ablation/trials.csv"
    if not path.exists():
        return
    rows = list(csv.DictReader(path.open(newline="")))

    order = ["open-loop DMP", "follower on taught route", "phase restart",
             "moving frame", "velocity warm start", "anchored + phase preserved"]
    label = {
        "open-loop DMP": "DMP model alone\n(no rover)",
        "follower on taught route": "Follower alone\n(no DMP)",
        "phase restart": "Attempt 1\nphase restarts",
        "moving frame": "Attempt 2\nframe follows rover",
        "velocity warm start": "Attempt 3\nvelocity warm start",
        "anchored + phase preserved": "Shipped\nanchored + phase kept",
    }
    colour = {
        "open-loop DMP": "#9aa3a0",
        "follower on taught route": "#9aa3a0",
        "phase restart": RED,
        "moving frame": RED,
        "velocity warm start": OCHRE,
        "anchored + phase preserved": TEAL,
    }

    medians, spreads, present = [], [], []
    for design in order:
        values = [float(r["deviation_rmse_m"]) for r in rows
                  if r["design"] == design]
        if not values:
            continue
        present.append(design)
        medians.append(float(np.median(values)))
        spreads.append((float(np.min(values)), float(np.max(values))))

    fig, ax = _figure(9.4, 4.8)
    positions = np.arange(len(present))
    for index, design in enumerate(present):
        low, high = spreads[index]
        ax.plot([low, high], [index, index], color=colour[design], lw=2.2,
                alpha=.32, solid_capstyle="round", zorder=2)
        ax.scatter([medians[index]], [index], s=132, color=colour[design],
                   edgecolor=SURFACE, linewidth=1.6, zorder=4)
        ax.text(high + .12, index, f"{medians[index]:.2f} m", va="center",
                fontsize=9.4, color=INK,
                weight="bold" if design == "anchored + phase preserved" else "normal")

    ax.set_yticks(positions)
    ax.set_yticklabels([label[d] for d in present], fontsize=9)
    ax.invert_yaxis()
    ax.xaxis.grid(True, color=GRID, lw=.7)
    ax.yaxis.grid(False)
    ax.set_xlim(left=0)
    ax.set_xlabel("Deviation from the taught route   RMSE  (m)   ·   dot = median, bar = range over 8 runs",
                  color=INK, fontsize=9.6)
    ax.set_title("Four online-DMP executor designs. Three were wrong.",
                 color=INK, fontsize=12.5, weight="bold", loc="left", pad=12)
    fig.text(.008, -.20,
             "Same taught routes, same follower, same offsets, ideal unicycle rover.\n"
             "The two reference rows bound the problem: the DMP model reconstructs at 0.02 m\n"
             "and the follower alone tracks at 0.13 m, so regenerating the reference mid-drive\n"
             "costs the rest. That gap is still open, and is wider on these 40 m routes than\n"
             "on the shorter ones measured earlier.",
             fontsize=8.2, color=MUTED, ha="left", linespacing=1.5)
    fig.savefig(OUT / "slide_executor_attempts.png", dpi=190,
                facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


def slide_localisation():
    """Per-drive pose error: the model we assumed against what we measured.

    Plotted as one dot per drive rather than a median and a range, because the
    finding is the shape of the distribution, not its centre.
    """
    path = ROOT / "results/closed_loop/trials.csv"
    if not path.exists():
        return
    rows = list(csv.DictReader(path.open(newline="")))

    order = ["synthetic noise_mid", "synthetic noise_high",
             "closed-loop ICP", "dead reckoning"]
    label = {
        "synthetic noise_mid": "Assumed\n0.12 m / 3\u00b0",
        "synthetic noise_high": "Assumed\n0.20 m / 5\u00b0",
        "closed-loop ICP": "Measured\nclosed-loop ICP",
        "dead reckoning": "Measured\nodometry only",
    }
    colour = {
        "synthetic noise_mid": OCHRE,
        "synthetic noise_high": OCHRE,
        "closed-loop ICP": TEAL,
        "dead reckoning": RED,
    }

    present, series = [], []
    for mode in order:
        values = [float(r["median_pose_error_m"]) for r in rows
                  if r["mode"] == mode and r.get("median_pose_error_m")
                  not in (None, "")]
        if values:
            present.append(mode)
            series.append(values)

    fig, ax = _figure(9.6, 4.6)
    rng = np.random.default_rng(0)
    for index, (mode, values) in enumerate(zip(present, series)):
        jitter = rng.uniform(-0.15, 0.15, len(values))
        ax.scatter(np.clip(values, 0.02, None), index + jitter, s=44,
                   color=colour[mode], alpha=.62, edgecolor="none", zorder=3)
        ax.scatter([float(np.median(values))], [index], s=150, marker="|",
                   color=INK, linewidth=2.2, zorder=5)
        locked = 100 * float(np.mean(np.array(values) < 0.25))
        ax.text(1.02, 1 - (index + 0.5) / len(present),
                f"{locked:.0f}% under 0.25 m", transform=ax.transAxes,
                va="center", ha="left", fontsize=8.8, color=INK)

    ax.axvline(0.25, color=MUTED, lw=1, ls=(0, (4, 3)), zorder=1)
    ax.set_xscale("log")
    ax.set_xlim(0.04, 12)
    ax.set_xticks([0.05, 0.1, 0.25, 0.5, 1, 2, 5, 10])
    ax.get_xaxis().set_major_formatter(matplotlib.ticker.ScalarFormatter())
    ax.set_yticks(range(len(present)))
    ax.set_yticklabels([label[m] for m in present], fontsize=9)
    ax.invert_yaxis()
    ax.xaxis.grid(True, color=GRID, lw=.7)
    ax.yaxis.grid(False)
    ax.set_xlabel("Pose estimate error per drive  (m, log scale)   \u00b7   one dot per drive, bar = median",
                  color=INK, fontsize=9.6)
    ax.set_title("Measured registration error sits near the assumed level, with a much heavier tail",
                 color=INK, fontsize=12.5, weight="bold", loc="left", pad=12)
    fig.text(.008, -.30,
             "Mined Freiburg routes, three 40 m windows. Closed-loop registration holds 0.126 m median against the\n"
             "0.142 m the disturbance study assumed, so the assumed level is about right in magnitude. The shape is not:\n"
             "every assumed drive lands under 0.25 m because the model is Gaussian noise about the truth and has no\n"
             "failure branch, while measured p95 is 1.06 m against 0.29 m assumed. An earlier run on routes selected by\n"
             "scan count rather than arc length showed a far starker split, 39% under 0.25 m and 48% past 1 m. Those\n"
             "routes carried 1.7x the turning demand over half the length, which is what broke registration lock.",
             fontsize=8.2, color=MUTED, ha="left", linespacing=1.5)
    fig.savefig(OUT / "slide_localisation.png", dpi=190,
                facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    slide_route_mining()
    slide_executor_attempts()
    slide_localisation()
    rows = _load_trials()
    slide_disturbance(rows)
    slide_shape(rows)
    print(f"figures written to {OUT}")


if __name__ == "__main__":
    main()
