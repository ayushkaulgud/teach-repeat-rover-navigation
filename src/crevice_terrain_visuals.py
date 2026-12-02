"""Four panels for the terrain study: what an orbital map buys, and when.

Usage:
    python src/crevice_terrain_visuals.py
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/crevice"

SURFACE, INK, MUTED = "#fbf6ea", "#1d2321", "#6c7471"
TEAL, OCHRE, INDIGO, RED = "#00897a", "#b07a2a", "#6b72cc", "#c04a45"
ARMS = ("blind", "orbital", "orbital_strict", "oracle", "oracle_orbital")
LABEL = {"blind": "sensor only", "orbital": "+ map, as cost",
         "orbital_strict": "+ map, as keep-out",
         "oracle": "+ perfect knowledge",
         "oracle_orbital": "+ perfect and map"}


def load(name):
    with (OUT / name).open() as handle:
        return list(csv.DictReader(handle))


def reached(rows, arm, **where):
    got = [r for r in rows if r["arm"] == arm
           and all(r[k] == v for k, v in where.items())]
    return (sum(int(r["reached"]) for r in got), len(got))


def closed(rows, arm, **where):
    def rate(a):
        k, n = reached(rows, a, **where)
        return k / n if n else float("nan")
    base, top = rate("blind"), rate("oracle")
    return float("nan") if top - base < 1e-9 else (rate(arm) - base) / (top - base)


def frame(ax, title, subtitle=None):
    ax.set_facecolor(SURFACE)
    ax.set_title(title, loc="left", color=INK, fontsize=11.5,
                 fontweight="bold", pad=26 if subtitle else 6)
    if subtitle:
        # Sits in the gap the title pad opens up. Placed in axes fraction with
        # a point offset so it tracks the title rather than the data.
        ax.annotate(subtitle, (0, 1.0), xycoords="axes fraction",
                    xytext=(0, 8), textcoords="offset points",
                    color=MUTED, fontsize=8.5, va="bottom")
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#ddd6c6")
    ax.tick_params(colors=MUTED, labelsize=8.5)
    ax.grid(axis="both", color="#e8e0cd", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)


def main() -> int:
    ladder, horizon = load("terrain_ladder.csv"), load("terrain_horizon.csv")
    offset, quality = load("terrain_offset.csv"), load("terrain_quality.csv")

    fig, axes = plt.subplots(2, 2, figsize=(13.4, 9.0))
    fig.set_facecolor(SURFACE)
    (a, b), (c, d) = axes

    # 1 -- the ladder itself
    frame(a, "An imperfect orbital map closes most of the gap",
          "24 worlds, 3 m sensor, 1 m cells. Soft ground no sensor can see.")
    ys = np.arange(len(ARMS))[::-1]
    colours = [RED, TEAL, OCHRE, INDIGO, INDIGO]
    for y, arm, colour in zip(ys, ARMS, colours):
        k, n = reached(ladder, arm)
        a.barh(y, 100 * k / n, height=0.62, color=colour, zorder=3)
        a.annotate(f"{k}/{n}", (100 * k / n, y), xytext=(6, 0),
                   textcoords="offset points", va="center", color=INK,
                   fontsize=9, fontweight="bold")
    a.set_yticks(ys, [LABEL[x] for x in ARMS])
    a.set_xlim(0, 112)
    a.set_xlabel("reached the goal (%)", color=MUTED, fontsize=9)

    # 2 -- registration error
    frame(b, "Registration error erodes the map to worthless, not to harmful",
          "Value against the sensor-only baseline. One fixed map, shifted.")
    offs = sorted({r["offset_m"] for r in offset}, key=float)
    xs = [float(o) for o in offs]
    for arm, colour in (("orbital", TEAL), ("oracle_orbital", INDIGO)):
        b.plot(xs, [100 * closed(offset, arm, offset_m=o) for o in offs],
               marker="o", markersize=7, linewidth=2.2, color=colour,
               label=LABEL[arm], zorder=3)
    b.axhline(0, color=RED, linewidth=1.6, linestyle=(0, (4, 3)), zorder=2)
    b.annotate("no better than no map at all", (xs[0], 0), xytext=(6, 8),
               textcoords="offset points", ha="left", color=RED, fontsize=8.5)
    recalls = [np.mean([float(r["map_recall"]) for r in offset
                        if r["offset_m"] == o]) for o in offs]
    for i, (x, y, rec) in enumerate(zip(
            xs, [100 * closed(offset, "orbital", offset_m=o) for o in offs],
            recalls)):
        # The last point sits on the zero line, so a label below it would run
        # off the axis. Alternating keeps every one of them readable.
        dy = 12 if (i == len(xs) - 1 or i % 2) else -26
        b.annotate(f"recall {rec:.2f}", (x, y), xytext=(0, dy),
                   textcoords="offset points", ha="center", color=MUTED,
                   fontsize=7.5)
    b.set_xlabel("registration error between map and rover frame (m)",
                 color=MUTED, fontsize=9)
    b.set_ylabel("% of the gap to perfect knowledge closed", color=MUTED,
                 fontsize=9)
    b.legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="upper right")

    # 3 -- the keep-out failure swaps mode with resolution
    frame(c, "No cell size makes a keep-out map work",
          "Fine cells fragment the world; coarse cells miss the traps.")
    cells = sorted({r["cell_m"] for r in quality}, key=float)
    xs = np.arange(len(cells))
    stack = {"reached the goal": [], "wandered, no route left": [],
             "bogged down in a trap": []}
    for cell in cells:
        got = [r for r in quality if r["arm"] == "orbital_strict"
               and r["cell_m"] == cell]
        n = len(got)
        stack["reached the goal"].append(100 * sum(int(r["reached"]) for r in got) / n)
        stack["wandered, no route left"].append(
            100 * sum(int(r["over_budget"]) + int(r["no_plan"]) for r in got) / n)
        stack["bogged down in a trap"].append(
            100 * sum(int(r["bogged"]) for r in got) / n)
    bottom = np.zeros(len(cells))
    for (name, vals), colour in zip(stack.items(), (TEAL, OCHRE, RED)):
        c.bar(xs, vals, 0.54, bottom=bottom, color=colour, label=name, zorder=3)
        bottom += np.array(vals)
    c.set_xticks(xs, [f"{float(x):g} m" for x in cells])
    c.set_xlabel("orbital ground sample distance", color=MUTED, fontsize=9)
    c.set_ylabel("share of drives (%)", color=MUTED, fontsize=9)
    c.legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="lower center",
             bbox_to_anchor=(0.5, -0.33), ncol=3)

    # 4 -- horizon does not close this gap
    frame(d, "A bigger sensor does not recover ground that is not a shape",
          "16 worlds. The crevice study's hidden geometry lost 88% of its "
          "value over this range.")
    hs = sorted({r["horizon_m"] for r in horizon}, key=float)
    xs = [float(h) for h in hs]
    for arm, colour in (("oracle", INDIGO), ("orbital", TEAL), ("blind", RED)):
        d.plot(xs, [100 * reached(horizon, arm, horizon_m=h)[0]
                    / reached(horizon, arm, horizon_m=h)[1] for h in hs],
               marker="o", markersize=7, linewidth=2.2, color=colour,
               label=LABEL[arm], zorder=3)
    lo = [100 * reached(horizon, "blind", horizon_m=h)[0] / 16 for h in hs]
    hi = [100 * reached(horizon, "oracle", horizon_m=h)[0] / 16 for h in hs]
    d.fill_between(xs, lo, hi, color=INK, alpha=0.055, zorder=1)
    d.annotate("the gap a human would be called to fill",
               (xs[1], (lo[1] + hi[1]) / 2), color=MUTED, fontsize=8.5,
               ha="center")
    d.set_ylim(0, 108)
    d.set_xlabel("sensor horizon (m)", color=MUTED, fontsize=9)
    d.set_ylabel("reached the goal (%)", color=MUTED, fontsize=9)
    d.legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="center right")

    fig.suptitle("When is a human worth calling? Terrain a range sensor "
                 "cannot see.", x=0.006, ha="left", color=INK, fontsize=14.5,
                 fontweight="bold")
    fig.subplots_adjust(top=0.885, bottom=0.12, left=0.115, right=0.985,
                        hspace=0.52, wspace=0.235)
    path = OUT / "slide_terrain.png"
    fig.savefig(path, dpi=200, facecolor=SURFACE)
    plt.close(fig)
    print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
