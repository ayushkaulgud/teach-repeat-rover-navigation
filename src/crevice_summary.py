"""Read the transfer sweep and print the tables the report needs.

The pooled success rate is the least interesting number in the file. What
decides whether storing a manoeuvre is worth anything is the split: on layouts
the planner solves by itself a demonstration cannot help and must at least not
hurt, and on layouts it does not solve, the demonstration is the only thing
that could supply the missing information.

Usage:
    python src/crevice_summary.py [--csv results/crevice/transfer_v2.csv]
"""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np


def load(path: Path) -> list[dict]:
    rows = []
    with path.open() as handle:
        for row in csv.DictReader(handle):
            row["success"] = int(row["success"])
            row["demo"] = int(row["demo"])
            for key in ("configuration_distance_m", "min_clearance_m",
                        "distance_m", "feasible_m", "crossing_error",
                        "strength"):
                row[key] = float(row[key])
            rows.append(row)
    return rows


def layout_key(row: dict) -> tuple:
    return (row["demo"], row["strength"], row["trial"])


def table(title: str, header: str, lines: list[str]) -> None:
    print(f"\n{title}\n{'-' * len(title)}")
    print(header)
    for line in lines:
        print(line)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", default="results/crevice/transfer_v2.csv")
    args = parser.parse_args()

    rows = load(Path(args.csv))
    methods = list(dict.fromkeys(r["method"] for r in rows))
    by_layout: dict[tuple, dict[str, dict]] = defaultdict(dict)
    for row in rows:
        by_layout[layout_key(row)][row["method"]] = row

    layouts = [cells for cells in by_layout.values() if "local_astar" in cells]
    solved = [c for c in layouts if c["local_astar"]["success"]]
    unsolved = [c for c in layouts if not c["local_astar"]["success"]]
    print(f"{len(layouts)} layouts, of which local A* alone solved "
          f"{len(solved)} and failed {len(unsolved)}")

    lines = []
    for method in methods:
        def rate(group):
            got = [c[method]["success"] for c in group if method in c]
            return 100 * float(np.mean(got)) if got else float("nan")
        lines.append(f"{method:24s} {rate(layouts):7.0f}%  {rate(solved):9.0f}%  "
                     f"{rate(unsolved):10.0f}%")
    table("Reaching the goal",
          f"{'method':24s} {'overall':>8s}  {'A* solved':>9s}  {'A* failed':>10s}",
          lines)

    lines = []
    for method in methods:
        values = [r["crossing_error"] for r in rows
                  if r["method"] == method and r["success"]
                  and not np.isnan(r["crossing_error"])]
        if not values:
            lines.append(f"{method:24s} {'no successful drives':>26s}")
            continue
        lines.append(f"{method:24s} {np.median(values):9.3f}  "
                     f"{np.percentile(values, 75):9.3f}  {len(values):7d}")
    table("Crossing the crack where the human crossed it "
          "(fraction of half-length, lower is closer)",
          f"{'method':24s} {'median':>9s}  {'p75':>9s}  {'n':>7s}", lines)

    lines = []
    for method in methods:
        values = [r["distance_m"] / r["feasible_m"] for r in rows
                  if r["method"] == method and r["success"] and r["feasible_m"] > 0]
        if values:
            lines.append(f"{method:24s} {np.median(values):9.2f}x")
    table("Distance driven against A* holding the whole map",
          f"{'method':24s} {'median':>10s}", lines)

    lines = []
    for demo in sorted({r["demo"] for r in rows}):
        cells = [c for k, c in by_layout.items() if k[0] == demo]
        parts = []
        for method in ("local_astar", "guided_waypoints", "guided_start_goal",
                       "guided_crevice_frame"):
            got = [c[method]["success"] for c in cells if method in c]
            parts.append(f"{sum(got):3d}/{len(got):<3d}" if got else "   -   ")
        lines.append(f"#{demo:<23d} " + " ".join(parts))
    table("Per demonstration: planner alone, then guided by each stored form",
          f"{'demo':24s} {'A* alone':>7s} {'replay':>7s} {'start-goal':>7s} "
          f"{'crevice':>7s}", lines)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
