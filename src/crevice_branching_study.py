"""How often does a short horizon take the pocket, and what does that cost?

A branching fissure is the first hazard in this study on which a demonstration
can say anything at all. A crack with one neck has one way through and a
planner that can see finds it; measured on the single-neck demonstrations,
guiding the planner changed neither its success rate nor where it crossed. Two
necks, one of them opening into a closed pocket, create a choice, and a choice
is the only thing a demonstration can carry that sensing cannot supply.

The guide used here is the route a planner holding the whole map would take.
That is not a human demonstration, it is the ceiling one could reach: it
encodes the correct neck and nothing else. Measuring against it says how much
is available to be won before asking how much of it a real demonstration wins.

Usage:
    python src/crevice_branching_study.py --layouts 60
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import SensorModel, drive_local, plan_global
from crevice_world import Crevice, Layout

WORLD_W, WORLD_H = 20.0, 14.0


def branching_layout(rng: np.random.Generator) -> Layout:
    """One crack with two necks, a pocket closed behind one of them.

    This mirrors the recorder's branching mode. The parameters are drawn over
    the same ranges the sliders allow and are deliberately not tuned to make
    the planner fail more often: how often it takes the pocket is the result,
    so arranging for it would be arranging the answer.
    """
    width = float(rng.uniform(0.5, 1.1))
    neck_half = float(rng.uniform(0.9, 1.5))
    angle = float(np.radians(rng.uniform(-20.0, 20.0)))
    main_y = WORLD_H * 0.40
    half_length = 0.5 * WORLD_W / max(abs(np.cos(angle)), 0.3) + 2.0

    spread = float(rng.uniform(0.22, 0.52))
    left = -spread + float(rng.uniform(-0.06, 0.06))
    right = spread + float(rng.uniform(-0.06, 0.06))
    decoy_is_left = bool(rng.random() < 0.5)
    decoy = left if decoy_is_left else right
    decoy_x = WORLD_W / 2 + decoy * half_length * np.cos(angle)

    depth = float(rng.uniform(2.6, 4.8))
    mouth = decoy_x + (1.0 if decoy_is_left else -1.0) * float(rng.uniform(1.6, 3.2))
    mouth = float(np.clip(mouth, 2.0, WORLD_W - 2.0))
    lid_half = (mouth if decoy_is_left else WORLD_W - mouth) / 2 + 0.6

    crevices = (
        Crevice(cx=WORLD_W / 2, cy=main_y, half_length=half_length,
                half_width=width / 2, angle=angle,
                neck_centre=left * half_length, neck_half_width=neck_half,
                extra_necks=((right * half_length, neck_half),)),
        Crevice(cx=lid_half - 0.6 if decoy_is_left else WORLD_W - lid_half + 0.6,
                cy=main_y + depth, half_length=lid_half,
                half_width=width / 2, angle=0.0),
        Crevice(cx=mouth, cy=main_y + depth / 2,
                half_length=depth / 2 + width / 2, half_width=width / 2,
                angle=np.pi / 2),
    )
    return Layout(crevices,
                  np.array((WORLD_W / 2 + float(rng.uniform(-3.0, 3.0)), 1.2)),
                  np.pi / 2, np.array((WORLD_W / 2, WORLD_H - 1.2)),
                  WORLD_W, WORLD_H, 0.42)


def wilson(successes: int, total: int) -> tuple[float, float]:
    if total == 0:
        return (0.0, 0.0)
    z, p, n = 1.96, successes / total, total
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = (z / (1 + z * z / n)) * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (max(0.0, centre - half), min(1.0, centre + half))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layouts", type=int, default=60)
    parser.add_argument("--horizons", type=float, nargs="+", default=[3.0],
                        help="sensing ranges to compare; the obvious objection "
                             "to this whole study is that a longer-range sensor "
                             "would make the demonstration unnecessary, and "
                             "this is what answers it")
    parser.add_argument("--seed", type=int, default=20261129)
    parser.add_argument("--out", default="results/crevice/branching.csv")
    args = parser.parse_args()

    rng = np.random.default_rng(args.seed)
    rows: list[dict] = []
    attempts = 0
    built = 0

    # The same layouts are driven at every horizon, so the comparison across
    # horizons is paired rather than across two different random samples.
    layouts = []
    while built < args.layouts and attempts < args.layouts * 12:
        attempts += 1
        layout = branching_layout(rng)
        if layout.clearance(*layout.start) <= 0.0:
            continue
        reference = plan_global(layout)
        if reference is None:
            continue
        layouts.append((layout, reference))
        built += 1

    for index, (layout, reference) in enumerate(layouts):
        feasible = float(np.sum(np.linalg.norm(np.diff(reference, axis=0), axis=1)))
        for horizon in args.horizons:
            sensor = SensorModel(range_m=horizon)
            alone = drive_local(layout, sensor=sensor)
            guided = drive_local(layout, sensor=sensor, guide=reference)
            rows.append(dict(
                layout=index, horizon_m=horizon,
                feasible_m=round(feasible, 3),
                alone_success=int(alone.success),
                alone_m=round(alone.distance_m, 3),
                alone_ratio=round(alone.distance_m / feasible, 4),
                guided_success=int(guided.success),
                guided_m=round(guided.distance_m, 3),
                guided_ratio=round(guided.distance_m / feasible, 4),
                alone_clearance_m=round(alone.min_clearance_m, 3),
                guided_clearance_m=round(guided.min_clearance_m, 3),
            ))
        if (index + 1) % 10 == 0:
            print(f"  {index + 1} layouts")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    for horizon in args.horizons:
        here = [r for r in rows if r["horizon_m"] == horizon
                and r["alone_success"] and r["guided_success"]]
        if not here:
            continue
        caught = [r for r in here if r["alone_ratio"] > r["guided_ratio"] * 1.15]
        lo, hi = wilson(len(caught), len(here))
        a = np.array([r["alone_ratio"] for r in here])
        print(f"{horizon:4.1f} m horizon: took the pocket {len(caught):3d}/{len(here):3d} "
              f"({100 * len(caught) / len(here):3.0f}%, CI {100 * lo:.0f}-{100 * hi:.0f}), "
              f"median {np.median(a):.2f}x, p90 {np.percentile(a, 90):.2f}x")

    rows = [r for r in rows if r["horizon_m"] == args.horizons[0]]
    both = [r for r in rows if r["alone_success"] and r["guided_success"]]
    trapped = [r for r in both if r["alone_ratio"] > r["guided_ratio"] * 1.15]
    low, high = wilson(len(trapped), len(both))
    alone = np.array([r["alone_ratio"] for r in both])
    guided = np.array([r["guided_ratio"] for r in both])

    print(f"\n{len(rows)} layouts, {len(both)} where both reached the goal\n")
    print(f"the planner took the pocket on {len(trapped)} of {len(both)} "
          f"({100 * len(trapped) / len(both):.0f}%, 95% CI "
          f"{100 * low:.0f} to {100 * high:.0f})")
    print(f"\n{'':22s}{'median':>9s}{'p90':>9s}{'worst':>9s}")
    print(f"{'planner alone':22s}{np.median(alone):8.2f}x{np.percentile(alone, 90):8.2f}x"
          f"{alone.max():8.2f}x")
    print(f"{'guided':22s}{np.median(guided):8.2f}x{np.percentile(guided, 90):8.2f}x"
          f"{guided.max():8.2f}x")
    if trapped:
        ta = np.array([r["alone_ratio"] for r in trapped])
        tg = np.array([r["guided_ratio"] for r in trapped])
        print(f"\non the layouts where it took the pocket, driving fell from "
              f"{np.median(ta):.2f}x to {np.median(tg):.2f}x of feasible, "
              f"a saving of {100 * (1 - np.median(tg) / np.median(ta)):.0f}%")
    failed_alone = sum(1 for r in rows if not r["alone_success"])
    failed_guided = sum(1 for r in rows if not r["guided_success"])
    print(f"\nreached the goal: planner alone {len(rows) - failed_alone}/{len(rows)}, "
          f"guided {len(rows) - failed_guided}/{len(rows)}")
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
