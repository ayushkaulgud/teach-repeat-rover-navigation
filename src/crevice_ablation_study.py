"""Does the demonstration supply the decision, or is the planner doing it anyway?

Everything else in this study shows that a guided planner takes the gap the
human took. That is consistent with the demonstration supplying the decision,
and equally consistent with the guide being irrelevant and the planner having
reached the same gap on its own. A correlation either way.

The way to tell them apart is to guide the planner with a demonstration that is
wrong on purpose. If the rover follows a correct demonstration to the viable
gap and a wrong one into the dead end, the demonstration is causing the choice.
If it goes to the viable gap either way, the guide was never deciding anything.

Four arms:

1. ``none``            no demonstration; the planner alone.
2. ``correct``         the human's own demonstration for that layout.
3. ``wrong_gap``       the same demonstration mirrored along the crack, so it
                       crosses at the other gap, the one behind which the
                       pocket sits.
4. ``foreign``         a demonstration drawn on a different layout entirely,
                       which is neither right nor deliberately wrong.

The result matters in both directions. A wrong demonstration that misleads the
rover is a safety finding: a stored manoeuvre applied to a hazard it does not
actually fit can steer a rover into a trap it would have avoided on its own,
which means any deployment of this needs a confidence check before trusting
stored guidance, not just a stored library.

Usage:
    python src/crevice_ablation_study.py --trials 8
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import drive_local, plan_global
from crevice_transfer import order_crevices
from crevice_transfer_study import displace_start, perturb
from crevice_world import (Demonstration, Layout, crossing_offsets,
                           load_demonstrations)

ARMS = ("none", "correct", "wrong_gap", "foreign")


def mirror_along_crack(demo: Demonstration) -> np.ndarray | None:
    """Reflect a demonstration about the crack's perpendicular centre line.

    In the crack's own frame this maps a crossing at +f to one at -f. The gaps
    on these layouts sit at roughly symmetric offsets either side of centre, so
    the mirrored path crosses at the other gap while keeping the shape, the
    speed profile and the general approach of a real human drawing. It is a
    plausible manoeuvre that happens to be wrong, which is the point: a guide
    that was obvious nonsense would prove nothing.
    """
    order = order_crevices(demo.layout, demo.path)
    if not order:
        return None
    crevice = demo.layout.crevices[order[0]]
    ca, sa = np.cos(-crevice.angle), np.sin(-crevice.angle)
    centre = np.array((crevice.cx, crevice.cy))
    delta = demo.path - centre
    lx = delta[:, 0] * ca - delta[:, 1] * sa
    ly = delta[:, 0] * sa + delta[:, 1] * ca
    lx = -lx
    back = np.cos(crevice.angle), np.sin(crevice.angle)
    world = np.column_stack((lx * back[0] - ly * back[1],
                             lx * back[1] + ly * back[0])) + centre
    return world


def through_the_wrong_gap(demo: Demonstration) -> np.ndarray | None:
    """A confident, feasible-looking route to the gap the human did not take.

    Built by planning with the whole map to a point just beyond the other gap,
    rather than by mirroring the human's path, which also mirrors the parts
    above the crack and sends them through the pocket's own walls. This version
    is what a stored manoeuvre from a hazard that looked similar but was not
    would actually look like: a sensible path, confidently aimed at the wrong
    opening. Where no such route exists, because the pocket is sealed, the
    mirrored path stands in.
    """
    layout = demo.layout
    necked = [c for c in layout.crevices if c.has_neck]
    if not necked:
        return None
    crevice = necked[0]
    human = took_which_gap(demo, layout, demo.path)
    if np.isnan(human):
        return None
    other = [n for n in crevice.necks
             if np.sign(n[0] / crevice.half_length) != np.sign(human)]
    if not other:
        return mirror_along_crack(demo)
    axis = np.array((np.cos(crevice.angle), np.sin(crevice.angle)))
    normal = np.array((-axis[1], axis[0]))
    gap = np.array((crevice.cx, crevice.cy)) + other[0][0] * axis
    if float(normal @ (layout.goal - layout.start)) < 0.0:
        normal = -normal
    beyond = gap + 1.6 * normal
    if layout.clearance(beyond[0], beyond[1]) <= 0.0:
        return mirror_along_crack(demo)
    detour = Layout(layout.crevices, layout.start, layout.start_heading,
                    beyond, layout.width, layout.height, layout.rover_radius)
    route = plan_global(detour)
    return route if route is not None else mirror_along_crack(demo)


def took_which_gap(demo: Demonstration, layout: Layout,
                   path: np.ndarray) -> float:
    """Signed crossing offset on the crack that has gaps, or NaN."""
    necked = [i for i, c in enumerate(layout.crevices) if c.has_neck]
    if not necked:
        return float("nan")
    offsets = crossing_offsets(layout, path)
    return offsets[necked[0]]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos_branching.json")
    parser.add_argument("--trials", type=int, default=8)
    parser.add_argument("--strength", type=float, default=0.4)
    parser.add_argument("--seed", type=int, default=20261130)
    parser.add_argument("--out", default="results/crevice/ablation.csv")
    args = parser.parse_args()

    demos = [d for d in load_demonstrations(args.demos)
             if any(c.has_neck for c in d.layout.crevices)]
    rng = np.random.default_rng(args.seed)
    rows: list[dict] = []
    out = Path(args.out)

    for index, demo in enumerate(demos):
        wrong = through_the_wrong_gap(demo)
        if wrong is None:
            continue
        foreign = demos[(index + 5) % len(demos)].path
        wanted = took_which_gap(demo, demo.layout, demo.path)
        guides = {"none": None, "correct": demo.path,
                  "wrong_gap": wrong, "foreign": foreign}
        for trial in range(args.trials):
            layout = (demo.layout if trial == 0
                      else perturb(demo.layout, rng, strength=args.strength))
            if layout.clearance(*layout.start) <= 0.0:
                continue
            reference = plan_global(layout)
            if reference is None:
                continue
            feasible = float(np.sum(np.linalg.norm(
                np.diff(reference, axis=0), axis=1)))
            for arm in ARMS:
                result = drive_local(layout, guide=guides[arm])
                took = took_which_gap(demo, layout, result.path)
                same = (float("nan") if np.isnan(took) or np.isnan(wanted)
                        else float(np.sign(took) == np.sign(wanted)))
                rows.append(dict(
                    demo=demo.index, trial=trial, arm=arm,
                    success=int(result.success),
                    collided=int(result.min_clearance_m <= 0.0),
                    same_gap_as_human=same,
                    crossed_at=round(took, 4) if not np.isnan(took) else "nan",
                    human_crossed_at=round(wanted, 4),
                    distance_m=round(result.distance_m, 3),
                    feasible_m=round(feasible, 3),
                    detour=round(result.distance_m / feasible, 4),
                ))
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"  demo {demo.index} done", flush=True)

    def wilson(k: int, n: int) -> tuple[float, float]:
        if n == 0:
            return (0.0, 0.0)
        z, p = 1.96, k / n
        centre = (p + z * z / (2 * n)) / (1 + z * z / n)
        half = (z / (1 + z * z / n)) * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
        return (max(0.0, centre - half), min(1.0, centre + half))

    print(f"\n{'arm':12s}{'reached':>10s}{'took the human gap':>22s}"
          f"{'collided':>11s}{'detour':>9s}")
    for arm in ARMS:
        subset = [r for r in rows if r["arm"] == arm]
        reached = sum(r["success"] for r in subset)
        judged = [r for r in subset if not isinstance(r["same_gap_as_human"], str)
                  and not np.isnan(r["same_gap_as_human"])]
        same = sum(int(r["same_gap_as_human"]) for r in judged)
        lo, hi = wilson(same, len(judged))
        collided = sum(r["collided"] for r in subset)
        detour = np.median([r["detour"] for r in subset if r["success"]])
        print(f"{arm:12s}{100 * reached / len(subset):9.0f}%"
              f"{100 * same / max(len(judged), 1):13.0f}% "
              f"(CI {100 * lo:2.0f}-{100 * hi:3.0f})"
              f"{100 * collided / len(subset):10.0f}%{detour:8.2f}x")
    print(f"\nwrote {len(rows)} drives to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
