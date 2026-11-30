"""Are the three stored forms actually producing different guides?

The three guided arms of the transfer study came out indistinguishable, and
that was reported as a finding about representations. It may be nothing of the
kind. Each arm rolls its stored form out to a polyline once, before the drive,
and hands that frozen polyline to the planner as a cost field. If the three
polylines are nearly the same curve, identical planner behaviour is not a
result about DMPs, it is arithmetic.

This measures the guides themselves rather than what the planner did with
them, on the same perturbed layouts the transfer study used.

Usage:
    python src/crevice_guide_diagnostic.py --trials 6
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_transfer import Library
from crevice_transfer_study import perturb
from crevice_world import Layout, crossing_offsets, load_demonstrations

FORMS = ("plain_points", "start_goal_dmp", "crevice_frame_dmp")


def resample(path: np.ndarray, n: int = 400) -> np.ndarray:
    """Even spacing by arc length, so comparisons are not biased by sampling."""
    path = np.asarray(path, float)
    step = np.linalg.norm(np.diff(path, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(step)]
    if arc[-1] < 1e-9:
        return np.repeat(path[:1], n, axis=0)
    query = np.linspace(0.0, arc[-1], n)
    return np.column_stack([np.interp(query, arc, path[:, axis])
                            for axis in range(2)])


def separation(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """Mean and maximum nearest-point distance, symmetric between two curves."""
    def one_way(p: np.ndarray, q: np.ndarray) -> np.ndarray:
        return np.min(np.linalg.norm(p[:, None, :] - q[None, :, :], axis=2), axis=1)
    forward, backward = one_way(a, b), one_way(b, a)
    return (float(np.mean(np.r_[forward, backward])),
            float(max(forward.max(), backward.max())))


def total_turning(path: np.ndarray) -> float:
    """Total absolute heading change in degrees: how much the curve bends."""
    step = np.diff(path, axis=0)
    heading = np.unwrap(np.arctan2(step[:, 1], step[:, 0]))
    return float(np.degrees(np.sum(np.abs(np.diff(heading)))))


def length(path: np.ndarray) -> float:
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))


def gap_crossed(layout: Layout, path: np.ndarray) -> float:
    necked = [i for i, c in enumerate(layout.crevices) if c.has_neck]
    if not necked:
        return float("nan")
    return crossing_offsets(layout, path)[necked[0]]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos_branching.json")
    parser.add_argument("--trials", type=int, default=6)
    parser.add_argument("--strength", type=float, default=0.6)
    parser.add_argument("--seed", type=int, default=20261130)
    parser.add_argument("--out", default="results/crevice/guide_diagnostic.csv")
    args = parser.parse_args()

    demos = [d for d in load_demonstrations(args.demos)
             if any(c.has_neck for c in d.layout.crevices)]
    rng = np.random.default_rng(args.seed)
    rows: list[dict] = []

    for demo in demos:
        library = Library.learn(demo)
        for trial in range(args.trials):
            layout = (demo.layout if trial == 0
                      else perturb(demo.layout, rng, strength=args.strength))
            if layout.clearance(*layout.start) <= 0.0:
                continue
            guides = {
                "plain_points": demo.path,
                "start_goal_dmp": library.start_goal.reference(layout, coupling=False),
                "crevice_frame_dmp": library.obstacle_frame.reference(layout, coupling=False),
            }
            if any(g is None or len(g) < 3 for g in guides.values()):
                continue
            curves = {k: resample(v) for k, v in guides.items()}
            row = dict(demo=demo.index, trial=trial)
            for form in FORMS:
                row[f"{form}_gap"] = round(gap_crossed(layout, guides[form]), 4)
                row[f"{form}_length_m"] = round(length(guides[form]), 3)
                row[f"{form}_turning_deg"] = round(total_turning(curves[form]), 1)
            for a, b in (("plain_points", "start_goal_dmp"),
                         ("plain_points", "crevice_frame_dmp"),
                         ("start_goal_dmp", "crevice_frame_dmp")):
                mean, worst = separation(curves[a], curves[b])
                row[f"mean_{a}_vs_{b}"] = round(mean, 4)
                row[f"max_{a}_vs_{b}"] = round(worst, 4)
            rows.append(row)
        print(f"  demo {demo.index} done", flush=True)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"\n{len(rows)} perturbed layouts, three guides each\n")
    print("Do they pick the same gap?")
    same = sum(1 for r in rows
               if len({np.sign(r[f"{f}_gap"]) for f in FORMS
                       if not np.isnan(r[f"{f}_gap"])}) == 1)
    judged = sum(1 for r in rows
                 if all(not np.isnan(r[f"{f}_gap"]) for f in FORMS))
    print(f"  all three cross at the same gap on {same} of {judged} layouts\n")

    print("Where do they cross it? (fraction of half-length)")
    for form in FORMS:
        values = [r[f"{form}_gap"] for r in rows if not np.isnan(r[f"{form}_gap"])]
        print(f"  {form:20s} median {np.median(values):+.4f}")
    spread = [max(abs(r[f"{a}_gap"] - r[f"{b}_gap"])
                  for a, b in (("plain_points", "start_goal_dmp"),
                               ("plain_points", "crevice_frame_dmp"),
                               ("start_goal_dmp", "crevice_frame_dmp")))
              for r in rows if all(not np.isnan(r[f"{f}_gap"]) for f in FORMS)]
    print(f"  widest disagreement between the three, per layout: "
          f"median {np.median(spread):.4f}, p90 {np.percentile(spread, 90):.4f}")
    print(f"  for scale, the human's own repeatability is 0.0129 and the two "
          f"gaps sit about 0.55 apart\n")

    print("How far apart are the curves themselves? (metres)")
    for a, b in (("plain_points", "start_goal_dmp"),
                 ("plain_points", "crevice_frame_dmp"),
                 ("start_goal_dmp", "crevice_frame_dmp")):
        mean = [r[f"mean_{a}_vs_{b}"] for r in rows]
        worst = [r[f"max_{a}_vs_{b}"] for r in rows]
        print(f"  {a:18s} vs {b:18s} mean {np.median(mean):5.2f}  max {np.median(worst):5.2f}")

    print("\nShape")
    for form in FORMS:
        print(f"  {form:20s} length {np.median([r[f'{form}_length_m'] for r in rows]):6.2f} m   "
              f"turning {np.median([r[f'{form}_turning_deg'] for r in rows]):7.1f} deg")
    print(f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
