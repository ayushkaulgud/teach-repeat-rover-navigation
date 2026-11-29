"""What a stored manoeuvre is worth when the rover does not know where it is.

Every other result in this study assumes perfect pose, and that assumption
quietly decides one of them. With exact localisation a manoeuvre stored in
world coordinates and one stored against the hazard describe the same curve, so
the frame cannot matter, and measured on single-neck cracks it did not. The
argument for an obstacle-centred frame is that it is defined by what the rover
can see rather than by where it thinks it is, and that only pays under drift.

Drift moves the rover and the map it is building together. The rover therefore
stays correctly placed relative to everything it has observed and wrongly
placed relative to anything stored beforehand. A world-frame guide is stored
beforehand. The hazard is observed.

Two outcomes are reported separately and should not be added together.

**Crossing safely** is what a stored manoeuvre can affect: the rover reached
the far side of the crack without touching it.

**Arriving** also requires knowing where the goal is, and under drift the rover
stops when it *believes* it has arrived, which is a localisation failure rather
than a manoeuvre failure. No stored manoeuvre can fix that, and reporting one
number for both would credit or blame it for something it does not control.

Usage:
    python src/crevice_localisation_study.py --drifts 0 0.03 0.06 0.10 0.15
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import DriftModel, drive_local
from crevice_transfer import ReanchoredGuide, order_crevices
from crevice_world import Demonstration, crossing_offsets, load_demonstrations

METHODS = ("local_astar", "guided_world", "guided_reanchored")


def crossed_safely(demo: Demonstration, path: np.ndarray) -> bool:
    """Did the rover get to the far side of the crack without touching it?"""
    if len(path) < 2 or demo.layout.path_clearance(path) <= 0.0:
        return False
    order = order_crevices(demo.layout, demo.path)
    if not order:
        return False
    crevice = demo.layout.crevices[order[0]]
    _, ly = crevice.to_local(path[:, 0], path[:, 1])
    return bool(np.any(np.diff(np.sign(ly)) != 0))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos_v2.json")
    parser.add_argument("--drifts", type=float, nargs="+",
                        default=[0.0, 0.03, 0.06, 0.10, 0.15])
    parser.add_argument("--trials", type=int, default=8)
    parser.add_argument("--correct-every", type=float, default=float("inf"),
                        help="distance between map registrations; infinite "
                             "means pure odometry")
    parser.add_argument("--out", default="results/crevice/localisation.csv")
    args = parser.parse_args()

    demos = [d for d in load_demonstrations(args.demos)
             if any(c.has_neck for c in d.layout.crevices)]
    rows: list[dict] = []
    out = Path(args.out)

    for demo in demos:
        anchored = ReanchoredGuide.learn(demo)
        if anchored is None:
            continue
        guides = {"local_astar": None,
                  "guided_world": demo.path,
                  "guided_reanchored": anchored}
        for sigma in args.drifts:
            for trial in range(args.trials if sigma > 0 else 1):
                for method in METHODS:
                    drift = (None if sigma == 0 else
                             DriftModel(metres_per_sqrt_m=sigma,
                                        correction_interval_m=args.correct_every,
                                        seed=trial * 97 + 13))
                    result = drive_local(demo.layout, guide=guides[method],
                                         drift=drift)
                    wanted = crossing_offsets(demo.layout, demo.path)
                    got = crossing_offsets(demo.layout, result.path)
                    pairs = [(w, g) for w, g in zip(wanted, got)
                             if not (np.isnan(w) or np.isnan(g))]
                    rows.append(dict(
                        demo=demo.index, sigma=sigma, trial=trial,
                        method=method,
                        crossed=int(crossed_safely(demo, result.path)),
                        arrived=int(result.success),
                        collided=int(result.min_clearance_m <= 0.0),
                        min_clearance_m=round(result.min_clearance_m, 4),
                        pose_error_m=round(result.pose_error_m, 4),
                        distance_m=round(result.distance_m, 3),
                        crossing_error=round(
                            float(np.mean([abs(w - g) for w, g in pairs]))
                            if pairs else float("nan"), 4),
                    ))
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"  demo {demo.index} done", flush=True)

    def pct(subset, key):
        return 100 * float(np.mean([r[key] for r in subset])) if subset else float("nan")

    print(f"\nCrossed the crack without touching it (%)")
    print(f"{'method':22s}" + "".join(f"{s:>9.2f}" for s in args.drifts))
    for method in METHODS:
        cells = [pct([r for r in rows if r["method"] == method
                      and r["sigma"] == s], "crossed") for s in args.drifts]
        print(f"{method:22s}" + "".join(f"{c:8.0f}%" for c in cells))

    print(f"\nCollided with the crack (%)")
    print(f"{'method':22s}" + "".join(f"{s:>9.2f}" for s in args.drifts))
    for method in METHODS:
        cells = [pct([r for r in rows if r["method"] == method
                      and r["sigma"] == s], "collided") for s in args.drifts]
        print(f"{method:22s}" + "".join(f"{c:8.0f}%" for c in cells))

    print(f"\nArrived at the goal (%), which also needs knowing where it is")
    print(f"{'method':22s}" + "".join(f"{s:>9.2f}" for s in args.drifts))
    for method in METHODS:
        cells = [pct([r for r in rows if r["method"] == method
                      and r["sigma"] == s], "arrived") for s in args.drifts]
        print(f"{method:22s}" + "".join(f"{c:8.0f}%" for c in cells))

    print(f"\nwrote {len(rows)} drives to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
