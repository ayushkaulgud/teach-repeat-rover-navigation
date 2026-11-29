"""Does local autonomy ever fail here, and does a human demonstration help?

This is the probe that has to run before any method comparison is worth
building.  If a local planner solves every recorded layout from every start
pose, then nothing needed a human, there was no manoeuvre worth storing, and
the premise of the study is empty.  If it fails where a global planner succeeds,
the failures are the regime in which the stored demonstration earns its keep.

Usage:
    python src/crevice_autonomy_probe.py --demos data/crevice/demos.json
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_planners import SensorModel, drive_local, plan_global
from crevice_world import load_demonstrations, rounded_ends

SENSOR_RANGES_M = (3.0, 5.0, 8.0, 20.0)
START_OFFSETS_M = (-1.5, -0.75, 0.0, 0.75, 1.5)
HEADING_OFFSETS_DEG = (-25.0, 0.0, 25.0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos.json")
    parser.add_argument("--out", default="results/crevice/autonomy_probe.csv")
    parser.add_argument("--resolution", type=float, default=0.10)
    args = parser.parse_args()

    demos = load_demonstrations(args.demos)
    rows: list[dict] = []

    print(f"{len(demos)} demonstrations\n")
    for demo in demos:
        layout = demo.layout
        human_clearance = layout.path_clearance(demo.path)
        reference = plan_global(layout, resolution=args.resolution)
        print(f"demo #{demo.index}: {demo.n_crevices} crevice(s), "
              f"human path {demo.length_m:.1f} m at {human_clearance:.2f} m clearance, "
              f"ends {rounded_ends(layout, demo.path)}")
        if reference is None:
            print("    global A* found no route at all -- layout is infeasible\n")
            continue
        global_length = float(np.sum(np.linalg.norm(np.diff(reference, axis=0), axis=1)))
        print(f"    global A* (full map): {global_length:.1f} m, "
              f"ends {rounded_ends(layout, reference)}")

        for sensor_range in SENSOR_RANGES_M:
            sensor = SensorModel(range_m=sensor_range)
            outcomes: list[str] = []
            for dx in START_OFFSETS_M:
                for dheading in HEADING_OFFSETS_DEG:
                    perturbed = layout.replace_start(
                        float(layout.start[0] + dx), float(layout.start[1]),
                        layout.start_heading + np.radians(dheading))
                    if perturbed.clearance(*perturbed.start) <= 0.0:
                        continue
                    result = drive_local(perturbed, sensor=sensor,
                                         resolution=args.resolution)
                    outcomes.append("ok" if result.success else "fail")
                    rows.append(dict(
                        demo=demo.index, n_crevices=demo.n_crevices,
                        sensor_range_m=sensor_range, start_dx_m=dx,
                        start_dheading_deg=dheading,
                        success=int(result.success), reason=result.reason,
                        distance_m=round(result.distance_m, 3),
                        min_clearance_m=round(result.min_clearance_m, 3),
                        replans=result.replans,
                        human_length_m=round(demo.length_m, 3),
                        global_length_m=round(global_length, 3),
                    ))
            n = len(outcomes)
            ok = outcomes.count("ok")
            detour = [r["distance_m"] / r["global_length_m"] for r in rows
                      if r["demo"] == demo.index
                      and r["sensor_range_m"] == sensor_range and r["success"]]
            extra = f", median {np.median(detour):.2f}x global" if detour else ""
            print(f"    local, {sensor_range:4.1f} m horizon: {ok}/{n} reached goal{extra}")
        print()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {len(rows)} trials to {out}")

    for sensor_range in SENSOR_RANGES_M:
        subset = [r for r in rows if r["sensor_range_m"] == sensor_range]
        ok = sum(r["success"] for r in subset)
        print(f"  {sensor_range:4.1f} m horizon: {ok}/{len(subset)} "
              f"({100 * ok / max(len(subset), 1):.0f}%)")
    reasons: dict[str, int] = {}
    for row in rows:
        if not row["success"]:
            reasons[row["reason"]] = reasons.get(row["reason"], 0) + 1
    if reasons:
        print("\nfailure modes:")
        for reason, count in sorted(reasons.items(), key=lambda kv: -kv[1]):
            print(f"  {count:4d}  {reason}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
