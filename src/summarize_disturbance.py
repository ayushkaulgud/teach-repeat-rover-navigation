"""Print the disturbance study as a plain table for the write-up.

Reports what the trials actually contain, including the cases where a method
loses.  Run after ``repeat_disturbance_benchmark.py``::

    python src/summarize_disturbance.py
"""

from __future__ import annotations

import csv
from statistics import median

from navigation_metrics import wilson_interval
from recorded_demo import ROOT

OUT = ROOT / "results/disturbance"
METHODS = ("Direct waypoints", "Local A*", "Online DMP",
           "Online obstacle-aware DMP")
LEVELS = ("none", "noise_mid", "noise_high", "drift", "dropout", "combined")


def _median(rows, key):
    values = [float(r[key]) for r in rows if r.get(key)]
    return median(values) if values else float("nan")


def main():
    rows = list((OUT / "trials.csv").open(newline="")) and \
        list(csv.DictReader((OUT / "trials.csv").open(newline="")))
    print(f"{len(rows)} attempts\n")

    for obstacle, heading in (("0", "TAUGHT ROUTE UNCHANGED"),
                              ("1", "OBSTACLE ADDED AT REPEAT TIME")):
        print("=" * 92)
        print(heading)
        print("=" * 92)
        print(f"{'disturbance':12} {'method':28} {'comp%':>6} {'95% CI':>14} "
              f"{'coll':>5} {'devRMSE':>8} {'effort':>7}")
        for level in LEVELS:
            present = False
            for method in METHODS:
                subset = [r for r in rows if r["disturbance"] == level
                          and r["method"] == method
                          and r["repeat_obstacle"] == obstacle]
                if not subset:
                    continue
                present = True
                done = [r for r in subset if r["status"] == "completed"]
                low, high = wilson_interval(len(done), len(subset))
                interval = (f"[{100 * low:.0f},{100 * high:.0f}]"
                            if low is not None else "n/a")
                print(f"{level:12} {method:28} "
                      f"{100 * len(done) / len(subset):5.0f}% {interval:>14} "
                      f"{sum(1 for r in subset if r['status'] == 'collision'):5d} "
                      f"{_median(done, 'route_deviation_rmse_m'):8.3f} "
                      f"{_median(done, 'steering_effort_rad'):7.2f}")
            if present:
                print()


if __name__ == "__main__":
    main()
