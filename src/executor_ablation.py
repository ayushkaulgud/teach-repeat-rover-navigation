"""Measure what each online-DMP executor design costs in shape fidelity.

Four executor designs were written during this study and three were quietly
wrong: they completed drives and looked reasonable on a plot, but deviated one
to three metres from the taught route.  This script measures all of them under
identical conditions so the iteration is reported as data rather than as a
recollection.

Designs compared:

``moving frame``
    Recompute the forcing frame from the live rover position each regeneration.
    ``DiscreteDMP2D.forcing`` rotates and scales the learned term into the frame
    spanned by the start and goal it is handed, so this rotates the
    start-to-goal direction continuously and erases the demonstrated geometry.

``phase restart``
    Keep the frame anchored but call a fresh full ``rollout`` at each
    regeneration.  A fresh rollout always replays the whole movement from phase
    one, so the taught shape restarts from the rover's current position and the
    error compounds.

``velocity warm start``
    The working design, but each regeneration is seeded with the reference
    velocity replayed from the anchor rather than starting from rest.  This was
    an attempt to remove the remaining error and made it worse.

``anchored + phase preserved``
    The shipped design: frame anchored at the first estimated pose, each
    regeneration integrating only the remaining phase interval, phase indexed by
    progress along the taught route.

Two reference points bound the comparison:

``open-loop DMP``
    ``model.rollout`` compared against the taught route, with no rover at all.
    This is the best any executor built on this model could do.

``follower on taught route``
    The shared follower tracking the taught route directly, with no DMP.  This
    isolates how much of the error is the controller rather than the executor.

The rover here is an ideal unicycle rather than Bullet, so the numbers isolate
the reference generator.  Absolute values are therefore optimistic for every
design equally; the comparison between them is the point.

Run from the repository root::

    python src/executor_ablation.py
"""

from __future__ import annotations

import csv
import json
import math
import time
from pathlib import Path

import numpy as np

from dmp import DiscreteDMP2D
from recorded_demo import ROOT, resample
from repeat_disturbance_benchmark import (
    OnlineDMPReference,
    _steer,
    load_world,
)

OUT = ROOT / "results/executor_ablation"
MINING = ROOT / "results/route_mining/summary.json"
DT = 1 / 120


# ---------------------------------------------------------------------------
# Executor variants
# ---------------------------------------------------------------------------

class MovingFrameExecutor(OnlineDMPReference):
    """Wrong design 1: the forcing frame follows the rover."""

    def _partial_rollout(self, position, phase_time):
        parameters = self.model.parameters
        if phase_time >= 0.999:
            return np.vstack((np.asarray(position, float), self.goal))
        step = (1.0 - phase_time) / (self.rollout_samples - 1)
        point = np.asarray(position, float).copy()
        velocity = np.zeros(2)
        path = [point.copy()]
        for index in range(self.rollout_samples - 1):
            phase = math.exp(-parameters.alpha_s * (phase_time + index * step))
            try:
                # The defect: the frame is spanned by the *live* point.
                forcing = self.model.forcing(phase, point, self.goal)
            except ValueError:
                forcing = np.zeros(2)
            acceleration = (parameters.alpha_z *
                            (parameters.beta_z * (self.goal - point) - velocity)
                            + forcing)
            velocity = velocity + acceleration * step
            point = point + velocity * step
            path.append(point.copy())
        return np.asarray(path)


class PhaseRestartExecutor(OnlineDMPReference):
    """Wrong design 2: each regeneration replays the whole movement."""

    def _partial_rollout(self, position, phase_time):
        del phase_time  # The defect: the remaining phase interval is discarded.
        if float(np.linalg.norm(self.goal - np.asarray(position, float))) < 1e-6:
            return np.vstack((np.asarray(position, float), self.goal))
        return self.model.rollout(np.asarray(position, float), self.goal,
                                  samples=self.rollout_samples)


class VelocityWarmStartExecutor(OnlineDMPReference):
    """Attempted improvement 3: seed each regeneration with replayed velocity."""

    def _partial_rollout(self, position, phase_time):
        parameters = self.model.parameters
        if phase_time >= 0.999:
            return np.vstack((np.asarray(position, float), self.goal))
        step = (1.0 - phase_time) / (self.rollout_samples - 1)

        point = np.asarray(self.anchor_start, float).copy()
        velocity = np.zeros(2)
        for index in range(max(int(phase_time / step), 0)):
            phase = math.exp(-parameters.alpha_s * index * step)
            try:
                forcing = self.model.forcing(phase, self.anchor_start, self.goal)
            except ValueError:
                forcing = np.zeros(2)
            velocity = velocity + (parameters.alpha_z *
                                   (parameters.beta_z * (self.goal - point) - velocity)
                                   + forcing) * step
            point = point + velocity * step

        point = np.asarray(position, float).copy()
        path = [point.copy()]
        for index in range(self.rollout_samples - 1):
            phase = math.exp(-parameters.alpha_s * (phase_time + index * step))
            try:
                forcing = self.model.forcing(phase, self.anchor_start, self.goal)
            except ValueError:
                forcing = np.zeros(2)
            feedback = np.zeros(2)
            if self.coupling is not None:
                feedback = self.coupling(point.copy(), velocity.copy(), phase)
            velocity = velocity + (parameters.alpha_z *
                                   (parameters.beta_z * (self.goal - point) - velocity)
                                   + forcing + feedback) * step
            point = point + velocity * step
            path.append(point.copy())
        return np.asarray(path)


class TaughtRouteFollower:
    """Reference point: the shared follower tracking the taught route itself."""

    def __init__(self, taught_route):
        self.taught_route = taught_route
        self.planning_ms = 0.0

    def target(self, xy, heading, world, elapsed):
        xy = np.asarray(xy, float)
        closest = int(np.argmin(np.sum((self.taught_route - xy) ** 2, axis=1)))
        cross_track = float(np.linalg.norm(self.taught_route[closest] - xy))
        look = min(closest + 13, len(self.taught_route) - 1)
        return self.taught_route[look], cross_track


DESIGNS = {
    "moving frame": MovingFrameExecutor,
    "phase restart": PhaseRestartExecutor,
    "velocity warm start": VelocityWarmStartExecutor,
    "anchored + phase preserved": OnlineDMPReference,
}


# ---------------------------------------------------------------------------
# Harness
# ---------------------------------------------------------------------------

def drive(reference, taught, start_xy, start_heading, horizon_s=160.0,
          goal_tolerance=0.3):
    position = np.asarray(start_xy, float).copy()
    heading = float(start_heading)
    trace = [position.copy()]
    for step in range(int(horizon_s / DT)):
        target, cross_track = reference.target(position, heading, None, step * DT)
        speed, turn = _steer(target, position, heading, cross_track)
        heading += turn * DT
        position = position + speed * np.array((math.cos(heading),
                                                math.sin(heading))) * DT
        if step % 6 == 0:
            trace.append(position.copy())
        if np.linalg.norm(position - taught[-1]) < goal_tolerance:
            return np.asarray(trace), "completed", step * DT
    return np.asarray(trace), "timeout", horizon_s


def deviation(trace, taught):
    distances = np.array([np.min(np.linalg.norm(taught - point, axis=1))
                          for point in trace])
    return float(np.sqrt(np.mean(distances ** 2))), float(distances.max())


def main():
    with open(MINING) as handle:
        selected = json.load(handle)["selected"][:3]
    windows = [(record["scan_start"], record["scan_stop"]) for record in selected]
    windows.append((300, 550))  # The original hand-picked route, for continuity.

    rows = []
    for scan_start, scan_stop in windows:
        world = load_world(scan_start, scan_stop)
        taught = world.reference
        model = DiscreteDMP2D.fit(taught)
        tangent = taught[1] - taught[0]
        tangent = tangent / max(float(np.linalg.norm(tangent)), 1e-9)
        normal = np.array((-tangent[1], tangent[0]))
        heading0 = math.atan2(tangent[1], tangent[0])
        label = f"{scan_start}-{scan_stop - 1}"

        # Reference point: the model itself, no rover.
        open_loop = resample(model.rollout(taught[0], taught[-1], samples=1501))
        rmse, worst = deviation(open_loop, taught)
        rows.append({"route_scans": label, "design": "open-loop DMP",
                     "start_offset_m": 0.0, "status": "n/a",
                     "deviation_rmse_m": round(rmse, 4),
                     "deviation_max_m": round(worst, 4),
                     "planning_ms": None})

        for offset in (0.0, 0.8):
            start_xy = taught[0] + normal * offset

            # Reference point: the follower alone, no DMP in the loop.
            trace, status, _ = drive(TaughtRouteFollower(taught), taught,
                                     start_xy, heading0)
            rmse, worst = deviation(trace, taught)
            rows.append({"route_scans": label,
                         "design": "follower on taught route",
                         "start_offset_m": offset, "status": status,
                         "deviation_rmse_m": round(rmse, 4),
                         "deviation_max_m": round(worst, 4),
                         "planning_ms": 0.0})

            for name, factory in DESIGNS.items():
                reference = factory(model, start_xy, taught[-1], taught)
                began = time.perf_counter()
                trace, status, _ = drive(reference, taught, start_xy, heading0)
                elapsed_ms = (time.perf_counter() - began) * 1000.0
                rmse, worst = deviation(trace, taught)
                rows.append({
                    "route_scans": label, "design": name,
                    "start_offset_m": offset, "status": status,
                    "deviation_rmse_m": round(rmse, 4),
                    "deviation_max_m": round(worst, 4),
                    "planning_ms": round(getattr(reference, "planning_ms", 0.0), 3),
                })
                print(f"  {label:12} {name:28} offset={offset:.1f} "
                      f"{status:9} rmse={rmse:.3f}", flush=True)

    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / "trials.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    summary = {
        "purpose": ("Measure what each online-DMP executor design costs in "
                    "shape fidelity, so the iteration is reported as data."),
        "rover": ("Ideal unicycle driven by the benchmark's own _steer, not "
                  "PyBullet. Absolute values are optimistic for every design "
                  "equally; the comparison between designs is the point."),
        "routes": [f"{a}-{b - 1}" for a, b in windows],
        "designs": {},
    }
    for design in ["open-loop DMP", "follower on taught route", *DESIGNS]:
        subset = [r for r in rows if r["design"] == design]
        values = [r["deviation_rmse_m"] for r in subset]
        summary["designs"][design] = {
            "runs": len(subset),
            "median_deviation_rmse_m": round(float(np.median(values)), 4),
            "worst_deviation_rmse_m": round(float(np.max(values)), 4),
            "timeouts": sum(1 for r in subset if r["status"] == "timeout"),
        }
    with open(OUT / "summary.json", "w") as handle:
        json.dump(summary, handle, indent=2)

    print()
    for design, block in summary["designs"].items():
        print(f"{design:30} median={block['median_deviation_rmse_m']:.3f} m  "
              f"worst={block['worst_deviation_rmse_m']:.3f} m  "
              f"timeouts={block['timeouts']}")


if __name__ == "__main__":
    main()
