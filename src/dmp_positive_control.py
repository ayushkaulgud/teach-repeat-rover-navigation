"""A positive control: does the DMP's dynamics buy anything, anywhere?

Every crevice experiment rolled a DMP out once, froze it to a polyline and
handed that to a planner. The three stored forms then came out identical,
which was reported as a finding about representations and is nothing of the
kind: measured directly, the three guides cross the same gap on 100 of 100
layouts and sit 0.16 to 0.34 m apart in a cost field whose falloff is 1.5 m.
A planner cannot tell them apart, so the null says only that the crevice task
never asked a DMP for anything a polyline could not supply.

This asks whether the DMP implementation is sound, in a task built so that its
dynamics are the only thing that can help: the movement is disturbed halfway
through and nothing is allowed to replan.

Three executors, one follower, same speed limit, same disturbance:

``fixed_replay``        tracks the demonstrated polyline, indexed by step. It
                        has no way to know anything changed.
``reanchored_replay``   on disturbance, rigidly shifts the remainder so it
                        begins where the rover now is, and shears it so it
                        still ends at the goal. This is the strongest thing a
                        static path can do.
``online_dmp``          keeps the transformation system's state and continues
                        from where the rover is, towards wherever the goal now
                        is, preserving phase.

Usage:
    python src/dmp_positive_control.py
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_world import load_demonstrations
from dmp import DiscreteDMP2D, DMPParameters, OnlineDMP2D

EXECUTORS = ("fixed_replay", "reanchored_replay", "online_dmp")
STEPS = 600
MAX_SPEED = 0.06          # metres per control step
DISTURB_AT = 0.45         # fraction of the movement


def resample(path: np.ndarray, n: int) -> np.ndarray:
    path = np.asarray(path, float)
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    query = np.linspace(0.0, arc[-1], n)
    return np.column_stack([np.interp(query, arc, path[:, a]) for a in range(2)])


def shear_to_goal(path: np.ndarray, start: np.ndarray,
                  goal: np.ndarray) -> np.ndarray:
    """Translate a path to a new start and linearly shear it onto a new goal."""
    path = np.asarray(path, float)
    shifted = path + (start - path[0])
    if len(shifted) < 2:
        return shifted
    t = np.linspace(0.0, 1.0, len(shifted))[:, None]
    return shifted + t * (goal - shifted[-1])


def drive(executor: str, nominal: np.ndarray, model: DiscreteDMP2D,
          start: np.ndarray, goal: np.ndarray, *, push: np.ndarray,
          new_goal: np.ndarray | None) -> dict:
    """Run one disturbed movement and measure what it cost to recover."""
    disturb_step = int(DISTURB_AT * STEPS)
    position = start.astype(float).copy()
    travelled = [position.copy()]
    reference = nominal.copy()
    live_goal = goal.astype(float).copy()
    online = OnlineDMP2D(model, start, goal, STEPS) if executor == "online_dmp" else None
    recovery_step = None

    for step in range(1, STEPS):
        if step == disturb_step:
            position = position + push
            travelled.append(position.copy())
            if new_goal is not None:
                live_goal = np.asarray(new_goal, float)
            if executor == "reanchored_replay":
                reference = np.vstack([reference[:step],
                                       shear_to_goal(reference[step:], position,
                                                     live_goal)])
            if online is not None:
                online.displace(position)
                if new_goal is not None:
                    online.retarget(live_goal)

        if online is not None:
            target = online.step()
        else:
            target = reference[min(step, len(reference) - 1)]

        delta = target - position
        distance = float(np.linalg.norm(delta))
        if distance > MAX_SPEED:
            delta = delta / distance * MAX_SPEED
        position = position + delta
        travelled.append(position.copy())

        if (recovery_step is None and step > disturb_step
                and float(np.linalg.norm(position - nominal[min(step, len(nominal) - 1)]))
                < 0.25):
            recovery_step = step

    path = np.asarray(travelled)
    tail = path[disturb_step:]
    nominal_tail = nominal[min(disturb_step, len(nominal) - 1):]
    deviation = np.min(np.linalg.norm(
        tail[:, None, :] - nominal_tail[None, :, :], axis=2), axis=1)
    heading = np.unwrap(np.arctan2(*np.diff(path, axis=0)[:, ::-1].T))
    turn = np.diff(heading)
    return dict(
        executor=executor,
        reached=int(float(np.linalg.norm(path[-1] - live_goal)) <= 0.30),
        final_goal_error_m=round(float(np.linalg.norm(path[-1] - live_goal)), 4),
        recovery_steps=(-1 if recovery_step is None else recovery_step - disturb_step),
        max_deviation_m=round(float(deviation.max()), 4),
        steering_effort_deg=round(float(np.degrees(np.sum(np.abs(turn)))), 1),
        worst_curvature_jump_deg=round(
            float(np.degrees(np.max(np.abs(np.diff(turn))))), 2),
        path_length_m=round(float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))), 3),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos_branching.json")
    parser.add_argument("--out", default="results/crevice/dmp_positive_control.csv")
    args = parser.parse_args()

    demos = load_demonstrations(args.demos)
    rows: list[dict] = []

    for demo in demos:
        nominal = resample(demo.path, STEPS)
        model = DiscreteDMP2D.fit(nominal, DMPParameters())
        start, goal = nominal[0], nominal[-1]
        axis = goal - start
        axis = axis / (np.linalg.norm(axis) or 1.0)
        normal = np.array((-axis[1], axis[0]))
        cases = {
            # The control for the control: with nothing disturbed, any
            # difference in steering effort is the DMP smoothing the raw mouse
            # drag, not the DMP adapting to anything.
            "undisturbed": (np.zeros(2), None),
            "push_1.5m": (1.5 * normal, None),
            "push_3.0m": (3.0 * normal, None),
            "goal_moved_2m": (np.zeros(2), goal + 2.0 * normal),
            "both": (1.5 * normal, goal + 2.0 * normal),
        }
        for name, (push, moved) in cases.items():
            for executor in EXECUTORS:
                row = drive(executor, nominal, model, start, goal,
                            push=push, new_goal=moved)
                row.update(demo=demo.index, case=name)
                rows.append(row)
        print(f"  demo {demo.index} done", flush=True)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    for case in ("undisturbed", "push_1.5m", "push_3.0m", "goal_moved_2m", "both"):
        print(f"\n{case}")
        print(f"  {'executor':20s}{'reached':>9s}{'goal err':>10s}"
              f"{'recovery':>10s}{'max dev':>9s}{'steering':>10s}{'worst jump':>12s}")
        for executor in EXECUTORS:
            subset = [r for r in rows if r["case"] == case and r["executor"] == executor]
            recoveries = [r["recovery_steps"] for r in subset if r["recovery_steps"] >= 0]
            print(f"  {executor:20s}"
                  f"{100 * np.mean([r['reached'] for r in subset]):8.0f}%"
                  f"{np.median([r['final_goal_error_m'] for r in subset]):9.2f}m"
                  f"{(np.median(recoveries) if recoveries else float('nan')):9.0f} "
                  f"{np.median([r['max_deviation_m'] for r in subset]):8.2f}m"
                  f"{np.median([r['steering_effort_deg'] for r in subset]):9.0f}d"
                  f"{np.median([r['worst_curvature_jump_deg'] for r in subset]):11.2f}d")
    print(f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
