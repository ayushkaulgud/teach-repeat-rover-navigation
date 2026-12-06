"""Measure encoder scaling in the flat PyBullet Husky model."""
from __future__ import annotations

import csv
from itertools import product
from math import cos, sin
from statistics import median

import numpy as np
import pybullet as bullet
import pybullet_data

from closed_loop_icp import HALF_TRACK_M, WHEEL_RADIUS_M
from recorded_demo import DT, ROOT

SPEEDS = (0.08, 0.2, 0.35, 0.55, 0.78)
TURNS = (-1.2, -1.0, -0.8, -0.65, -0.5, -0.35, -0.25, -0.125, 0.0,
         0.125, 0.25, 0.35, 0.5, 0.65, 0.8, 1.0, 1.2)


def measure(speed, yaw):
    bullet.resetSimulation()
    bullet.setAdditionalSearchPath(pybullet_data.getDataPath())
    bullet.setTimeStep(DT)
    bullet.setGravity(0, 0, -9.81)
    bullet.loadURDF("plane.urdf")
    rover = bullet.loadURDF("husky/husky.urdf", [0.0, 0.0, 0.18])
    names = {bullet.getJointInfo(rover, j)[1].decode(): j
             for j in range(bullet.getNumJoints(rover))}
    left = [names[n] for n in ("front_left_wheel", "rear_left_wheel")]
    right = [names[n] for n in ("front_right_wheel", "rear_right_wheel")]
    for side, direction in ((left, -1), (right, 1)):
        for joint in side:
            bullet.setJointMotorControl2(
                rover, joint, bullet.VELOCITY_CONTROL,
                targetVelocity=(speed + direction * HALF_TRACK_M * yaw) / WHEEL_RADIUS_M,
                force=48,
            )
    for _ in range(int(2 / DT)):
        bullet.stepSimulation()

    truth, encoder = [], []
    for _ in range(int(4 / DT)):
        velocity, angular = bullet.getBaseVelocity(rover)
        orientation = bullet.getBasePositionAndOrientation(rover)[1]
        heading = bullet.getEulerFromQuaternion(orientation)[2]
        truth.append([velocity[0] * cos(heading) + velocity[1] * sin(heading), angular[2]])
        l_rate, r_rate = (np.mean([s[1] for s in bullet.getJointStates(rover, side)])
                          for side in (left, right))
        encoder.append([(r_rate + l_rate) * WHEEL_RADIUS_M / 2,
                        (r_rate - l_rate) * WHEEL_RADIUS_M / (2 * HALF_TRACK_M)])
        bullet.stepSimulation()

    v, w = np.median(truth, axis=0)
    ev, ew = np.median(encoder, axis=0)
    return [speed, yaw, v, w, ev, ew, v / ev if abs(ev) > 0.05 else None,
            w / ew if abs(ew) > 0.05 else None]


def main():
    bullet.connect(bullet.DIRECT)
    try:
        rows = [measure(speed, yaw) for speed, yaw in product(SPEEDS, TURNS)]
    finally:
        bullet.disconnect()
    out = ROOT / "results/recovery/wheel_calibration.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["command_v", "command_w", "actual_v", "actual_w", "encoder_v",
                         "encoder_w", "ratio_v", "ratio_w"])
        writer.writerows(rows)
    straight = [r[6] for r in rows if r[1] == 0]
    turning = [r[7] for r in rows if 0.35 <= abs(r[1]) <= 0.8]
    print(f"{len(rows)} maneuvers. Median straight ratio {median(straight):.3f}. "
          f"Median turning ratio {median(turning):.3f}.")


if __name__ == "__main__":
    main()
