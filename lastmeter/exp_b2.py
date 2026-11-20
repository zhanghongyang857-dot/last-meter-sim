"""Controller side of the B2 experiment (stopping distance with a 12 Hz LiDAR).

The robot accelerates along y = START.y towards a box and brakes as soon as a LiDAR scan
shows the box inside the trigger distance. Logged per run (truth used only for evaluation):
  t_cross   first time the true front gap fell below the trigger distance (truth aligned to the robot clock)
  t_detect  scan time at which the robot saw it (and commanded the stop)
  t_stop    time the robot came to rest
  travel_cross_to_stop, travel_detect_to_stop, final_gap

Environment: LM_PARAM speed (m/s), LM_DECEL decel limit (m/s^2, 0 = physics only),
LM_TRIGGER trigger gap (m), LM_OBS_X box centre x, LM_OUT JSON path.
"""
import json
import math
import os

import numpy as np

from . import arena as A
from .robot_io import LIDAR_PERIOD_MS
from .truth import TruthListener

HALF_LEN = A.ROBOT_LENGTH / 2


def front_gap(scan, angles, half_width=0.35):
    """Smallest gap (m) between the robot's front and a LiDAR point inside its driving corridor."""
    x = scan * np.cos(angles)
    y = scan * np.sin(angles)
    ok = np.isfinite(scan) & (x > 0) & (np.abs(y) < half_width)
    return float(x[ok].min() - HALF_LEN) if ok.any() else math.inf


def run(robot, io):
    v = float(os.environ["LM_PARAM"])
    decel = float(os.environ.get("LM_DECEL", "0"))
    trigger = float(os.environ.get("LM_TRIGGER", "1.0"))
    obs_x = float(os.environ["LM_OBS_X"])
    out = os.environ["LM_OUT"]
    io.accel_limit = decel or None
    truth = TruthListener(robot, io.dt_ms)
    angles = io.scan_angles()
    face = obs_x - A.STATIC_OBSTACLE_SIZE / 2

    for _ in range(20):
        io.step()
    t_cross = t_detect = t_stop = None
    x_cross = x_detect = None
    last_scan = -1.0
    prev_x = None
    speed_at_detect = None
    while io.step():
        tr = truth.update()
        # the referee's packet arrives one step late: carry the truth forward to the robot's clock
        t = io.time()
        x = tr[1] + (tr[1] - prev_x if prev_x is not None else 0.0) * ((t - tr[0]) / (io.dt_ms / 1000)) \
            if prev_x is not None else tr[1]
        x_truth = tr[1]
        gap_true = face - (x + HALF_LEN)
        if t_cross is None and gap_true <= trigger:
            t_cross, x_cross = t, x
        if t_detect is None:
            io.set_velocity(v, 0.0)
            if io.time() - last_scan >= LIDAR_PERIOD_MS / 1000 - 1e-6:
                last_scan = io.time()
                if front_gap(io.scan(), angles) <= trigger:
                    t_detect, x_detect = t, x
                    speed_at_detect = (x_truth - prev_x) / (io.dt_ms / 1000) if prev_x is not None else None
        else:
            io.set_velocity(0.0, 0.0)
            if prev_x is not None and abs(x_truth - prev_x) < 1e-4 and t_stop is None and t - t_detect > 0.1:
                t_stop, x_stop = t, x_truth
                break
        prev_x = x_truth
        if t > 40:
            break
    res = {
        "speed": v, "decel_limit": decel, "trigger": trigger, "obs_x": obs_x,
        "speed_at_detect": speed_at_detect,
        "t_cross": t_cross, "t_detect": t_detect, "t_stop": t_stop,
        "detect_delay": (t_detect - t_cross) if t_detect and t_cross else None,
        "travel_cross_to_stop": (x_stop - x_cross) if t_stop else None,
        "travel_detect_to_stop": (x_stop - x_detect) if t_stop else None,
        "final_gap": (face - (x_stop + HALF_LEN)) if t_stop else None,
    }
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        json.dump(res, f, indent=2)
    print("B2 done", json.dumps(res))
