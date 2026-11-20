"""Controller side of the B1 experiment (odometry drift and its correction).

Drives an open-loop route and logs, at every LiDAR scan:
  truth pose (referee, evaluation only), raw wheel odometry (geometric track width),
  calibrated wheel odometry (effective track width), and odometry + scan-to-map ICP.

Environment:
  LM_ROUTE   calib | straight | spin | square
  LM_PARAM   route speed: m/s for straight and square, rad/s for spin and calib
  LM_TRACK   calibrated effective track width (m); defaults to the geometric value
  LM_OUT     CSV path (calib also writes a JSON next to it)
"""
import csv
import json
import math
import os

from .odometry import WheelOdometry
from .robot_io import LIDAR_PERIOD_MS, TRACK_WIDTH
from .scan_match import Localizer, MapMatcher, scan_to_points
from .truth import TruthListener


def route_segments(route: str, p: float):
    """Open-loop (duration s, v m/s, w rad/s) segments."""
    if route == "straight":
        return [(3.0 / p, p, 0.0)]
    if route in ("spin", "calib"):
        turns = 3 if route == "calib" else 2
        return [(turns * 2 * math.pi / p, 0.0, p)]
    if route == "square":
        w = 0.8
        seg = []
        for _ in range(4):
            seg += [(1.0 / p, p, 0.0), (0.4, 0.0, 0.0), (math.pi / 2 / w, 0.0, w), (0.4, 0.0, 0.0)]
        return seg
    raise ValueError(route)


def run(robot, io):
    route = os.environ["LM_ROUTE"]
    p = float(os.environ["LM_PARAM"])
    track_cal = float(os.environ.get("LM_TRACK", TRACK_WIDTH))
    out = os.environ["LM_OUT"]
    truth = TruthListener(robot, io.dt_ms)
    angles = io.scan_angles()

    # settle, then align every estimator with the true start pose (we measure drift, not initialisation)
    for _ in range(20):
        io.step()
    t0 = truth.update()
    wa = io.wheel_angles()
    raw = WheelOdometry()
    raw.reset(t0[1], t0[2], t0[3], wa)
    cal = WheelOdometry(track_width=track_cal)
    cal.reset(t0[1], t0[2], t0[3], wa)
    loc_odo = WheelOdometry(track_width=track_cal)
    loc_odo.reset(t0[1], t0[2], t0[3], wa)
    loc = Localizer(loc_odo, MapMatcher())

    # check the scan really lines up with the map at the true start pose
    pts = scan_to_points(io.scan(), angles)
    _, info0 = loc.matcher.match(pts, (t0[1], t0[2], t0[3]))

    rows = []
    segs = route_segments(route, p)
    seg_i, seg_t = 0, io.time()
    last_scan_t = -1.0
    enc_yaw_total = 0.0      # yaw implied by the encoders with the geometric track width
    icp_yaw_total = 0.0      # yaw tracked by the localiser
    prev_raw_yaw, prev_loc_yaw = raw.yaw, loc.yaw
    while io.step():
        if seg_i >= len(segs):
            break
        dur, v, w = segs[seg_i]
        io.set_velocity(v, w)
        if io.time() - seg_t >= dur:
            seg_i, seg_t = seg_i + 1, io.time()
        wa = io.wheel_angles()
        raw.update(wa)
        cal.update(wa)
        loc.predict(wa)
        enc_yaw_total += math.atan2(math.sin(raw.yaw - prev_raw_yaw), math.cos(raw.yaw - prev_raw_yaw))
        prev_raw_yaw = raw.yaw
        t = io.time()
        if t - last_scan_t >= LIDAR_PERIOD_MS / 1000 - 1e-6:
            last_scan_t = t
            ok = loc.correct(scan_to_points(io.scan(), angles))
            icp_yaw_total += math.atan2(math.sin(loc.yaw - prev_loc_yaw), math.cos(loc.yaw - prev_loc_yaw))
            prev_loc_yaw = loc.yaw
            tr = truth.update()
            rows.append([t, *tr[1:], *raw.pose, *cal.pose, *loc.pose, int(ok),
                         loc.last_info["rms"] if loc.last_info else float("nan")])
    io.stop()
    for _ in range(30):
        io.step()

    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t", "tx", "ty", "tyaw", "rx", "ry", "ryaw", "cx", "cy", "cyaw",
                     "lx", "ly", "lyaw", "icp_ok", "icp_rms"])
        wr.writerows(rows)
    meta = {"route": route, "param": p, "track_cal": track_cal, "start_match": info0}
    if route == "calib":
        # effective track width from what the robot itself can measure (encoders vs LiDAR)
        meta["enc_yaw_total"] = enc_yaw_total
        meta["icp_yaw_total"] = icp_yaw_total
        meta["track_effective_icp"] = TRACK_WIDTH * enc_yaw_total / icp_yaw_total
    with open(out.replace(".csv", ".json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("B1 done", json.dumps(meta))
