"""AGV controller entry point.

Mode comes from the LM_MODE environment variable, or else the first controller argument:
  teleop  drive with the arrow keys (GUI)
  smoke   short scripted drive that checks every sensor and writes results/smoke.json
  b1      odometry drift experiment (see lastmeter/exp_b1.py)
  b2      stopping-distance experiment (see lastmeter/exp_b2.py)
  vision  task-card / item recognition test (see lastmeter/exp_vision.py)
  nav     navigation stop-accuracy test; park  parking test (see lastmeter/exp_nav.py)
  avoid   obstacle test; mission  the full delivery mission (lastmeter/mission.py)
"""
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402
from controller import Keyboard, Robot  # noqa: E402

from lastmeter.robot_io import RobotIO  # noqa: E402
from lastmeter.truth import TruthListener  # noqa: E402

robot = Robot()
io = RobotIO(robot)
mode = os.environ.get("LM_MODE") or (sys.argv[1] if len(sys.argv) > 1 else "teleop")


def teleop():
    kb = Keyboard()
    kb.enable(io.dt_ms)
    print("teleop: arrow keys to drive, space to stop")
    v = w = 0.0
    while io.step():
        k = kb.getKey()
        if k == Keyboard.UP:
            v, w = 0.4, 0.0
        elif k == Keyboard.DOWN:
            v, w = -0.3, 0.0
        elif k == Keyboard.LEFT:
            v, w = 0.0, 1.0
        elif k == Keyboard.RIGHT:
            v, w = 0.0, -1.0
        elif k == ord(" "):
            v = w = 0.0
        io.set_velocity(v, w)


def smoke():
    truth = TruthListener(robot, io.dt_ms)
    io.enable_camera(True)
    for _ in range(10):
        io.step()
    s0 = io.scan()
    report_start = {"near_hits_at_start": int(np.sum(s0 < 0.35)), "min_range_at_start": float(np.nanmin(s0))}
    plan = [(2.0, 0.3, 0.0), (2.0, 0.0, 0.8), (1.0, 0.0, 0.0)]  # (seconds, v, w)
    report = dict(report_start)
    t0 = io.time()
    seg, seg_start = 0, t0
    while io.step() and seg < len(plan):
        dur, v, w = plan[seg]
        io.set_velocity(v, w)
        if io.time() - seg_start >= dur:
            seg, seg_start = seg + 1, io.time()
    io.stop()
    for _ in range(5):
        io.step()
    scan = io.scan()
    finite = scan[np.isfinite(scan)]
    img = io.image_bgr()
    report.update({
        "time": io.time(),
        "wheel_angles": io.wheel_angles(),
        "truth_pose": truth.update(),
        "lidar_points": int(scan.size),
        "lidar_finite": int(finite.size),
        "lidar_min_max": [float(finite.min()), float(finite.max())] if finite.size else None,
        "lidar_front_range": float(scan[0]),
        "camera_shape": list(img.shape),
        "camera_mean": float(img.mean()),
    })
    out = ROOT / "results" / "smoke.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(report, indent=2))
    print("SMOKE", json.dumps(report))


def b1():
    from lastmeter import exp_b1
    exp_b1.run(robot, io)


def b2():
    from lastmeter import exp_b2
    exp_b2.run(robot, io)


def vision():
    from lastmeter import exp_vision
    exp_vision.run(robot, io)


def nav():
    from lastmeter import exp_nav
    exp_nav.run(robot, io, "nav")


def park():
    from lastmeter import exp_nav
    exp_nav.run(robot, io, "park")


def avoid():
    from lastmeter import exp_nav
    exp_nav.run(robot, io, "avoid")


def mission():
    from lastmeter import exp_mission
    exp_mission.run(robot, io)


{"teleop": teleop, "smoke": smoke, "b1": b1, "b2": b2, "vision": vision, "nav": nav, "park": park,
 "avoid": avoid, "mission": mission}[mode]()
