"""Referee (Webots supervisor).

Broadcasts the AGV's ground-truth pose for evaluation, and ends the run when asked.
Environment variables (set when launching Webots in batch mode):
  LM_QUIT_AFTER  simulated seconds after which the simulation quits (default: never)
  LM_SCENE       JSON {"DEF_NAME": [x, y] or [x, y, yaw], ...}: move these objects before the run starts
  LM_CARD        task-card tag id shown on the card stand
  LM_ITEMS       JSON list: LM_ITEMS[station] = index of the item box placed at that station
  LM_EMPTY       station index whose item box is taken away
  LM_ITEM_COLOUR JSON [item index, [r, g, b]]: repaint one item box (its tag stays)
  LM_MOVER       JSON {"from": [x, y], "to": [x, y], "speed": m/s, "trigger": m, "after": s}: push the MOVER
                 (optional "halt": [share of the way, seconds] stops the push there; "turn": [x, y] is then the new goal)
                 box from -> to once the AGV is within `trigger` of the crossing midpoint (not before `after`)
  LM_QUIT_ON_DONE 1: end the run 3 s after the robot logs DONE instead of waiting for LM_QUIT_AFTER
  LM_MOVIE       mp4 path: record the 3D view (needs rendering) with the robot's status log overlaid
  LM_REFEREE_OUT JSON path: contacts with obstacles and minimum clearance (rewritten every second)
"""
import json
import math
import os
import struct

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from controller import Supervisor  # noqa: E402

from lastmeter import arena as A  # noqa: E402

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
agv = sup.getFromDef("AGV")
tx = sup.getDevice("truth_tx")
quit_after = float(os.environ.get("LM_QUIT_AFTER", "inf"))



def place(name, xy):
    node = sup.getFromDef(name)
    field = node.getField("translation")
    z = field.getSFVec3f()[2]
    field.setSFVec3f([xy[0], xy[1], z])
    if len(xy) > 2:
        node.getField("rotation").setSFRotation([0, 0, 1, xy[2]])
    node.resetPhysics()


for name, xy in json.loads(os.environ.get("LM_SCENE", "{}")).items():
    place(name, xy)
if "LM_ITEMS" in os.environ:
    for station, item in enumerate(json.loads(os.environ["LM_ITEMS"])):
        place(f"ITEM_{item}", A.item_xy(station))
if "LM_EMPTY" in os.environ:
    place(f"ITEM_{json.loads(os.environ['LM_ITEMS'])[int(os.environ['LM_EMPTY'])]}", [10, 5])
if "LM_ITEM_COLOUR" in os.environ:
    idx, rgb = json.loads(os.environ["LM_ITEM_COLOUR"])
    box = sup.getFromDef(f"ITEM_{idx}").getField("children").getMFNode(0)
    box.getField("appearance").getSFNode().getField("baseColor").setSFColor(rgb)
if "LM_CARD" in os.environ:
    shape = sup.getFromDef("CARD_TAG").getField("children").getMFNode(0)
    tex = shape.getField("appearance").getSFNode().getField("baseColorMap").getSFNode()
    tex.getField("url").setMFString(0, f"textures/tag36h11_{int(os.environ['LM_CARD']):02d}.png")



def rect_point_dist(cx, cy, hx, hy, px, py):
    """Distance from a point to an axis-aligned rectangle (0 if inside)."""
    dx = max(abs(px - cx) - hx, 0.0)
    dy = max(abs(py - cy) - hy, 0.0)
    return math.hypot(dx, dy)


def clearance(x, y, yaw, ox, oy, half):
    """Separation between the robot footprint and an axis-aligned square obstacle (vertex checks both ways)."""
    fp = A.footprint_corners(x, y, yaw)
    d1 = min(rect_point_dist(ox, oy, half, half, px, py) for px, py in fp)
    c, s_ = math.cos(-yaw), math.sin(-yaw)
    d2 = math.inf
    for qx, qy in ((ox + half, oy + half), (ox + half, oy - half), (ox - half, oy + half), (ox - half, oy - half)):
        rx, ry = c * (qx - x) - s_ * (qy - y), s_ * (qx - x) + c * (qy - y)
        d2 = min(d2, rect_point_dist(0, 0, A.ROBOT_LENGTH / 2, A.ROBOT_WIDTH / 2, rx, ry))
    return min(d1, d2)


mover_cfg = json.loads(os.environ["LM_MOVER"]) if "LM_MOVER" in os.environ else None
mover = sup.getFromDef("MOVER")
mover_active = False
mover_started_at = None
halt_until = None
target = None
obstacles = [(f"OBS_{k}", A.STATIC_OBSTACLE_SIZE / 2) for k in range(3)] + [("MOVER", A.MOVER_SIZE / 2)]
ref_out = os.environ.get("LM_REFEREE_OUT")
stats = {"contacts": 0, "contacts_by": {}, "min_clearance": math.inf, "min_clearance_to": None,
         "mover_started_at": None}
in_contact = {name: False for name, _ in obstacles}
last_write = 0.0
status_rx = sup.getDevice("status_rx")
status_rx.enable(dt)
status_lines = []
movie = os.environ.get("LM_MOVIE")
done_at = None
quit_on_done = os.environ.get("LM_QUIT_ON_DONE") == "1"
if movie:
    sup.movieStartRecording(movie, 1280, 720, 0, 90, 1, False)


def overlay(t):
    sup.setLabel(0, f"Last Meter Sim  t = {t:5.1f} s", 0.01, 0.01, 0.06, 0x202020, 0.0, "Arial")
    for i, line in enumerate(status_lines[-8:]):
        sup.setLabel(1 + i, line, 0.01, 0.07 + 0.045 * i, 0.05, 0x0B3D91, 0.0, "Lucida Console")


def finish():
    if movie:
        sup.movieStopRecording()
        while not sup.movieIsReady():
            sup.step(dt)

while sup.step(dt) != -1:
    x, y, _ = agv.getPosition()
    r = agv.getOrientation()          # 3x3 row-major
    yaw = math.atan2(r[3], r[0])
    t = sup.getTime()
    tx.send(struct.pack("4d", t, x, y, yaw))
    if mover_cfg:
        fx, fy = mover_cfg["from"]
        gx, gy = mover_cfg["to"]
        mx, my = (fx + gx) / 2, (fy + gy) / 2
        if (not mover_active and mover_started_at is None and t >= mover_cfg.get("after", 0.0)
                and math.hypot(x - mx, y - my) < mover_cfg["trigger"]):
            mover_active, mover_started_at = True, t
            stats["mover_started_at"] = t
            place("MOVER", [fx, fy])
        if mover_active and "halt" in mover_cfg and halt_until is None:
            px, py, _ = mover.getField("translation").getSFVec3f()
            if math.hypot(px - fx, py - fy) >= mover_cfg["halt"][0] * math.hypot(gx - fx, gy - fy):
                halt_until = t + mover_cfg["halt"][1]
                target = mover_cfg.get("turn", [gx, gy])
        if mover_active and target is not None:
            gx, gy = target
        if mover_active and not (halt_until is not None and t < halt_until):
            f = mover.getField("translation")
            px, py, pz = f.getSFVec3f()
            d = math.hypot(gx - px, gy - py)
            step = mover_cfg["speed"] * dt / 1000
            if d <= step:
                f.setSFVec3f([gx, gy, pz])
                mover_active = False
            else:
                f.setSFVec3f([px + step * (gx - px) / d, py + step * (gy - py) / d, pz])
    while status_rx.getQueueLength() > 0:
        status_lines.append(status_rx.getString())
        status_rx.nextPacket()
    if movie:
        overlay(t)
    if ref_out:
        for name, half in obstacles:
            ox, oy, _ = sup.getFromDef(name).getPosition()
            if abs(ox) > A.ARENA_X / 2:
                continue
            c = clearance(x, y, yaw, ox, oy, half)
            if c < stats["min_clearance"]:
                stats["min_clearance"], stats["min_clearance_to"] = c, name
            touching = c < 0.005
            if touching and not in_contact[name]:
                stats["contacts"] += 1
                stats["contacts_by"][name] = stats["contacts_by"].get(name, 0) + 1
            in_contact[name] = touching
        if t - last_write >= 1.0:
            last_write = t
            with open(ref_out, "w") as fh:
                json.dump(stats, fh)
    if (movie or quit_on_done) and status_lines and "DONE" in status_lines[-1] and done_at is None:
        done_at = t
    if t >= quit_after or (done_at is not None and t > done_at + 3.0):
        if ref_out:
            with open(ref_out, "w") as fh:
                json.dump(stats, fh)
        finish()
        sup.simulationQuit(0)
        break
