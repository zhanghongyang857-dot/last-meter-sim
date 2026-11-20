"""Referee (Webots supervisor).

Broadcasts the AGV's ground-truth pose for evaluation, and ends the run when asked.
Environment variables (set when launching Webots in batch mode):
  LM_QUIT_AFTER  simulated seconds after which the simulation quits (default: never)
  LM_SCENE       JSON {"DEF_NAME": [x, y] or [x, y, yaw], ...}: move these objects before the run starts
  LM_CARD        task-card tag id shown on the card stand
  LM_ITEMS       JSON list: LM_ITEMS[station] = index of the item box placed at that station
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
if "LM_CARD" in os.environ:
    shape = sup.getFromDef("CARD_TAG").getField("children").getMFNode(0)
    tex = shape.getField("appearance").getSFNode().getField("baseColorMap").getSFNode()
    tex.getField("url").setMFString(0, f"textures/tag36h11_{int(os.environ['LM_CARD']):02d}.png")

while sup.step(dt) != -1:
    x, y, _ = agv.getPosition()
    r = agv.getOrientation()          # 3x3 row-major
    yaw = math.atan2(r[3], r[0])
    tx.send(struct.pack("4d", sup.getTime(), x, y, yaw))
    if sup.getTime() >= quit_after:
        sup.simulationQuit(0)
        break
