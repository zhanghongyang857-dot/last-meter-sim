"""Referee (Webots supervisor).

Broadcasts the AGV's ground-truth pose for evaluation, and ends the run when asked.
Environment variables (set when launching Webots in batch mode):
  LM_QUIT_AFTER  simulated seconds after which the simulation quits (default: never)
  LM_SCENE       JSON {"DEF_NAME": [x, y], ...}: move these objects before the run starts
"""
import json
import math
import os
import struct

from controller import Supervisor

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
agv = sup.getFromDef("AGV")
tx = sup.getDevice("truth_tx")
quit_after = float(os.environ.get("LM_QUIT_AFTER", "inf"))

for name, xy in json.loads(os.environ.get("LM_SCENE", "{}")).items():
    node = sup.getFromDef(name)
    field = node.getField("translation")
    z = field.getSFVec3f()[2]
    field.setSFVec3f([xy[0], xy[1], z])
    node.resetPhysics()

while sup.step(dt) != -1:
    x, y, _ = agv.getPosition()
    r = agv.getOrientation()          # 3x3 row-major
    yaw = math.atan2(r[3], r[0])
    tx.send(struct.pack("4d", sup.getTime(), x, y, yaw))
    if sup.getTime() >= quit_after:
        sup.simulationQuit(0)
        break
