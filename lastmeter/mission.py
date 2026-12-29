"""The full Track B mission as a state machine, with a time-stamped status log (scoring item 8).

START -> READ_CARD -> GO_PICKUP -> IDENTIFY -> AT_PICKUP -> GO_DROPOFF -> DELIVERED -> PARK -> DONE

Recovery: if a tag is not decided, turn a little left/right and look again (up to 2 extra looks);
if a goal cannot be reached, replan from the current pose; parking retries itself (behaviours.park).
Anomalies (anomaly.py) are logged with a photo and never stop the mission: with an empty pickup the robot
carries on, and with an occupied drop-off it stops in front of the box and logs DELIVERY_HELD.
"""
import math
from collections import deque

import numpy as np

from . import arena as A
from . import anomaly
from .avoid import ObstacleMonitor
from .behaviours import Agent
from .vision import Voter, box_colour, camera_matrix, detect_tags

READ_DISTANCE = 0.9      # m: read the item tag on the approach (results/b5_table.md)


class Mission:
    def __init__(self, robot, io, on_event=None):
        self.io = io
        self.status = []                 # (time s, state, message) - the status log
        self.events = []
        self.on_event = on_event or (lambda *a: None)
        self.agent = Agent(robot, io, log=self._event, inflate=0.38)
        self.monitor = ObstacleMonitor(self.agent, log=self._event)
        self.check = anomaly.DeliveryCheck(self.agent, io, self.log) if anomaly.ENABLED else None
        self.K = camera_matrix(io.camera.getWidth(), io.camera.getHeight(), io.camera.getFov())
        self.result = {}

    # --- logging ---------------------------------------------------------------------------------
    def _event(self, kind, **kw):
        self.events.append({"t": round(self.io.time(), 3), "event": kind, **kw})

    def log(self, state, msg):
        t = round(self.io.time(), 3)
        self.status.append({"t": t, "state": state, "msg": msg})
        line = f"[{t:7.2f} s] {state:<12} {msg}"
        print(line)
        try:
            self.io.robot.getDevice("status").send(line.encode())
        except Exception:   # older worlds without the status emitter
            pass
        self.on_event(state)

    # --- perception ------------------------------------------------------------------------------
    def _read(self, want, frames=30, average=5):
        voter = Voter(window=7, need=4)
        self.io.enable_camera(True)
        recent = deque(maxlen=average)          # the robot stands still, so averaging frames only removes noise
        for _ in range(frames):
            for _ in range(2):
                self.agent.tick()
            recent.append(self.io.image_bgr().astype(np.float32))
            img = (sum(recent) / len(recent)).astype(np.uint8)
            tags = detect_tags(img)
            if want == "card":
                ids = [t["id"] for t in tags if t["id"] < 6]
                obs = A.decode_task_card(ids[0]) if ids else None
            else:
                items = [t for t in tags if t["id"] >= 10]
                obs = (items[0]["id"], box_colour(img, items[0])[0]) if items else None
            v = voter.add(obs)
            if v is not None:
                break
        self.io.enable_camera(False)      # rendered and decoded only where something has to be read
        return v

    def read_with_retry(self, want, facing, average=5):
        for dyaw in (0, 12, -12):
            if dyaw:
                self.agent.rotate_to(facing + math.radians(dyaw), tol_deg=2)
            v = self._read(want, frames=20 + 2 * average, average=average) if average > 5 else self._read(want)
            if v is not None:
                if dyaw:
                    self.agent.rotate_to(facing, tol_deg=2)
                return v
        return None

    # --- motion ----------------------------------------------------------------------------------
    def go(self, xy, yaw, retries=2):
        for _ in range(retries + 1):
            if self.agent.go_to(xy, yaw, v_max=0.5, timeout=90, on_step=self.monitor):
                return True
            self._event("GOAL_RETRY", goal=list(xy))
        return False

    def go_dropoff(self, dz):
        """Drive to the drop-off box: "delivered", or "occupied" / "unreachable" (then it stops 1 m in front)."""
        occupied = False

        def hook(agent, follower):
            nonlocal occupied
            if self.check and self.check.dropoff_occupied(dz):
                occupied = True
                return "abort"
            return self.monitor(agent, follower)

        front = (dz.x - 1.0 * math.cos(dz.yaw), dz.y - 1.0 * math.sin(dz.yaw))
        for _ in range(3):
            if self.agent.go_to((dz.x, dz.y), dz.yaw, v_max=0.5, timeout=90, on_step=hook):
                return "delivered"
            if occupied:
                break
            # no path (e.g. an object in the box is already on the map): look from 1 m in front, then try again
            self._event("GOAL_RETRY", goal=[dz.x, dz.y])
            self.agent.go_to(front, dz.yaw, v_max=0.5, timeout=90, on_step=hook)
            if occupied:
                break
        self.go(front, dz.yaw)
        return "occupied" if occupied else "unreachable"

    # --- the mission -----------------------------------------------------------------------------
    def run(self):
        self.log("START", "autonomous start")
        cv = A.CARD_VIEW
        self.go((cv.x, cv.y), cv.yaw)
        card = self.read_with_retry("card", cv.yaw)
        if card is None:                 # a wrong card costs 50 points; standing too close cuts the tag off, so back up
            self.log("READ_CARD", "card not read; trying again from further back")
            self.go((cv.x - 0.25 * math.cos(cv.yaw), cv.y - 0.25 * math.sin(cv.yaw)), cv.yaw)
            card = self.read_with_retry("card", cv.yaw, average=20)
        if card is None:
            self.log("READ_CARD", "card not read; defaulting to pickup 0 / drop-off 0")
            card = (0, 0)
        else:
            self.log("READ_CARD", f"card read: pickup station {card[0] + 1}, drop-off station {card[1] + 1}")
        pk, dk = card
        self.result["card"] = list(card)

        st = A.PICKUPS[pk]
        fx, fy = math.cos(st.yaw), math.sin(st.yaw)
        self.log("GO_PICKUP", f"to pickup station {pk + 1}")
        self.go((st.x - READ_DISTANCE * fx + 0.35 * fx, st.y - READ_DISTANCE * fy + 0.35 * fy), st.yaw)
        empty = self.check is not None and self.check.pickup_empty(pk)
        item = None if empty else self.read_with_retry("item", st.yaw)
        if item is None and not empty:
            self.go((st.x, st.y), st.yaw)
            item = self.read_with_retry("item", st.yaw)
        self.result["item"] = list(item) if item else None
        self.log("IDENTIFY", f"item identified: code {item[0]}, colour {item[1]}" if item else "item not identified")
        if self.check:
            if empty:
                self.check.report("pickup_empty", f"no item at pickup station {pk + 1}")
            elif self.check.colour_mismatch(item):
                self.check.report("colour_mismatch", f"item {item[0]} is {item[1]}, "
                                  f"order says {anomaly.MANIFEST.get(item[0])}")
            self._event("PHOTO", file=self.check.photo("pickup", pk))
        self.go((st.x, st.y), st.yaw)
        self.log("AT_PICKUP", f"stopped at pickup station {pk + 1}")
        self.result["pickup_stop_t"] = self.io.time()
        self.on_event("PICKUP_STOP")

        dz = A.DROPOFFS[dk]
        self.log("GO_DROPOFF", f"to drop-off station {dk + 1}")
        code = f"{item[0]} ({item[1]})" if item else ("none (pickup was empty)" if empty else "unknown")
        outcome = self.go_dropoff(dz)
        held = outcome != "delivered"
        self.on_event("DROPOFF_STOP")
        if outcome == "occupied":
            self.check.report("dropoff_occupied", f"drop-off station {dk + 1} is occupied")
        if held:
            self.log("DELIVERY_HELD", f"item {code} held in front of drop-off station {dk + 1}")
        else:
            self.log("DELIVERED", f"delivered item {code} to drop-off station {dk + 1}")
        if self.check:
            self._event("PHOTO", file=self.check.photo("dropoff", dk))
            self.result["record"] = self.check.save(list(card), self.result["item"], not held)

        self.log("PARK", "parking")
        res = self.agent.park(on_step=self.monitor)
        self.result["park"] = res
        self.log("PARKED", "parked" if res.get("ok") else f"parking incomplete: {res.get('reason')}")
        self.log("DONE", "mission complete")
        return self.result
