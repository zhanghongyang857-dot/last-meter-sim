"""The full Track B mission as a state machine, with a time-stamped status log (scoring item 8).

START -> READ_CARD -> GO_PICKUP -> IDENTIFY -> AT_PICKUP -> GO_DROPOFF -> DELIVERED -> PARK -> DONE

Recovery: if a tag is not decided, turn a little left/right and look again (up to 2 extra looks);
if a goal cannot be reached, replan from the current pose; parking retries itself (behaviours.park).
"""
import math

from . import arena as A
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
        io.enable_camera(True)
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
    def _read(self, want, frames=30):
        voter = Voter(window=7, need=4)
        for _ in range(frames):
            for _ in range(2):
                self.agent.tick()
            img = self.io.image_bgr()
            tags = detect_tags(img)
            if want == "card":
                ids = [t["id"] for t in tags if t["id"] < 6]
                obs = A.decode_task_card(ids[0]) if ids else None
            else:
                items = [t for t in tags if t["id"] >= 10]
                obs = (items[0]["id"], box_colour(img, items[0])[0]) if items else None
            v = voter.add(obs)
            if v is not None:
                return v
        return None

    def read_with_retry(self, want, facing):
        for dyaw in (0, 12, -12):
            if dyaw:
                self.agent.rotate_to(facing + math.radians(dyaw), tol_deg=2)
            v = self._read(want)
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

    # --- the mission -----------------------------------------------------------------------------
    def run(self):
        self.log("START", "autonomous start")
        cv = A.CARD_VIEW
        self.go((cv.x, cv.y), cv.yaw)
        card = self.read_with_retry("card", cv.yaw)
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
        item = self.read_with_retry("item", st.yaw)
        if item is None:
            self.go((st.x, st.y), st.yaw)
            item = self.read_with_retry("item", st.yaw)
        self.result["item"] = list(item) if item else None
        self.log("IDENTIFY", f"item identified: code {item[0]}, colour {item[1]}" if item else "item not identified")
        self.go((st.x, st.y), st.yaw)
        self.log("AT_PICKUP", f"stopped at pickup station {pk + 1}")
        self.result["pickup_stop_t"] = self.io.time()
        self.on_event("PICKUP_STOP")

        dz = A.DROPOFFS[dk]
        self.log("GO_DROPOFF", f"to drop-off station {dk + 1}")
        self.go((dz.x, dz.y), dz.yaw)
        self.on_event("DROPOFF_STOP")
        code = f"{item[0]} ({item[1]})" if item else "unknown item"
        self.log("DELIVERED", f"delivered item {code} to drop-off station {dk + 1}")

        self.log("PARK", "parking")
        res = self.agent.park(on_step=self.monitor)
        self.result["park"] = res
        self.log("PARKED", "parked" if res.get("ok") else f"parking incomplete: {res.get('reason')}")
        self.log("DONE", "mission complete")
        return self.result
