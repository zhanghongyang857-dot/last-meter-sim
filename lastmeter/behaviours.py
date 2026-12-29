"""Robot behaviours built on localisation: go to a pose, rotate, park.

Everything here uses only the robot's own estimate (wheel odometry + scan-to-map ICP).
"""
import math

from . import arena as A
from . import disturb
from .nav import GridMap, PurePursuit, wrap
from .odometry import WheelOdometry
from .robot_io import LIDAR_PERIOD_MS
from .scan_match import Localizer, MapMatcher, scan_to_points

TRACK_EFFECTIVE = 0.585   # from the B1 calibration spin (results/b1_table.md)


class Agent:
    def __init__(self, robot, io, start_guess=None, log=None, inflate=0.33):
        self.robot, self.io = robot, io
        self.angles = io.scan_angles()
        self.log = log or (lambda *a, **k: None)
        guess = start_guess or (A.START.x, A.START.y, A.START.yaw)
        for _ in range(10):
            io.step()
        odo = WheelOdometry(track_width=TRACK_EFFECTIVE * disturb.TRACK_SCALE)
        odo.reset(*guess, io.wheel_angles())
        self.loc = Localizer(odo, MapMatcher())
        self.map = GridMap(inflate=inflate)
        self._last_scan_t = -1.0
        self.scan_pts = None
        self.relocalise()

    # --- basic loop ------------------------------------------------------------------------------
    def tick(self):
        """One control step: odometry prediction, and an ICP correction whenever a new scan is due."""
        if not self.io.step():
            raise SystemExit
        self.loc.predict(self.io.wheel_angles())
        t = self.io.time()
        if t - self._last_scan_t >= LIDAR_PERIOD_MS / 1000 - 1e-6:
            self._last_scan_t = t
            pts = scan_to_points(self.io.scan(), self.angles)
            if len(pts):                  # a lost scan is no information, not free space
                self.scan_pts = pts
                self.loc.correct(pts)
        return t

    def relocalise(self, steps=30):
        """Stand still and let ICP pull the estimate in (start-up, or after being placed)."""
        self.io.stop()
        gxy, gyaw = self.loc.gxy, self.loc.gyaw
        self.loc.gxy = self.loc.gyaw = 1.0
        for _ in range(steps):
            self.tick()
        self.loc.gxy, self.loc.gyaw = gxy, gyaw

    @property
    def pose(self):
        return self.loc.pose

    def wait(self, seconds):
        self.io.stop()
        t0 = self.io.time()
        while self.io.time() - t0 < seconds:
            self.tick()

    # --- motion ----------------------------------------------------------------------------------
    def rotate_to(self, yaw, tol_deg=1.5, w_max=0.8, timeout=15):
        t0 = self.io.time()
        while self.io.time() - t0 < timeout:
            err = wrap(yaw - self.pose[2])
            if abs(err) < math.radians(tol_deg):
                break
            w = max(0.15, min(w_max, 1.8 * abs(err)))
            self.io.set_velocity(0.0, math.copysign(w, err))
            self.tick()
        self.io.stop()
        for _ in range(10):
            self.tick()
        return abs(wrap(yaw - self.pose[2]))

    def go_to(self, goal_xy, goal_yaw=None, v_max=0.5, tol=0.04, timeout=60, on_step=None):
        """Plan with A* and follow with pure pursuit; then turn to goal_yaw. Returns True on arrival."""
        path = self.map.plan(self.pose[:2], goal_xy)
        if path is None:
            self.log("PLAN_FAILED", goal=goal_xy)
            return False
        follower = PurePursuit(path, v_max=v_max)
        t0 = self.io.time()
        while self.io.time() - t0 < timeout:
            action = on_step(self, follower) if on_step else None
            if action == "abort":
                self.io.stop()
                self.tick()
                return False
            if action in ("replan", "replan_align"):
                path = self.map.plan(self.pose[:2], goal_xy)
                if path is None:
                    self.io.stop()
                    self.tick()
                    continue
                follower = PurePursuit(path, v_max=v_max)
                follower.align = action == "replan_align"
            if getattr(follower, "hold", False):
                self.io.set_velocity(getattr(follower, "hold_v", 0.0), 0.0)   # hold_v < 0: backing off
                self.tick()
                continue
            v, w, d = follower.command(self.pose)
            if d < tol:
                break
            self.io.set_velocity(v, w)
            self.tick()
        else:
            self.io.stop()
            return False
        self.io.stop()
        if goal_yaw is not None:
            self.rotate_to(goal_yaw)
        return True

    # --- parking ---------------------------------------------------------------------------------
    def park(self, bay=A.PARK_BAY, approach=1.0, v=0.1, max_tries=2, on_step=None):
        """Staged parking: pre-park pose -> align -> slow straight entry with lateral/heading PID -> check."""
        yaw = bay.yaw
        fx, fy = math.cos(yaw), math.sin(yaw)
        pre = (bay.x - approach * fx, bay.y - approach * fy)
        for attempt in range(1, max_tries + 1):
            if not self.go_to(pre, yaw, v_max=0.4, tol=0.03, on_step=on_step):
                return {"ok": False, "attempts": attempt, "reason": "pre-park unreachable"}
            self.relocalise(15)
            self.rotate_to(yaw, tol_deg=1.0)
            self._straight_entry(bay, v)
            self.relocalise(15)
            if abs(wrap(yaw - self.pose[2])) > math.radians(2):
                self.rotate_to(yaw, tol_deg=1.0, w_max=0.3)
            lat, along, head = self.bay_error(bay)
            self.log("PARK_CHECK", attempt=attempt, lateral=lat, along=along, heading_deg=math.degrees(head))
            if abs(lat) <= 0.03 and abs(along) <= 0.08:
                return {"ok": True, "attempts": attempt}
            # back out along the bay axis and try again
            self._reverse(approach * 0.8)
        return {"ok": False, "attempts": max_tries, "reason": "tolerance not met"}

    def bay_error(self, bay):
        x, y, th = self.pose
        fx, fy = math.cos(bay.yaw), math.sin(bay.yaw)
        dx, dy = x - bay.x, y - bay.y
        along = dx * fx + dy * fy
        lat = -dx * fy + dy * fx
        return lat, along, wrap(th - bay.yaw)

    def _straight_entry(self, bay, v, kp_lat=2.5, kp_head=1.8, kd_lat=0.5):
        prev_lat = None
        t0 = self.io.time()
        while self.io.time() - t0 < 30:
            lat, along, head = self.bay_error(bay)
            if along >= -0.005:
                break
            dlat = 0.0 if prev_lat is None else (lat - prev_lat) / (self.io.dt_ms / 1000)
            prev_lat = lat
            # steer so that lateral error and heading error both go to zero
            w = -(kp_lat * lat + kd_lat * dlat) - kp_head * head
            w = max(-0.4, min(0.4, w))
            speed = v if along < -0.15 else max(0.04, v * 0.5)
            self.io.set_velocity(speed, w)
            self.tick()
        self.io.stop()
        for _ in range(10):
            self.tick()

    def _reverse(self, dist, v=0.15):
        x0, y0, _ = self.pose
        while math.hypot(self.pose[0] - x0, self.pose[1] - y0) < dist:
            self.io.set_velocity(-v, 0.0)
            self.tick()
        self.io.stop()
        for _ in range(10):
            self.tick()
