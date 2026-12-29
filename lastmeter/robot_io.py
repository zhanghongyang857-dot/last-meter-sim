"""Thin wrapper around the Pioneer 3-AT devices.

This is the only module that talks to Webots devices. It exposes what the real robot will
expose through the organiser's Raspberry Pi interface: velocity commands in, wheel
odometry (encoder angles) out, plus the LiDAR and camera. Ground truth is NOT available
here; it comes from the referee and is only used for evaluation (see truth.py).
"""
import math
from collections import deque

import numpy as np

from . import disturb

WHEEL_RADIUS = 0.11          # Pioneer 3-AT wheel radius (m)
TRACK_WIDTH = 0.40           # nominal distance between left and right wheels (m)
MAX_WHEEL_SPEED = 6.4        # rad/s (Webots motor limit)
TOP_SPEED = 0.7              # m/s, platform limit from the rules
LIDAR_PERIOD_MS = 80         # 12.5 Hz, closest multiple of the 16 ms step to the M10P 12 Hz


class RobotIO:
    def __init__(self, robot):
        self.robot = robot
        self.dt_ms = int(robot.getBasicTimeStep())
        names = ["front left wheel", "back left wheel", "front right wheel", "back right wheel"]
        self.motors = [robot.getDevice(n) for n in names]
        for m in self.motors:
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.encoders = [robot.getDevice(n + " sensor") for n in names]
        for e in self.encoders:
            e.enable(self.dt_ms)
        self.lidar = robot.getDevice("lidar")
        self.lidar.enable(LIDAR_PERIOD_MS)
        self.camera = robot.getDevice("camera")
        self.depth = robot.getDevice("depth")
        self.camera_on = False
        self.accel_limit = None   # m/s^2; models the base controller's velocity ramp when set
        self._v = 0.0
        self._slip = disturb.SlipModel() if disturb.SLIP else None
        self._pending = deque()   # delayed commands (only used when disturb.LATENCY > 0)

    # --- actuation -------------------------------------------------------------------
    def set_velocity(self, v: float, w: float) -> None:
        """Body velocity command: v forward (m/s), w yaw rate (rad/s), clipped to the platform limit."""
        if disturb.LATENCY:
            self._pending.append((self.time() + disturb.LATENCY, v, w))
        else:
            self._apply(v, w)

    def _apply(self, v: float, w: float) -> None:
        v = max(-TOP_SPEED, min(TOP_SPEED, v))
        if self.accel_limit:
            dv = self.accel_limit * self.dt_ms / 1000
            v = max(self._v - dv, min(self._v + dv, v))
        self._v = v
        left = (v - w * TRACK_WIDTH / 2) / WHEEL_RADIUS
        right = (v + w * TRACK_WIDTH / 2) / WHEEL_RADIUS
        scale = max(1.0, abs(left) / MAX_WHEEL_SPEED, abs(right) / MAX_WHEEL_SPEED)
        left, right = left / scale, right / scale
        for i, m in enumerate(self.motors):
            m.setVelocity(left if i < 2 else right)

    def stop(self) -> None:
        self.set_velocity(0.0, 0.0)

    # --- sensing ---------------------------------------------------------------------
    def wheel_angles(self) -> tuple[float, float]:
        """Mean left and right wheel angles (rad)."""
        v = [e.getValue() for e in self.encoders]
        a = (v[0] + v[1]) / 2, (v[2] + v[3]) / 2
        return self._slip(a) if self._slip else a

    def scan(self) -> np.ndarray:
        """LiDAR ranges (m) as an array; index 0 points forward, angles increase anticlockwise."""
        r = np.asarray(self.lidar.getRangeImage(), dtype=float)
        # Webots orders points clockwise starting from the back; reorder to anticlockwise from forward.
        n = r.size
        r = r[::-1]
        r = np.roll(r, -n // 2)
        return disturb.lidar(r) if disturb.LIDAR_DROP else r

    def scan_angles(self) -> np.ndarray:
        n = self.lidar.getHorizontalResolution()
        return np.arange(n) * (2 * math.pi / n)

    def enable_camera(self, on: bool = True) -> None:
        if on and not self.camera_on:
            self.camera.enable(32)
            self.depth.enable(32)
        elif not on and self.camera_on:
            self.camera.disable()
            self.depth.disable()
        self.camera_on = on

    def image_bgr(self) -> np.ndarray:
        w, h = self.camera.getWidth(), self.camera.getHeight()
        buf = np.frombuffer(self.camera.getImage(), np.uint8).reshape(h, w, 4)
        return disturb.light(buf[:, :, :3]) if disturb.LIGHT else buf[:, :, :3].copy()

    def time(self) -> float:
        return self.robot.getTime()

    def step(self) -> bool:
        while self._pending and self._pending[0][0] <= self.time() + 1e-6:
            self._apply(*self._pending.popleft()[1:])
        return self.robot.step(self.dt_ms) != -1
