"""Wheel odometry for a skid-steer robot.

Differential-drive kinematics from the mean left and right wheel angles. For a skid-steer
robot the wheels must slip sideways to turn, so the *effective* track width is larger than
the geometric one; using the geometric value over-estimates every turn. `track_width` can be
set to a calibrated value (see experiments/b1_drift.py).
"""
import math

from .robot_io import TRACK_WIDTH, WHEEL_RADIUS


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class WheelOdometry:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, track_width=TRACK_WIDTH, wheel_radius=WHEEL_RADIUS):
        self.x, self.y, self.yaw = x, y, yaw
        self.track = track_width
        self.r = wheel_radius
        self._last = None

    def reset(self, x, y, yaw, wheel_angles):
        self.x, self.y, self.yaw = x, y, yaw
        self._last = wheel_angles

    def update(self, wheel_angles):
        """Advance the pose with new (left, right) wheel angles; returns (dx, dy, dyaw) in the robot frame."""
        if self._last is None:
            self._last = wheel_angles
            return 0.0, 0.0, 0.0
        dl = (wheel_angles[0] - self._last[0]) * self.r
        dr = (wheel_angles[1] - self._last[1]) * self.r
        self._last = wheel_angles
        ds = (dl + dr) / 2
        dth = (dr - dl) / self.track
        mid = self.yaw + dth / 2
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = wrap(self.yaw + dth)
        return ds, 0.0, dth

    @property
    def pose(self):
        return self.x, self.y, self.yaw
