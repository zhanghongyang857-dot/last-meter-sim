"""Ground-truth pose from the referee, for evaluation and logging only.

Control code must never import this module.
"""
import struct


class TruthListener:
    def __init__(self, robot, dt_ms):
        self.rx = robot.getDevice("truth")
        self.rx.enable(dt_ms)
        self.pose = None  # (t, x, y, yaw)

    def update(self):
        while self.rx.getQueueLength() > 0:
            self.pose = struct.unpack("4d", self.rx.getBytes())
            self.rx.nextPacket()
        return self.pose
