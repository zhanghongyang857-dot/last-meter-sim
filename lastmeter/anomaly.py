"""Delivery anomaly detection with photo proof (tag, colour and LiDAR occupancy only).

Three anomalies are checked and logged; none of them stops the mission:
  colour_mismatch   the item's colour is not the one the order manifest lists for its code
  pickup_empty      the LiDAR sees nothing where the item box of the pickup station should stand
  dropoff_occupied  the LiDAR sees an object inside the drop-off box before the robot drives in
A photo is stored at pickup and at drop-off, and listed with time, station and pose in the delivery record.
"""
import json
import os
from pathlib import Path

import cv2
import numpy as np

from . import arena as A
from .scan_match import transform

ENABLED = os.environ.get("LM_ANOMALY", "1") == "1"
MANIFEST = {code: colour for code, colour, _ in A.ITEMS}   # the order: item code -> expected colour

MIN_POINTS = 4          # LiDAR points that count as "something is there"
MIN_SCANS = 5           # consecutive scans needed before a drop-off box is called occupied
CHECK_RANGE = 3.0       # m: judge the drop-off box only from closer than this
ZONE_SHRINK = 0.10      # m: ignore the rim of the box (sign behind it, 3 cm range noise)


def points_in_rect(world, cx, cy, hx, hy):
    return int(((np.abs(world[:, 0] - cx) < hx) & (np.abs(world[:, 1] - cy) < hy)).sum())


class DeliveryCheck:
    def __init__(self, agent, io, log):
        self.agent, self.io, self.log = agent, io, log
        self.anomalies = []
        self.photos = []
        self.dir = Path(os.environ["LM_PHOTO_DIR"]) if "LM_PHOTO_DIR" in os.environ else None
        self._hits = 0
        self._last = None

    # --- the three checks ------------------------------------------------------------------------
    def pickup_empty(self, station):
        """True if a standing robot in front of the station sees no item box (majority of 5 scans)."""
        x, y = A.item_xy(station)
        h = A.ITEM_SIZE / 2
        empty = 0
        for _ in range(5):
            last = self.agent.scan_pts
            while self.agent.scan_pts is last:
                self.agent.tick()
            world = transform(self.agent.scan_pts, self.agent.pose)
            empty += points_in_rect(world, x, y - 0.05, h, h) < MIN_POINTS
        return empty >= 3

    def colour_mismatch(self, item):
        return item is not None and item[1] is not None and MANIFEST.get(item[0]) != item[1]

    def dropoff_occupied(self, zone):
        """Call every control step while driving to the drop-off."""
        pts = self.agent.scan_pts
        if pts is None or pts is self._last:
            return self._hits >= MIN_SCANS
        self._last = pts
        x, y, _ = self.agent.pose
        if np.hypot(x - zone.x, y - zone.y) > CHECK_RANGE:
            return False
        world = transform(pts, (self.agent.pose))
        n = points_in_rect(world, zone.x, zone.y, zone.sx / 2 - ZONE_SHRINK, zone.sy / 2 - ZONE_SHRINK)
        self._hits = self._hits + 1 if n >= MIN_POINTS else 0
        return self._hits >= MIN_SCANS

    # --- records ---------------------------------------------------------------------------------
    def report(self, kind, msg):
        self.anomalies.append({"t": round(self.io.time(), 3), "kind": kind, "msg": msg})
        self.log("ANOMALY", msg)

    def photo(self, what, station):
        """Store the current camera image as proof; returns the file name."""
        self.io.enable_camera(True)
        for _ in range(4):
            self.agent.tick()
        name = f"{len(self.photos) + 1:02d}_{what}_{station + 1}.jpg"
        if self.dir:
            self.dir.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(self.dir / name), self.io.image_bgr(), [cv2.IMWRITE_JPEG_QUALITY, 85])
        self.io.enable_camera(False)
        self.photos.append({"file": name, "t": round(self.io.time(), 3), "what": what, "station": station + 1,
                            "pose": [round(float(v), 3) for v in self.agent.pose]})
        return name

    def save(self, card, item, delivered):
        rec = {"card": card, "item": item, "delivered": delivered, "anomalies": self.anomalies, "photos": self.photos}
        if self.dir:
            self.dir.mkdir(parents=True, exist_ok=True)
            (self.dir / "delivery_record.json").write_text(json.dumps(rec, indent=1))
        return rec
