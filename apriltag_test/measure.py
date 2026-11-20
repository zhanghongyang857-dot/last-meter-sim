"""Measure AprilTag detection and ranging at one condition.

Put the printed tag at a measured distance (tape measure, camera lens to tag face), then run
for that condition. Captures N frames and appends one line per frame to measurements.csv.

Run:  ../.venv/bin/python measure.py --distance 1.0 --angle 0 --light bright --tag-size 0.12
(tag-size = side of the black square in metres, measure the print; angle = tag turned away, deg.)
"""
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lastmeter.vision import detect_tags  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--distance", type=float, required=True)
ap.add_argument("--angle", type=float, default=0)
ap.add_argument("--light", required=True)
ap.add_argument("--tag-size", type=float, required=True)
ap.add_argument("--tag-id", type=int, default=0)
ap.add_argument("--frames", type=int, default=30)
ap.add_argument("--camera", type=int, default=0)
a = ap.parse_args()

cal = json.loads(Path("calib.json").read_text())
K, dist = np.array(cal["K"]), np.array(cal["dist"])
cap = cv2.VideoCapture(a.camera)
for _ in range(10):
    cap.read()
new = not Path("measurements.csv").exists()
with open("measurements.csv", "a", newline="") as f:
    w = csv.writer(f)
    if new:
        w.writerow(["time", "light", "angle_deg", "true_distance_m", "frame", "detected", "id_correct", "est_distance_m"])
    hits = 0
    for i in range(a.frames):
        ok, frame = cap.read()
        if not ok:
            break
        tags = [t for t in detect_tags(frame, a.tag_size, K, dist)]
        t = next((t for t in tags if t["id"] == a.tag_id), None)
        hits += t is not None
        w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), a.light, a.angle, a.distance, i, int(bool(tags)),
                    int(t is not None), f"{t['distance']:.4f}" if t is not None else ""])
cap.release()
print(f"{a.light} {a.angle}° {a.distance} m: detected {hits}/{a.frames}")
