"""Calibrate the webcam with a printed chessboard.

Live window: hold the chessboard at different angles and distances, press SPACE to keep a
frame (aim for 15+), press Q when done. Writes calib.json (camera matrix, distortion, RMS).

Run:  ../.venv/bin/python calibrate.py --cols 9 --rows 6 --square 0.025
(cols/rows = inner corners; square = side of one square in metres, measure the print.)
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--cols", type=int, default=9)
ap.add_argument("--rows", type=int, default=6)
ap.add_argument("--square", type=float, required=True)
ap.add_argument("--camera", type=int, default=0)
a = ap.parse_args()

objp = np.zeros((a.rows * a.cols, 3), np.float32)
objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
obj_pts, img_pts = [], []
cap = cv2.VideoCapture(a.camera)
size = None
while True:
    ok, frame = cap.read()
    if not ok:
        break
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    size = gray.shape[::-1]
    found, corners = cv2.findChessboardCorners(gray, (a.cols, a.rows))
    show = frame.copy()
    if found:
        cv2.drawChessboardCorners(show, (a.cols, a.rows), corners, found)
    cv2.putText(show, f"kept {len(obj_pts)}  SPACE=keep  Q=finish", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imshow("calibrate", show)
    k = cv2.waitKey(1) & 0xFF
    if k == ord(" ") and found:
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        obj_pts.append(objp)
        img_pts.append(corners)
    elif k == ord("q"):
        break
cap.release()
cv2.destroyAllWindows()
if len(obj_pts) < 8:
    raise SystemExit(f"only {len(obj_pts)} frames kept; need at least 8")
rms, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
Path("calib.json").write_text(json.dumps({"K": K.tolist(), "dist": dist.ravel().tolist(), "rms_px": rms,
                                          "image_size": size, "frames": len(obj_pts)}, indent=2))
print(f"calibrated from {len(obj_pts)} frames, reprojection RMS {rms:.3f} px -> calib.json")
