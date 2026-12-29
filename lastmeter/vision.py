"""Task-card and item recognition (camera only).

- AprilTag 36h11 detection with OpenCV, pose from the known tag size (solvePnP).
- Item colour from the box face around the tag, classified in HSV.
- Multi-frame voting: a result is accepted only after it wins `need` of the last `window` frames.

The same functions run on the real webcam test (apriltag_test/) with a calibrated camera matrix.
"""
import math
from collections import Counter, deque

import cv2
import numpy as np

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
_PARAMS = cv2.aruco.DetectorParameters()
_PARAMS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
DETECTOR = cv2.aruco.ArucoDetector(DICT, _PARAMS)

COLOURS = {"red": [(0, 10), (170, 180)], "green": [(40, 85)], "blue": [(95, 130)]}


def camera_matrix(width, height, hfov):
    """Pinhole intrinsics for a camera with horizontal field of view `hfov` (rad)."""
    f = (width / 2) / math.tan(hfov / 2)
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], dtype=float)


def detect_tags(img_bgr, tag_size=None, K=None, dist=None):
    """Return a list of dicts: id, corners (4x2), centre, and if K is given, distance (m) and bearing (deg)."""
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = DETECTOR.detectMarkers(gray)
    if ids is None or len(ids) == 0:      # dim or noisy image: smooth, stretch the contrast and look again
        g = cv2.GaussianBlur(gray, (5, 5), 0).astype(np.float32)
        lo, hi = np.percentile(g, (1, 99))
        if hi - lo > 4:
            corners, ids, _ = DETECTOR.detectMarkers(np.clip((g - lo) * 255 / (hi - lo), 0, 255).astype(np.uint8))
    out = []
    if ids is None or len(ids) == 0:
        return out
    for c, i in zip(corners, ids.flatten()):
        c = c.reshape(4, 2)
        d = {"id": int(i), "corners": c, "centre": c.mean(0)}
        if K is not None and tag_size:
            h = tag_size / 2
            obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=float)
            ok, rvec, tvec = cv2.solvePnP(obj, c.astype(float), K,
                                          np.zeros(5) if dist is None else dist,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                t = tvec.flatten()
                d["distance"] = float(np.linalg.norm(t))
                d["bearing"] = float(math.degrees(math.atan2(t[0], t[2])))
        out.append(d)
    return out


def box_colour(img_bgr, tag):
    """Classify the colour of the box face around a detected tag.

    The tag's own white border is the white reference: dividing by it removes dim light and colour casts."""
    c = tag["corners"]
    side = float(np.linalg.norm(c[0] - c[1]))
    cx, cy = tag["centre"]
    h, w = img_bgr.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w]
    r = np.maximum(np.abs(xx - cx), np.abs(yy - cy))
    ring = (r > 0.70 * side) & (r < 0.88 * side)
    img_bgr = cv2.GaussianBlur(img_bgr, (5, 5), 0)
    border = img_bgr[(r > 0.54 * side) & (r < 0.60 * side)]
    if len(border):
        white = np.maximum(np.percentile(border, 60, axis=0), 5.0)
        img_bgr = np.clip(img_bgr.astype(np.float32) * (230.0 / white), 0, 255).astype(np.uint8)
    hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)[ring]
    hsv = hsv[(hsv[:, 1] > 80) & (hsv[:, 2] > 50)]
    if len(hsv) < 30:
        return None, 0.0
    votes = {}
    for name, ranges in COLOURS.items():
        votes[name] = sum(int(((hsv[:, 0] >= lo) & (hsv[:, 0] <= hi)).sum()) for lo, hi in ranges)
    best = max(votes, key=votes.get)
    return best, votes[best] / len(hsv)


class Voter:
    def __init__(self, window=7, need=4):
        self.buf = deque(maxlen=window)
        self.need = need

    def add(self, value):
        self.buf.append(value)
        counts = Counter(v for v in self.buf if v is not None)
        if counts:
            val, n = counts.most_common(1)[0]
            if n >= self.need:
                return val
        return None
