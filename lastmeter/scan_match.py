"""LiDAR localisation against the known arena map (scan-to-map ICP).

The map holds only what is fixed and known before a run: the four walls, the task-card
stand, the item boxes and the drop-off signs. Random obstacles are not in the map; their
points land far from any map point and are rejected as outliers.
"""
import math

import numpy as np
from scipy.spatial import cKDTree

from . import arena as A
from . import disturb


def _segment_points(x0, y0, x1, y1, step):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
    t = np.linspace(0, 1, n)
    return np.column_stack([x0 + t * (x1 - x0), y0 + t * (y1 - y0)])


def _rect_points(cx, cy, sx, sy, step):
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    return np.vstack([
        _segment_points(x0, y0, x1, y0, step), _segment_points(x1, y0, x1, y1, step),
        _segment_points(x1, y1, x0, y1, step), _segment_points(x0, y1, x0, y0, step),
    ])


def arena_map_points(step=0.02) -> np.ndarray:
    hx, hy = A.ARENA_X / 2, A.ARENA_Y / 2
    if disturb.MAP_ERR:      # walls misplaced along their normals (disturbance tests only)
        e, w, n, s = hx + disturb.offset(), -hx + disturb.offset(), hy + disturb.offset(), -hy + disturb.offset()
        pts = [_segment_points(w, s, e, s, step), _segment_points(e, s, e, n, step),
               _segment_points(e, n, w, n, step), _segment_points(w, n, w, s, step)]
    else:
        pts = [_rect_points(0, 0, 2 * hx, 2 * hy, step)]                  # inner wall faces
    cx, cy = A.CARD_STAND
    off = disturb.offset
    pts.append(_rect_points(cx + off(), cy + off(), 0.3, 0.04, step))
    for i in range(len(A.PICKUPS)):
        ix, iy = A.item_xy(i)
        pts.append(_rect_points(ix + off(), iy + off(), A.ITEM_SIZE, A.ITEM_SIZE, step))
    for z in A.DROPOFFS:
        pts.append(_rect_points(z.x + z.sx / 2 + 0.15 + off(), z.y + off(), 0.2, 0.2, step))
    return np.vstack(pts)


def scan_to_points(ranges, angles, min_r=0.15, max_r=8.0, stride=2):
    r = ranges[::stride]
    a = angles[::stride]
    ok = np.isfinite(r) & (r > min_r) & (r < max_r)
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def transform(points, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return points @ np.array([[c, s], [-s, c]]) + np.array([x, y])


class MapMatcher:
    def __init__(self, map_points=None, max_dist=0.25, iterations=20, min_inliers=40):
        self.map = arena_map_points() if map_points is None else map_points
        self.tree = cKDTree(self.map)
        self.max_dist = max_dist
        self.iterations = iterations
        self.min_inliers = min_inliers

    def match(self, scan_pts, guess):
        """Refine pose `guess` so the scan (robot frame) fits the map.

        Returns (pose, info) where info has inlier count, inlier ratio and RMS residual;
        pose is None when the match is not trustworthy.
        """
        x, y, th = guess
        dist = self.max_dist
        for _ in range(self.iterations):
            world = transform(scan_pts, (x, y, th))
            d, idx = self.tree.query(world, distance_upper_bound=dist)
            ok = np.isfinite(d)
            if ok.sum() < self.min_inliers:
                return None, {"inliers": int(ok.sum()), "ratio": float(ok.mean()), "rms": float("nan")}
            p, q = world[ok], self.map[idx[ok]]
            pm, qm = p.mean(0), q.mean(0)
            h = (p - pm).T @ (q - qm)
            u, _, vt = np.linalg.svd(h)
            r = vt.T @ u.T
            if np.linalg.det(r) < 0:
                vt[1] *= -1
                r = vt.T @ u.T
            dth = math.atan2(r[1, 0], r[0, 0])
            t = qm - r @ pm
            # compose the correction with the current pose
            c, s = math.cos(dth), math.sin(dth)
            x, y = c * x - s * y + t[0], s * x + c * y + t[1]
            th += dth
            if abs(dth) < 1e-4 and np.hypot(*t) < 1e-4:
                break
            dist = max(0.08, dist * 0.8)
        world = transform(scan_pts, (x, y, th))
        d, _ = self.tree.query(world, distance_upper_bound=0.1)
        ok = np.isfinite(d)
        info = {"inliers": int(ok.sum()), "ratio": float(ok.mean()),
                "rms": float(np.sqrt(np.mean(d[ok] ** 2))) if ok.any() else float("nan")}
        if ok.sum() < self.min_inliers or info["ratio"] < 0.3:
            return None, info
        return (x, y, math.atan2(math.sin(th), math.cos(th))), info


class Localizer:
    """Odometry prediction + scan-to-map correction (a simple complementary filter)."""

    def __init__(self, odometry, matcher=None, gain_xy=0.7, gain_yaw=0.7):
        self.odo = odometry
        self.matcher = matcher or MapMatcher()
        self.x, self.y, self.yaw = odometry.pose
        self.gxy, self.gyaw = gain_xy, gain_yaw
        self.last_info = None

    def predict(self, wheel_angles):
        before = self.odo.pose
        self.odo.update(wheel_angles)
        after = self.odo.pose
        # apply the odometry increment (expressed in the odometry frame) to our estimate
        dth = after[2] - before[2]
        c, s = math.cos(-before[2]), math.sin(-before[2])
        dx_r = c * (after[0] - before[0]) - s * (after[1] - before[1])
        dy_r = s * (after[0] - before[0]) + c * (after[1] - before[1])
        c2, s2 = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c2 * dx_r - s2 * dy_r
        self.y += s2 * dx_r + c2 * dy_r
        self.yaw = math.atan2(math.sin(self.yaw + dth), math.cos(self.yaw + dth))

    def correct(self, scan_pts):
        pose, info = self.matcher.match(scan_pts, (self.x, self.y, self.yaw))
        self.last_info = info
        if pose is None:
            return False
        dyaw = math.atan2(math.sin(pose[2] - self.yaw), math.cos(pose[2] - self.yaw))
        self.x += self.gxy * (pose[0] - self.x)
        self.y += self.gxy * (pose[1] - self.y)
        self.yaw = math.atan2(math.sin(self.yaw + self.gyaw * dyaw), math.cos(self.yaw + self.gyaw * dyaw))
        return True

    @property
    def pose(self):
        return self.x, self.y, self.yaw
