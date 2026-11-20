"""Obstacle handling from the 2D LiDAR: static obstacles are mapped and avoided, moving ones are waited for.

1. Points far (> 0.15 m) from the known map are obstacle points.
2. They are clustered (single linkage, 0.15 m) and tracked from scan to scan by nearest centroid.
3. A track whose centroid moves faster than 0.08 m/s over the last ~0.5 s is "moving".
4. Static clusters go into the planner's map (then replan if the path is blocked); moving clusters near
   the path make the robot stop and wait until the corridor is clear.
5. Independently, any unmapped point inside the driving corridor closer than the stopping distance
   triggers a stop (the B2 formula). Mapped walls and fixtures are left to the planner, so the robot can
   still stop close to a station sign and turn away from it.
"""
import math
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

from . import arena as A
from .scan_match import transform

MOVING_SPEED = 0.08      # m/s
CLUSTER_GAP = 0.15
OFF_MAP = 0.15
ZONE_SPEED = 0.35        # m/s in and near the obstacle zone


def stop_distance(v, t_react=0.1, decel=1.0, margin=0.15):
    """Front-gap trigger (m): reaction travel + braking + margin (B2)."""
    return v * t_react + v * v / (2 * decel) + margin


def cluster(points, gap=CLUSTER_GAP):
    if len(points) == 0:
        return []
    tree = cKDTree(points)
    labels = -np.ones(len(points), int)
    lab = 0
    for i in range(len(points)):
        if labels[i] >= 0:
            continue
        stack = [i]
        labels[i] = lab
        while stack:
            k = stack.pop()
            for n in tree.query_ball_point(points[k], gap):
                if labels[n] < 0:
                    labels[n] = lab
                    stack.append(n)
        lab += 1
    return [points[labels == l] for l in range(lab) if (labels == l).sum() >= 3]


class Track:
    def __init__(self, c, t):
        self.hist = deque([(t, c)], maxlen=8)

    @property
    def centre(self):
        return self.hist[-1][1]

    def speed(self):
        if len(self.hist) < 4:
            return 0.0
        (t0, c0), (t1, c1) = self.hist[0], self.hist[-1]
        return float(np.linalg.norm(c1 - c0) / max(t1 - t0, 1e-3))

    def velocity(self):
        (t0, c0), (t1, c1) = self.hist[0], self.hist[-1]
        return (c1 - c0) / max(t1 - t0, 1e-3)


class ObstacleMonitor:
    def __init__(self, agent, log=None):
        self.agent = agent
        self.map_tree = cKDTree(agent.loc.matcher.map)
        self.tracks = []
        self.log = log or (lambda *a, **k: None)
        self._last_scan = None
        self.obs_robot = None
        self.waiting = False
        self.wait_started = None
        self.stops = 0
        self.replans = 0
        self.static_cells_added = 0

    # called every control step from Agent.go_to
    def __call__(self, agent, follower):
        pts = agent.scan_pts
        if pts is None or pts is self._last_scan:
            return self._gate(agent, follower)
        self._last_scan = pts
        t = agent.io.time()
        pose = agent.pose
        world = transform(pts, pose)
        d, _ = self.map_tree.query(world)
        inside = (np.abs(world[:, 0]) < A.ARENA_X / 2 - 0.05) & (np.abs(world[:, 1]) < A.ARENA_Y / 2 - 0.05)
        off_map = (d > OFF_MAP) & inside
        obs = world[off_map]
        self.obs_robot = pts[off_map]          # the same points in the robot frame, for the safety stop
        clusters = [c.mean(0) for c in cluster(obs)]
        # associate
        new_tracks = []
        for c in clusters:
            best = min(self.tracks, key=lambda tr: np.linalg.norm(tr.centre - c), default=None)
            if best is not None and np.linalg.norm(best.centre - c) < 0.4 and best not in new_tracks:
                best.hist.append((t, c))
                new_tracks.append(best)
            else:
                new_tracks.append(Track(c, t))
        self.tracks = new_tracks
        replan = False
        for tr, c in zip(self.tracks, clusters):
            if tr.speed() < MOVING_SPEED and len(tr.hist) >= 4:
                members = obs[np.linalg.norm(obs - c, axis=1) < 0.35]
                before = agent.map.dynamic.sum()
                agent.map.add_points(members)
                if agent.map.dynamic.sum() > before and self._path_blocked(agent, follower):
                    replan = True
        if replan:
            self.replans += 1
            self.log("REPLAN", t=t)
            return "replan"
        return self._gate(agent, follower)

    def _path_blocked(self, agent, follower):
        for (ax, ay), (bx, by) in zip(follower.path[follower.seg:], follower.path[follower.seg + 1:]):
            n = int(math.hypot(bx - ax, by - ay) / 0.05) + 1
            for s in np.linspace(0, 1, n):
                x, y = ax + s * (bx - ax), ay + s * (by - ay)
                if not agent.map.free(x, y) and math.hypot(x - agent.pose[0], y - agent.pose[1]) > 0.4:
                    return True
        return False

    def _corridor_gap(self, agent, half_width=A.ROBOT_WIDTH / 2 + 0.05):
        """Gap to the nearest *unmapped* point in the driving corridor (walls and fixtures are the planner's job)."""
        pts = self.obs_robot
        if pts is None or len(pts) == 0:
            return math.inf
        ok = (pts[:, 0] > 0) & (np.abs(pts[:, 1]) < half_width)
        return float(pts[ok, 0].min() - A.ROBOT_LENGTH / 2) if ok.any() else math.inf

    def _mover_near_path(self, agent):
        x, y, yaw = agent.pose
        for tr in self.tracks:
            if tr.speed() >= MOVING_SPEED:
                c = tr.centre
                # predicted position over the next 1.5 s, in the robot frame
                for dt in (0.0, 0.5, 1.0, 1.5):
                    p = c + tr.velocity() * dt
                    dx, dy = p[0] - x, p[1] - y
                    fx = dx * math.cos(yaw) + dy * math.sin(yaw)
                    fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
                    if -0.2 < fx < 1.6 and abs(fy) < 0.6:
                        return True
        return False

    def _gate(self, agent, follower):
        """Slow down in the obstacle zone, stop for close obstacles and wait for moving ones."""
        x, y, _ = agent.pose
        oz = A.OBSTACLE_ZONE
        near_zone = abs(x - oz.x) < oz.sx / 2 + 0.8 and abs(y - oz.y) < oz.sy / 2 + 0.8
        follower.v_max = ZONE_SPEED if near_zone else 0.5
        v_now = follower.v_max
        gap = self._corridor_gap(agent)
        must_stop = gap < stop_distance(v_now) - 0.05 and gap < 0.6
        mover = self._mover_near_path(agent)
        if must_stop or mover:
            if not self.waiting:
                self.waiting, self.wait_started = True, agent.io.time()
                self.stops += 1
                self.log("STOP", reason="moving obstacle" if mover else "obstacle ahead", gap=gap)
            follower.hold = True
            # a static obstacle that keeps the corridor blocked for 2 s: map it and replan
            if not mover and agent.io.time() - self.wait_started > 2.0:
                self.waiting = False
                follower.hold = False
                return "replan"
        else:
            if self.waiting:
                self.log("RESUME", waited=agent.io.time() - self.wait_started)
            self.waiting = False
            follower.hold = False
        return None
