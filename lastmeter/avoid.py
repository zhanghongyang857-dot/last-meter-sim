"""Obstacle handling from the 2D LiDAR: static obstacles are mapped and avoided, moving ones are waited for.

1. Points far (> 0.15 m) from the known map are obstacle points.
2. They are clustered (single linkage, 0.15 m) and tracked from scan to scan by nearest centroid.
3. A track whose centroid moves faster than 0.08 m/s over the last ~0.5 s is "moving".
4. Static clusters go into the planner's map (then replan if the path is blocked); moving clusters near
   the path make the robot stop and wait until the corridor is clear.
   Policy "predict" (LM_MOVER_POLICY=predict) replaces the stop-and-wait rule with predictive yielding:
   roll the robot forward along its path and the box along its tracked velocity for 3 s, and pick the
   highest speed (100/75/50/30/15 % of the limit) that keeps the centres >= CLEAR_R apart; 0 means stop.
   The robot then slows down and passes behind the box instead of standing still.
5. Independently, any unmapped point inside the driving corridor closer than the stopping distance
   triggers a stop (the B2 formula). Mapped walls and fixtures are left to the planner, so the robot can
   still stop close to a station sign and turn away from it.
6. Evasion (LM_BACKOFF=0 turns it off): while stopped, the robot moves straight back or forward at 0.3 or 0.5 m/s if a
   moving box is about to touch it and that direction gives more room; it backs off if a box has stood against it
   for 2 s so that it cannot turn or drive away, far enough to turn on the spot towards the new path. It only moves
   while the LiDAR sector on that side is clear. After STUCK_N back-offs at one place it gives up this attempt.
7. A box that moved during the last LIVE_FOR seconds may move again (someone is pushing it): the planner keeps the
   robot LIVE_R away from it whenever another way exists. If the next metre of the path still leads closer than
   PAUSE_R to it, the robot first waits until the box has stood for PAUSE_FOR seconds.
"""
import math
import os
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

from . import arena as A
from .scan_match import transform

MOVING_SPEED = 0.08      # m/s
CLUSTER_GAP = 0.15
OFF_MAP = 0.15
ZONE_SPEED = 0.35        # m/s in and near the obstacle zone
CLEAR_R = 0.70           # m between robot and box centres (half-diagonals 0.35 + 0.18, plus 0.17 margin)
HORIZON = 3.0            # s of prediction for the "predict" policy
BACK_SPEED = 0.3         # m/s
EVADE_STEPS = (0.3, 0.5)  # m/s: speeds tried, back and forward, when a moving box closes in
EVADE_DELAY = 0.2        # s: assumed delay before the wheels follow a command
BACK_MAX = 0.5           # m per back-off from a standing box
TOUCH = 0.20             # m: predicted clearance to a moving box that starts a back-off (it ends at twice this)
BACK_GAP = 0.40          # m: free space ahead that ends a back-off from a standing box
TURN_R = 0.38            # m: no obstacle point nearer than this to the centre = safe to turn on the spot (half-diagonal 0.35)
STUCK_N = 3              # back-offs from standing boxes within 0.6 m and 40 s
STANDING = 0.22          # m: a standing box closer than this ahead leaves no room to drive on
EVADE_SPEED = 0.15       # m/s: slower tracks are often a standing box seen from a new angle
LIVE_FOR = 12.0          # s
LOST_FOR = 1.0           # s: a box missing from the scans keeps its history this long
PAUSE_FOR = 4.0          # s to wait before passing close to a box that has just stopped
PAUSE_R = 0.75           # m between centres that counts as close
LIVE_R = 0.95            # m between centres (robot half-diagonal 0.35, box 0.22, plus 0.38 to react)
RESUME_AFTER = 0.6       # s: the way must stay clear this long before the robot drives on
BOX_R = 0.22             # m: a pushed box seen as a disc (half side 0.175, corners 0.25)
BACKOFF = os.environ.get("LM_BACKOFF", "1") == "1"
SPEED_STEPS = (1.0, 0.75, 0.5, 0.3, 0.15)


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
        self.moved_at = -math.inf      # last time it was clearly moving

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
        self._lost = []             # tracks missing from the latest scans
        self.obs_robot = None
        self.waiting = False
        self.wait_started = None
        self.stops = 0
        self.replans = 0
        self.static_cells_added = 0
        self.policy = os.environ.get("LM_MOVER_POLICY", "wait")
        self.yields = 0
        self._yielding = False
        self.backoffs = 0
        self._back_from = None      # where the current back-off from a standing box started
        self._evading = 0.0
        self._stuck = []            # (t, x, y) of the recent back-offs from standing boxes
        self._last_block = -1.0

    # called every control step from Agent.go_to
    def __call__(self, agent, follower):
        pts = agent.scan_pts
        if pts is None or pts is self._last_scan:
            return self._gate(agent, follower)
        self._last_scan = pts
        if len(pts) == 0:           # a lost scan says nothing: keep what is known
            return self._gate(agent, follower)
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
        known = self.tracks + self._lost
        new_tracks = []
        for c in clusters:
            best = min(known, key=lambda tr: np.linalg.norm(tr.centre - c), default=None)
            if best is not None and np.linalg.norm(best.centre - c) < 0.4 and best not in new_tracks:
                best.hist.append((t, c))
                new_tracks.append(best)
            else:
                new_tracks.append(Track(c, t))
        self._lost = [tr for tr in known if tr not in new_tracks and t - tr.hist[-1][0] < LOST_FOR]
        self.tracks = new_tracks
        replan = False
        if BACKOFF:
            for tr in self.tracks:
                if tr.speed() >= EVADE_SPEED:
                    tr.moved_at = t
            live = [tr.centre for tr in self.tracks if t - tr.moved_at < LIVE_FOR and tr.speed() < MOVING_SPEED]
            if agent.map.set_live(live, LIVE_R, agent.pose) and self._path_crosses_live(agent, follower):
                replan = True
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

    def _path_crosses_live(self, agent, follower):
        pts = self._path_points(agent, follower, np.arange(0.2, 3.0, 0.1))
        return any(agent.map.live[agent.map.cell(x, y)] for x, y in pts
                   if abs(x) < A.ARENA_X / 2 and abs(y) < A.ARENA_Y / 2)

    def _leads_to_live(self, agent, follower):
        """The next metre of the path gets close to a box that stopped less than PAUSE_FOR seconds ago."""
        t = agent.io.time()
        for tr in self.tracks:
            if tr.speed() < MOVING_SPEED and t - tr.moved_at < PAUSE_FOR:
                d = np.linalg.norm(self._path_points(agent, follower, np.arange(0.1, 1.05, 0.1)) - tr.centre, axis=1).min()
                if d < PAUSE_R and d < math.hypot(agent.pose[0] - tr.centre[0], agent.pose[1] - tr.centre[1]) - 0.03:
                    return True
        return False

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

    def _side_clear(self, agent, direction, dist=0.35):
        """No LiDAR point (walls included) within `dist` behind (-1) or in front of (+1) the robot."""
        p = agent.scan_pts
        x = p[:, 0] * direction - A.ROBOT_LENGTH / 2
        return not ((x > 0) & (x < dist) & (np.abs(p[:, 1]) < A.ROBOT_WIDTH / 2 + 0.05)).any()

    def _mover_clearance(self, agent, v):
        """Smallest predicted gap (m) to a moving box over the next 2.5 s if the robot drives straight at v (m/s).

        Negative values are the depth of the overlap, so that two bad options can still be compared."""
        x, y, yaw = agent.pose
        best = math.inf
        for tr in self.tracks:
            if tr.speed() < EVADE_SPEED:
                continue
            for dt in np.arange(0.0, 2.51, 0.25):
                p = tr.centre + tr.velocity() * dt
                dx, dy = p[0] - x, p[1] - y
                fx = dx * math.cos(yaw) + dy * math.sin(yaw) - v * max(dt - EVADE_DELAY, 0.0)
                fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
                qx, qy = abs(fx) - A.ROBOT_LENGTH / 2, abs(fy) - A.ROBOT_WIDTH / 2
                gap = math.hypot(max(qx, 0), max(qy, 0)) if qx > 0 or qy > 0 else max(qx, qy)
                best = min(best, gap - BOX_R)
        return best

    def _path_points(self, agent, follower, dist):
        """Points along the remaining path at the given arc lengths from the robot."""
        x, y, _ = agent.pose
        pts = [(x, y)] + [tuple(p) for p in follower.path[follower.seg + 1:]]
        out, acc, k = [], 0.0, 0
        for d in dist:
            while k < len(pts) - 1 and acc + math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]) < d:
                acc += math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
                k += 1
            if k >= len(pts) - 1:
                out.append(pts[-1])
                continue
            (ax, ay), (bx, by) = pts[k], pts[k + 1]
            seg = math.hypot(bx - ax, by - ay)
            s = (d - acc) / seg if seg > 1e-6 else 0.0
            out.append((ax + s * (bx - ax), ay + s * (by - ay)))
        return np.array(out)

    def _safe_speed(self, agent, follower, v_top):
        """Predictive yielding: the highest speed whose 3 s roll-out keeps clear of every moving track."""
        movers = [tr for tr in self.tracks if tr.speed() >= MOVING_SPEED]
        if not movers:
            return v_top
        ts = np.arange(0.0, HORIZON + 1e-9, 0.25)
        for frac in SPEED_STEPS:
            v = v_top * frac
            robot = self._path_points(agent, follower, v * ts)
            if all(np.min(np.linalg.norm(robot - (tr.centre + np.outer(ts, tr.velocity())), axis=1)) >= CLEAR_R
                   for tr in movers):
                return v
        return 0.0

    def _gate(self, agent, follower):
        """Slow down in the obstacle zone, stop for close obstacles and wait for moving ones."""
        x, y, _ = agent.pose
        oz = A.OBSTACLE_ZONE
        near_zone = abs(x - oz.x) < oz.sx / 2 + 0.8 and abs(y - oz.y) < oz.sy / 2 + 0.8
        follower.v_max = ZONE_SPEED if near_zone else 0.5
        v_now = follower.v_max
        gap = self._corridor_gap(agent)
        must_stop = gap < stop_distance(v_now) - 0.05 and gap < 0.6
        if self.policy == "predict":
            v_safe = self._safe_speed(agent, follower, follower.v_max)
            mover = v_safe <= 0.0
            if 0.0 < v_safe < follower.v_max:
                if not self._yielding:
                    self.yields += 1
                    self.log("YIELD", v=v_safe)
                self._yielding = True
                follower.v_max = v_safe
            else:
                self._yielding = False
        else:
            mover = self._mover_near_path(agent)
        if BACKOFF and not mover and self._leads_to_live(agent, follower):
            mover = True
        now = agent.io.time()
        if self._back_from is not None and not mover:
            moved = math.hypot(x - self._back_from[0], y - self._back_from[1])
            if moved < BACK_MAX and gap < BACK_GAP and self._side_clear(agent, -1):
                follower.hold, follower.hold_v = True, -BACK_SPEED
                return None
            self._back_from = None
            self.waiting = follower.hold = False
            self._stuck = [s for s in self._stuck if now - s[0] < 40 and math.hypot(x - s[1], y - s[2]) < 0.6] + [(now, x, y)]
            if len(self._stuck) >= STUCK_N:
                self._stuck = []
                agent.map.clear_dynamic()        # old positions of a pushed box may be what blocks the way
                self.log("GIVE_UP", reason="stuck in front of a standing box")
                return "abort"
            return "replan_align"
        if BACKOFF and follower.align and not mover and np.linalg.norm(self.obs_robot, axis=1).min(initial=9.0) > TURN_R:
            self.waiting = follower.hold = False       # something is close ahead, but turning on the spot is safe
            return None
        if must_stop or mover:
            self._last_block = now
        elif BACKOFF and self.waiting and now - self._last_block < RESUME_AFTER:
            follower.hold_v = 0.0          # keep standing: one clear scan is not enough
            return None
        if must_stop or mover:
            if not self.waiting:
                self.waiting, self.wait_started = True, agent.io.time()
                self.stops += 1
                self.log("STOP", reason="moving obstacle" if mover else "obstacle ahead", gap=gap)
            follower.hold = True
            follower.hold_v = 0.0
            if BACKOFF:
                here = self._mover_clearance(agent, 0.0)
                move = 0.0
                if here < (2 * TOUCH if self._evading else TOUCH):
                    options = [(self._mover_clearance(agent, k * v), k * v) for k in (-1, 1) if self._side_clear(agent, k)
                               for v in EVADE_STEPS]
                    # prefer the current direction and the lower speed unless another option is clearly better
                    gain, v = max(options, key=lambda o: o[0] + 0.05 * (o[1] * self._evading > 0) - 0.05 * abs(o[1]),
                                  default=(here, 0.0))
                    if gain > here + 0.03:
                        move = v
                if move:
                    follower.hold_v = move
                    if not self._evading:
                        self.backoffs += 1
                        self.log("BACK_OFF" if move < 0 else "MOVE_ON", reason="moving box closing in", clearance=here)
                self._evading = move
                if self._back_from is None and not mover and gap < STANDING and agent.io.time() - self.wait_started > 2.0:
                    self._back_from = (x, y)
                    self.backoffs += 1
                    self.log("BACK_OFF", reason="box standing against the robot", gap=gap)
                    return None
                if mover:
                    self._back_from = None
            # a static obstacle that keeps the corridor blocked for 2 s: map it and replan
            if not mover and agent.io.time() - self.wait_started > 2.0:
                self.waiting = False
                follower.hold = False
                return "replan"
        else:
            if self.waiting:
                self.log("RESUME", waited=agent.io.time() - self.wait_started)
            self.waiting = False
            self._back_from = None
            self._evading = 0.0
            follower.hold = False
        return None
