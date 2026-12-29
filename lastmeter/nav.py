"""Grid map, A* planning and pure-pursuit path following."""
import heapq
import math

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt

from . import arena as A

RES = 0.05


class GridMap:
    """Occupancy grid of what is known before the run, plus obstacles added from LiDAR."""

    def __init__(self, inflate=0.33, res=RES):
        self.res = res
        self.nx, self.ny = int(A.ARENA_X / res), int(A.ARENA_Y / res)
        self.static = np.zeros((self.nx, self.ny), bool)
        self.dynamic = np.zeros_like(self.static)
        self.inflate = inflate
        self.live = np.zeros_like(self.static)    # wide berth around boxes that moved recently (a preference, not a wall)
        hx, hy = A.ARENA_X / 2, A.ARENA_Y / 2
        self.static[0, :] = self.static[-1, :] = self.static[:, 0] = self.static[:, -1] = True
        cx, cy = A.CARD_STAND
        self._box(cx, cy, 0.3, 0.04)
        for i in range(len(A.PICKUPS)):
            ix, iy = A.item_xy(i)
            self._box(ix, iy, A.ITEM_SIZE, A.ITEM_SIZE)
        for z in A.DROPOFFS:
            self._box(z.x + z.sx / 2 + 0.15, z.y, 0.2, 0.2)
        self._update()

    def _box(self, cx, cy, sx, sy, layer=None):
        layer = self.static if layer is None else layer
        i0, j0 = self.cell(cx - sx / 2, cy - sy / 2)
        i1, j1 = self.cell(cx + sx / 2, cy + sy / 2)
        layer[max(i0, 0):min(i1 + 1, self.nx), max(j0, 0):min(j1 + 1, self.ny)] = True

    def cell(self, x, y):
        return int((x + A.ARENA_X / 2) / self.res), int((y + A.ARENA_Y / 2) / self.res)

    def centre(self, i, j):
        return (i + 0.5) * self.res - A.ARENA_X / 2, (j + 0.5) * self.res - A.ARENA_Y / 2

    def _update(self):
        occ = self.static | self.dynamic
        d = distance_transform_edt(~occ) * self.res
        self.blocked = d < self.inflate
        # soft cost: prefer to keep away from things
        self.cost = 1.0 + 3.0 * np.clip((self.inflate + 0.3 - d) / 0.3, 0, 1)

    def clear_dynamic(self):
        self.dynamic[:] = False
        self._update()

    def add_points(self, pts):
        """Mark world points (N x 2) as obstacles (e.g. LiDAR returns that do not belong to the map)."""
        new = np.zeros_like(self.dynamic)
        for x, y in pts:
            i, j = self.cell(x, y)
            if 0 <= i < self.nx and 0 <= j < self.ny:
                new[i, j] = True
        new = binary_dilation(new, iterations=1)   # dilate only the new points, once
        if (new & ~self.dynamic).any():
            self.dynamic |= new
            self._update()

    def set_live(self, centres, radius, robot):
        """Keep the robot's centre `radius` m away from these points if there is another way. True if it changed.

        A robot that is already closer gets a smaller zone (never nearer than now), so that it is not walled in."""
        new = np.zeros_like(self.live)
        if len(centres):
            xs = (np.arange(self.nx) + 0.5) * self.res - A.ARENA_X / 2
            ys = (np.arange(self.ny) + 0.5) * self.res - A.ARENA_Y / 2
            for cx, cy in centres:
                new |= np.hypot(xs[:, None] - cx, ys[None, :] - cy) < min(radius, math.hypot(robot[0] - cx, robot[1] - cy) - 0.1)
        changed = bool((new & ~self.live).any())
        self.live = new
        return changed

    def free(self, x, y):
        i, j = self.cell(x, y)
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.blocked[i, j]

    def plan(self, start, goal):
        """A* on the grid; returns a list of (x, y) waypoints or None. Tries to respect the live zones first."""
        if self.live.any():
            path = self._plan(start, goal, self.blocked | self.live)
            if path is not None:
                return path
        return self._plan(start, goal, self.blocked)

    def _plan(self, start, goal, blocked):
        si, sj = self.cell(*start)
        gi, gj = self.cell(*goal)
        blocked = blocked.copy()
        # the robot's own cell and the goal may sit inside the inflation (e.g. at a station): allow them
        for ci, cj in ((si, sj), (gi, gj)):
            blocked[max(ci - 4, 0):ci + 5, max(cj - 4, 0):cj + 5] &= self.static[max(ci - 4, 0):ci + 5, max(cj - 4, 0):cj + 5]
        moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        openq = [(0.0, 0.0, si, sj)]
        came = {(si, sj): None}
        g = {(si, sj): 0.0}
        while openq:
            _, gc, i, j = heapq.heappop(openq)
            if (i, j) == (gi, gj):
                break
            if gc > g.get((i, j), math.inf):
                continue
            for di, dj, w in moves:
                ni, nj = i + di, j + dj
                if not (0 <= ni < self.nx and 0 <= nj < self.ny) or blocked[ni, nj]:
                    continue
                ng = gc + w * self.cost[ni, nj]
                if ng < g.get((ni, nj), math.inf):
                    g[(ni, nj)] = ng
                    came[(ni, nj)] = (i, j)
                    h = math.hypot(gi - ni, gj - nj)
                    heapq.heappush(openq, (ng + h, ng, ni, nj))
        if (gi, gj) not in came:
            return None
        cells, c = [], (gi, gj)
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        pts = [self.centre(i, j) for i, j in cells]
        pts[0], pts[-1] = tuple(start), tuple(goal)
        return self._shortcut(pts, blocked)

    def _line_free(self, a, b, blocked):
        n = int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2)) + 1
        for t in np.linspace(0, 1, n):
            i, j = self.cell(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            if blocked[i, j]:
                return False
        return True

    def _shortcut(self, pts, blocked):
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._line_free(pts[i], pts[j], blocked):
                j -= 1
            out.append(pts[j])
            i = j
        return out


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PurePursuit:
    def __init__(self, path, lookahead=0.35, v_max=0.5, w_max=1.0, turn_in_place=0.7):
        self.path = path
        self.ld = lookahead
        self.v_max, self.w_max = v_max, w_max
        self.turn_in_place = turn_in_place   # rad: rotate on the spot above this heading error
        self.seg = 0
        self.hold = False
        self.align = False      # turn on the spot towards the path before driving (after a back-off)

    def command(self, pose):
        x, y, yaw = pose
        # advance along the path
        while self.seg < len(self.path) - 2:
            ax, ay = self.path[self.seg + 1]
            if math.hypot(ax - x, ay - y) < self.ld:
                self.seg += 1
            else:
                break
        tx, ty = self.lookahead_point(x, y)
        gx, gy = self.path[-1]
        dist_goal = math.hypot(gx - x, gy - y)
        alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
        self.align = self.align and abs(alpha) > 0.15
        if abs(alpha) > self.turn_in_place or self.align:
            return 0.0, math.copysign(min(self.w_max, 1.5 * abs(alpha)), alpha), dist_goal
        v = min(self.v_max, 0.6 * dist_goal + 0.05) * max(0.3, math.cos(alpha))
        w = 2 * v * math.sin(alpha) / max(self.ld, 1e-3)
        w = max(-self.w_max, min(self.w_max, w))
        return v, w, dist_goal

    def lookahead_point(self, x, y):
        for k in range(self.seg, len(self.path) - 1):
            (ax, ay), (bx, by) = self.path[k], self.path[k + 1]
            dx, dy = bx - ax, by - ay
            fx, fy = ax - x, ay - y
            a = dx * dx + dy * dy
            b = 2 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - self.ld ** 2
            disc = b * b - 4 * a * c
            if a > 0 and disc >= 0:
                t = (-b + math.sqrt(disc)) / (2 * a)
                if 0 <= t <= 1:
                    return ax + t * dx, ay + t * dy
        return self.path[-1]
