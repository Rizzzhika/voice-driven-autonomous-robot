"""Simulated lab: occupancy grid, places, a moving person, and an A* planner."""

from __future__ import annotations

import heapq
import math

import numpy as np

RES = 0.05            # map resolution, metres per cell
WIDTH_M, HEIGHT_M = 15.0, 10.0
ORIGIN = (-0.5, -0.5)  # world position of cell (0, 0)
ROBOT_RADIUS = 0.22


def _cell(x, y):
    return int((x - ORIGIN[0]) / RES), int((y - ORIGIN[1]) / RES)


class World:
    def __init__(self):
        w, h = int(WIDTH_M / RES), int(HEIGHT_M / RES)
        self.width, self.height = w, h
        grid = np.full((h, w), -1, dtype=np.int8)   # row 0 = bottom (ROS convention)

        def rect(x0, y0, x1, y1, value):
            c0, r0 = _cell(x0, y0)
            c1, r1 = _cell(x1, y1)
            grid[max(r0, 0):max(r1, 0), max(c0, 0):max(c1, 0)] = value

        rect(0, 0, 14, 9, 0)                        # lab floor
        t = 0.12                                    # wall thickness
        rect(-t, -t, 14 + t, 0, 100)                # outer walls
        rect(-t, 9, 14 + t, 9 + t, 100)
        rect(-t, 0, 0, 9, 100)
        rect(14, 0, 14 + t, 9, 100)
        rect(8.5, 0, 8.5 + t, 3.4, 100)             # wall to the east room (door 3.4–4.6)
        rect(8.5, 4.6, 8.5 + t, 9, 100)
        rect(8.5, 6.0, 10.2, 6.0 + t, 100)          # wall to the north-east room (door 10.2–11.4)
        rect(11.4, 6.0, 14, 6.0 + t, 100)
        rect(2.4, 6.9, 4.6, 7.8, 100)               # workbench
        rect(5.2, 0.9, 7.0, 1.7, 100)               # PLC rack
        rect(11.0, 1.0, 13.2, 1.9, 100)             # cobot cell bench
        rect(0.0, 4.0, 0.6, 6.0, 100)               # cupboard
        self.truth = grid

        # Hidden from the map, seen only by the "LiDAR": a chair someone left out.
        self.chair = (6.3, 4.6, 0.25)
        # A person walking up and down the main room.
        self.person_path = [(4.8, 2.6), (4.8, 6.0)]
        self.person_speed = 0.35
        self.person_t = 0.0

        # name: (x, y, theta, tag_id). Tag IDs as printed in apriltag_landmarks_printable.pdf.
        self.places = {
            "Home": (1.2, 1.2, 0.0, 11),
            "PLC1": (3.5, 6.3, math.pi / 2, 0),
            "PLC2": (2.0, 3.0, math.pi / 2, 1),
            "PLC3": (6.5, 7.8, math.pi / 2, 2),
            "PID1": (6.1, 2.3, -math.pi / 2, 3),
            "PID2": (3.5, 1.2, -math.pi / 2, 4),
            "PID3": (7.5, 4.2, 0.0, 5),
            "Cobot": (10.4, 4.0, 0.0, 6),
            "Station1": (12.2, 7.6, math.pi / 2, 7),
            "Station3": (9.5, 8.2, math.pi / 2, 9),
            "Station4": (13.0, 4.5, 0.0, 10),
        }
        # A tag that is in the lab but not registered yet (for the "add a place" demo).
        self.unregistered = {"Station2": (12.1, 2.6, -math.pi / 2, 8)}

        self._planning = self._inflate()

    # ------------------------------------------------------------------ dynamic obstacles
    def person(self):
        (x0, y0), (x1, y1) = self.person_path
        length = math.hypot(x1 - x0, y1 - y0)
        s = (self.person_t * self.person_speed) % (2 * length)
        f = s / length if s <= length else 2 - s / length
        return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f

    def step(self, dt):
        self.person_t += dt

    def scan_obstacles(self, rx, ry, max_range=4.0):
        """Points the LiDAR sees that are not on the saved map (chair + person)."""
        pts = []
        px, py = self.person()
        for (cx, cy, r) in [self.chair, (px, py, 0.22)]:
            if math.hypot(cx - rx, cy - ry) > max_range:
                continue
            facing = math.atan2(ry - cy, rx - cx)
            for k in range(-3, 4):
                a = facing + k * 0.35
                pts.append([round(cx + r * math.cos(a), 3), round(cy + r * math.sin(a), 3)])
        return pts

    def blocked_by_dynamic(self, x, y, clearance=0.55):
        px, py = self.person()
        cx, cy, cr = self.chair
        return math.hypot(px - x, py - y) < clearance or math.hypot(cx - x, cy - y) < cr + ROBOT_RADIUS

    # ------------------------------------------------------------------ planning
    def _inflate(self):
        occ = (self.truth != 0).astype(np.uint8)
        cx, cy, cr = self.chair                  # the planner "sees" the chair via the local costmap
        c, r = _cell(cx, cy)
        rad = int((cr + 0.05) / RES)
        occ[max(r - rad, 0):r + rad, max(c - rad, 0):c + rad] = 1
        k = int(math.ceil((ROBOT_RADIUS + 0.08) / RES))
        out = occ.copy()
        ys, xs = np.nonzero(occ)
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                if dx * dx + dy * dy > k * k:
                    continue
                yy, xx = ys + dy, xs + dx
                ok = (yy >= 0) & (yy < occ.shape[0]) & (xx >= 0) & (xx < occ.shape[1])
                out[yy[ok], xx[ok]] = 1
        # plan on a coarser 0.1 m grid for speed
        h2, w2 = out.shape[0] // 2, out.shape[1] // 2
        return out[: h2 * 2, : w2 * 2].reshape(h2, 2, w2, 2).max(axis=(1, 3))

    def plan(self, start, goal):
        g = self._planning
        res = RES * 2

        def cell(p):
            return int((p[0] - ORIGIN[0]) / res), int((p[1] - ORIGIN[1]) / res)

        def free(c):
            return 0 <= c[0] < g.shape[1] and 0 <= c[1] < g.shape[0] and g[c[1], c[0]] == 0

        s, t = cell(start), cell(goal)
        s = self._nearest_free(s, free)
        if s is None or not free(t):
            return None
        moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        openq = [(0.0, s)]
        came, cost = {s: None}, {s: 0.0}
        while openq:
            _, cur = heapq.heappop(openq)
            if cur == t:
                break
            for dx, dy, w in moves:
                n = (cur[0] + dx, cur[1] + dy)
                if not free(n):
                    continue
                nc = cost[cur] + w
                if nc < cost.get(n, 1e9):
                    cost[n] = nc
                    came[n] = cur
                    heapq.heappush(openq, (nc + math.hypot(t[0] - n[0], t[1] - n[1]), n))
        if t not in came:
            return None
        cells, c = [], t
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        pts = [(ORIGIN[0] + (cx + 0.5) * res, ORIGIN[1] + (cy + 0.5) * res) for cx, cy in cells]
        pts[0] = (start[0], start[1])
        pts[-1] = (goal[0], goal[1])
        return _smooth(_simplify(pts, free, cell))

    @staticmethod
    def _nearest_free(c, free):
        if free(c):
            return c
        for r in range(1, 8):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if free((c[0] + dx, c[1] + dy)):
                        return (c[0] + dx, c[1] + dy)
        return None


def _simplify(pts, free, cell):
    """Drop points while the straight line stays in free space (line-of-sight pruning)."""
    if len(pts) < 3:
        return pts
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not _clear(pts[i], pts[j], free, cell):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def _clear(a, b, free, cell):
    n = int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05) + 1
    for k in range(n + 1):
        f = k / n
        if not free(cell((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))):
            return False
    return True


def _smooth(pts, step=0.1):
    """Resample and round corners a little so the drawn path looks like Nav2's."""
    if len(pts) < 2:
        return pts
    dense = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for k in range(n):
            dense.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    dense.append(pts[-1])
    for _ in range(3):
        dense = [dense[0]] + [
            ((a[0] + 2 * b[0] + c[0]) / 4, (a[1] + 2 * b[1] + c[1]) / 4)
            for a, b, c in zip(dense, dense[1:], dense[2:])
        ] + [dense[-1]]
    return dense
