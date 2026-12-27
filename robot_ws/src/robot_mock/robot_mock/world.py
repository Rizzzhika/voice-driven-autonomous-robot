"""2-D world for the mock robot: walls and boxes as line segments, AprilTags on them, ray casting.

No ROS here, so it can be unit-tested on its own (tests/test_mock_world.py).

Default world, a 6 x 4 m lab (metres, map/odom frame; the robot starts at (0, 0) facing +x):

        y = +2   ┌──── PLC1 ── PLC2 ── PLC3 ───────────────┐
                 │                                          │ Station4
                 │                                          │ Station3
     Home ►      │  robot ►            [box]  ◄Cobot[box]   │ Station2
                 │                                          │ Station1
        y = -2   └──── PID1 ── PID2 ── PID3 ───────────────┘
              x = -1                                      x = 5

Tag IDs and names follow apriltag_landmarks_printable.pdf (tag36h11, IDs 0-11).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Tag:
    id: int
    name: str
    x: float
    y: float
    nx: float   # unit normal: the direction the printed face points (into the room)
    ny: float


def tag_quat(nx: float, ny: float):
    """Quaternion of a tag frame whose z axis is the tag's outward normal (nx, ny, 0) and y axis is up
    (the convention of robot_vision's detector: tag z points out of the printed face)."""
    # rotation matrix columns: x = y_axis × z_axis, y = (0, 0, 1), z = (nx, ny, 0)
    r = np.array([[-ny, 0.0, nx], [nx, 0.0, ny], [0.0, 1.0, 0.0]])
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    if w > 1e-6:
        return ((r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w), w)
    # w ~ 0: 180-degree rotation; use the largest diagonal element
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(max(0.0, 1.0 + r[i, i] - r[j, j] - r[k, k])) * 2
    q = [0.0, 0.0, 0.0]
    q[i] = s / 4
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    return q[0], q[1], q[2], (r[k, j] - r[j, k]) / s


class World:
    def __init__(self, segments: list[tuple[float, float, float, float]], tags: list[Tag]):
        self.tags = tags
        seg = np.array(segments, dtype=float).reshape(-1, 4)
        self.p = seg[:, 0:2]                  # segment start
        self.d = seg[:, 2:4] - seg[:, 0:2]    # segment direction

    def cast(self, ox: float, oy: float, angles: np.ndarray, max_range: float) -> np.ndarray:
        """Distance from (ox, oy) along each world angle to the nearest segment (inf if none in range)."""
        rx, ry = np.cos(angles)[:, None], np.sin(angles)[:, None]       # (N, 1)
        px, py = self.p[:, 0][None, :] - ox, self.p[:, 1][None, :] - oy  # (1, M)
        dx, dy = self.d[:, 0][None, :], self.d[:, 1][None, :]
        den = rx * dy - ry * dx                                          # (N, M)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (px * dy - py * dx) / den       # distance along the ray
            u = (px * ry - py * rx) / den       # position along the segment, 0..1
        hit = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0.0) & (u <= 1.0)
        t = np.where(hit, t, np.inf).min(axis=1)
        return np.where(t <= max_range, t, np.inf)

    def visible_tags(self, cx: float, cy: float, cyaw: float, hfov: float, max_range: float,
                     min_facing: float = 0.2):
        """Tags the camera at (cx, cy) looking along cyaw can see: in the field of view, in range,
        facing the camera, and not hidden behind a wall or box. Yields (tag, distance, bearing, facing)."""
        for tag in self.tags:
            vx, vy = tag.x - cx, tag.y - cy
            dist = math.hypot(vx, vy)
            if dist < 0.05 or dist > max_range:
                continue
            bearing = math.atan2(vy, vx) - cyaw
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            if abs(bearing) > hfov / 2:
                continue
            facing = -(tag.nx * vx + tag.ny * vy) / dist   # 1 = seen head-on
            if facing < min_facing:
                continue
            ray = self.cast(cx, cy, np.array([math.atan2(vy, vx)]), max_range)[0]
            if ray < dist - 0.03:                          # something in between
                continue
            yield tag, dist, bearing, facing


def box(cx: float, cy: float, sx: float, sy: float):
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def default_world() -> World:
    x0, x1, y0, y1 = -1.0, 5.0, -2.0, 2.0
    walls = [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    obstacles = box(1.5, -0.9, 0.3, 0.3) + box(3.6, 0.0, 0.4, 0.4)
    tags = [
        Tag(0, "PLC1", 0.5, y1, 0, -1), Tag(1, "PLC2", 1.5, y1, 0, -1), Tag(2, "PLC3", 2.5, y1, 0, -1),
        Tag(3, "PID1", 0.5, y0, 0, 1), Tag(4, "PID2", 1.5, y0, 0, 1), Tag(5, "PID3", 2.5, y0, 0, 1),
        Tag(6, "Cobot", 3.6 - 0.2, 0.0, -1, 0),          # on the west face of the cobot's box
        Tag(7, "Station1", x1, -1.2, -1, 0), Tag(8, "Station2", x1, -0.4, -1, 0),
        Tag(9, "Station3", x1, 0.4, -1, 0), Tag(10, "Station4", x1, 1.2, -1, 0),
        Tag(11, "Home", x0, 0.0, 1, 0),
    ]
    return World(walls + obstacles, tags)


def empty_world() -> World:
    """Walls far away (20 x 20 m), no tags: for driving tests."""
    return World([(-10, -10, 10, -10), (10, -10, 10, 10), (10, 10, -10, 10), (-10, 10, -10, -10)], [])


WORLDS = {"default": default_world, "empty": empty_world}
