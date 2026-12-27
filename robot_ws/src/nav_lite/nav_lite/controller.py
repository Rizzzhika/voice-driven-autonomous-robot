"""Go-to-pose controller for a robot without LiDAR. Plain Python (unit-tested).

    TURN (face the goal)  ->  DRIVE (with heading correction)  ->  FINAL_TURN  ->  DONE

The ultrasonic sensor looks forward: closer than `slow_dist` the robot slows down,
closer than `stop_dist` it stops and waits; if the way stays blocked for
`blocked_timeout_s` the goal fails (the task manager then shows TASK FAILED).
The STM32 independently refuses to drive forward closer than 20 cm.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


@dataclass
class Params:
    max_linear: float = 0.20        # m/s
    min_linear: float = 0.06
    max_angular: float = 1.2        # rad/s
    k_linear: float = 0.8
    k_angular: float = 2.0
    pos_tolerance: float = 0.05     # m
    yaw_tolerance: float = 0.08     # rad
    overshoot_radius: float = 0.15  # m: goal slightly behind us counts as arrived (no circling)
    turn_in_place_above: float = 0.6  # rad heading error -> stop and turn again
    slow_dist: float = 0.60         # m
    stop_dist: float = 0.30         # m
    blocked_timeout_s: float = 10.0
    final_turn: bool = True


class GoTo:
    TURN, DRIVE, FINAL_TURN, DONE, FAILED = "turn", "drive", "final_turn", "done", "failed"

    def __init__(self, goal_x: float, goal_y: float, goal_yaw: float, params: Params | None = None):
        self.gx, self.gy, self.gyaw = goal_x, goal_y, goal_yaw
        self.p = params or Params()
        self.phase = self.TURN
        self.blocked_since: float | None = None
        self.reason = ""

    def distance(self, x: float, y: float) -> float:
        return math.hypot(self.gx - x, self.gy - y)

    def step(self, x: float, y: float, yaw: float, range_m: float | None, now: float):
        """Returns (linear, angular). Check .phase for DONE / FAILED."""
        p = self.p
        dist = self.distance(x, y)
        bearing = math.atan2(self.gy - y, self.gx - x)
        head_err = wrap(bearing - yaw)

        if self.phase in (self.TURN, self.DRIVE) and dist < p.pos_tolerance:
            self.phase = self.FINAL_TURN if p.final_turn else self.DONE

        if self.phase == self.TURN:
            if abs(head_err) < p.yaw_tolerance:
                self.phase = self.DRIVE
            else:
                return 0.0, clamp(p.k_angular * head_err, p.max_angular)

        if self.phase == self.DRIVE:
            if dist < p.overshoot_radius and abs(head_err) > math.pi / 2:
                self.phase = self.FINAL_TURN if p.final_turn else self.DONE
                return self.step(x, y, yaw, range_m, now)
            if abs(head_err) > p.turn_in_place_above:
                self.phase = self.TURN
                return 0.0, clamp(p.k_angular * head_err, p.max_angular)
            lin = max(p.min_linear, min(p.max_linear, p.k_linear * dist))
            if range_m is not None and range_m < p.stop_dist:
                if self.blocked_since is None:
                    self.blocked_since = now
                if now - self.blocked_since > p.blocked_timeout_s:
                    self.phase, self.reason = self.FAILED, "path blocked"
                return 0.0, 0.0
            self.blocked_since = None
            if range_m is not None and range_m < p.slow_dist:
                lin = max(p.min_linear, lin * 0.5)
            return lin, clamp(p.k_angular * head_err, p.max_angular)

        if self.phase == self.FINAL_TURN:
            err = wrap(self.gyaw - yaw)
            if abs(err) < p.yaw_tolerance:
                self.phase = self.DONE
            else:
                return 0.0, clamp(p.k_angular * err, p.max_angular)

        return 0.0, 0.0
