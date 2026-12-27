"""Keyboard driving from the dashboard (mapping mode only): speed limits and the obstacle guard.

No ROS here, so it is unit-tested on its own (tests/test_teleop.py).

The guard uses BOTH sensors, because they see different things:
  * LiDAR (scan plane 13.5 cm): all around. Blocks driving forward/backward when a scan point is
    within `stop_m` of the front/rear edge of the robot, inside the robot's width (+ margin).
  * Ultrasonic (7.2 cm, front only): sees low objects under the LiDAR's plane. Blocks forward
    driving below `us_stop_m`.
Turning on the spot is never blocked, so the robot can always turn away. The STM32 still has its
own 20 cm forward block underneath all of this.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class TeleopConfig:
    max_linear: float = 0.20        # m/s at speed level 1.0
    max_angular: float = 2.0        # rad/s at speed level 1.0 (turning on the spot)
    # Driving AND turning: limit the turn so the inner wheels keep rolling forward. They stop
    # when |turn| * half_track = |speed|; curve_ratio 0.6 keeps them at 40 % of the speed.
    curve_ratio: float = 0.6
    half_track_m: float = 0.104     # robot.yaml: track_width 0.13 * track_scale 1.6 / 2
    stop_m: float = 0.25            # LiDAR: keep this much free space ahead/behind the robot
    us_stop_m: float = 0.20         # ultrasonic: forward blocked below this
    front_m: float = 0.128          # robot edges from base_link (nav2.yaml footprint)
    rear_m: float = 0.128
    half_width_m: float = 0.085
    side_margin_m: float = 0.04     # also guard a little wider than the robot


def clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


def command(forward: float, turn: float, level: float, cfg: TeleopConfig):
    """Arrow keys (-1/0/1 each; turn +1 = left) and a speed level (0.25..1) ->
    (linear m/s, angular rad/s). Driving and turning at once makes a curve. Left always turns
    the robot to its left (counter-clockwise), also while reversing."""
    level = max(0.25, min(1.0, float(level)))
    lin = clamp(float(forward), 1.0) * cfg.max_linear * level
    ang = clamp(float(turn), 1.0) * cfg.max_angular * level
    if lin and ang:
        ang = clamp(ang, cfg.curve_ratio * abs(lin) / cfg.half_track_m)
    return lin, ang


def blocked(points_base, us_range: float | None, cfg: TeleopConfig):
    """Which directions are blocked. points_base: iterable of (x, y) LiDAR hits in base_link.
    Returns (front_blocked, rear_blocked, reason)."""
    front = rear = False
    reason = None
    w = cfg.half_width_m + cfg.side_margin_m
    for x, y in points_base:
        if abs(y) > w:
            continue
        if cfg.front_m < x < cfg.front_m + cfg.stop_m:
            front = True
            reason = reason or f"LiDAR: obstacle {100 * (x - cfg.front_m):.0f} cm ahead"
        elif -cfg.rear_m - cfg.stop_m < x < -cfg.rear_m:
            rear = True
            reason = reason or f"LiDAR: obstacle {100 * (-cfg.rear_m - x):.0f} cm behind"
    if us_range is not None and math.isfinite(us_range) and us_range < cfg.us_stop_m:
        front = True
        reason = f"Ultrasonic: obstacle {100 * us_range:.0f} cm ahead"
    return front, rear, reason


def guard(lin: float, ang: float, front_blocked: bool, rear_blocked: bool):
    """Drop the part of the motion that drives into an obstacle; keep turning."""
    if lin > 0 and front_blocked:
        lin = 0.0
    if lin < 0 and rear_blocked:
        lin = 0.0
    return lin, ang


def scan_to_base(ranges, angle_min: float, angle_inc: float, range_min: float, range_max: float,
                 laser_x: float, laser_y: float, laser_yaw: float, max_range: float = 1.0):
    """LaserScan ranges -> (x, y) points in base_link; only hits closer than max_range."""
    out = []
    c0, s0 = math.cos(laser_yaw), math.sin(laser_yaw)
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min < r < min(range_max, max_range)):
            continue
        a = angle_min + i * angle_inc
        lx, ly = r * math.cos(a), r * math.sin(a)
        out.append((laser_x + c0 * lx - s0 * ly, laser_y + s0 * lx + c0 * ly))
    return out
