"""Skid-steer (4 wheels, 2 per side) kinematics and open-loop odometry. Plain Python.

Without wheel encoders the robot cannot measure its speed. We use a simple motor model
instead, which you calibrate once (SETUP.md → "Calibrate the drive"):

    wheel speed = 0                                                     if |duty| < min_duty
                = (|duty| - min_duty) / (max_duty - min_duty) * max_wheel_speed   otherwise

  max_wheel_speed  m/s of the wheel rim at max_duty (on the floor, battery charged)
  max_duty         highest motor power used. 0.6 keeps 6 V motors at about 6 V on a 12 V
                   battery (the L298N loses ~2 V). Must match MAX_DUTY in the firmware.
  min_duty         duty below which the motors don't turn (L298N loses ~2 V)
  track_scale      skid-steer wheels slip sideways when turning, so the robot turns
                   slower than a 2-wheel robot of the same width would. The effective
                   track = track_width * track_scale (typically 1.3 .. 2.0).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class DriveModel:
    track_width: float = 0.13       # m, left wheel centre to right wheel centre
    wheel_radius: float = 0.03      # m
    track_scale: float = 1.6
    max_wheel_speed: float = 0.35   # m/s at max_duty
    min_duty: float = 0.35
    max_duty: float = 0.6
    # Skid steer has to drag its wheels sideways to turn, which takes far more torque than
    # driving straight. ONLY a spin on the spot gets this minimum duty: in a curve it would erase
    # the left/right difference (the robot goes straight) or turn the curve into a spin.
    turn_min_duty: float = 0.5
    spin_max_linear: float = 0.02    # m/s: more forward speed than this is a curve, not a spin
    turn_threshold: float = 0.05     # rad/s: below this the command counts as straight

    @property
    def _span(self) -> float:
        return max(self.max_duty - self.min_duty, 1e-6)

    @property
    def effective_track(self) -> float:
        return self.track_width * self.track_scale

    # ----------------------------------------------------------------- commands
    def wheel_speeds(self, linear: float, angular: float):
        """Robot twist (m/s, rad/s) -> left/right wheel rim speed (m/s)."""
        half = 0.5 * angular * self.effective_track
        left, right = linear - half, linear + half
        # keep the turn/forward ratio if one side would exceed the maximum
        peak = max(abs(left), abs(right))
        if peak > self.max_wheel_speed > 0:
            k = self.max_wheel_speed / peak
            left, right = left * k, right * k
        return left, right

    def speed_to_duty(self, v: float) -> float:
        if abs(v) < 1e-3 or self.max_wheel_speed <= 0:
            return 0.0
        d = self.min_duty + self._span * min(abs(v) / self.max_wheel_speed, 1.0)
        return math.copysign(min(d, self.max_duty), v)

    def twist_to_duty(self, linear: float, angular: float):
        left, right = self.wheel_speeds(linear, angular)
        dl, dr = self.speed_to_duty(left), self.speed_to_duty(right)
        # The floor is only for spinning on the spot. With any real forward speed it would erase
        # the steering (both sides forward) or drop the forward motion (sides opposite).
        spinning = dl * dr <= 0.0 and abs(linear) < self.spin_max_linear
        if abs(angular) > self.turn_threshold and spinning:
            floor = min(self.turn_min_duty, self.max_duty)
            dl = math.copysign(max(abs(dl), floor), dl) if dl else 0.0
            dr = math.copysign(max(abs(dr), floor), dr) if dr else 0.0
        return dl, dr

    def twist_to_wheel_radps(self, linear: float, angular: float):
        left, right = self.wheel_speeds(linear, angular)
        return left / self.wheel_radius, right / self.wheel_radius

    # ----------------------------------------------------------------- estimates
    def duty_to_speed(self, d: float) -> float:
        a = abs(d)
        if a < self.min_duty or self.min_duty >= self.max_duty:
            return 0.0
        return math.copysign(min((a - self.min_duty) / self._span, 1.0) * self.max_wheel_speed, d)

    def body_twist(self, v_left: float, v_right: float):
        """Wheel rim speeds (m/s) -> robot (linear m/s, angular rad/s)."""
        return 0.5 * (v_left + v_right), (v_right - v_left) / self.effective_track


class Odometry2D:
    """Integrates body velocity into a pose in the odom frame."""

    def __init__(self):
        self.x = self.y = self.theta = 0.0
        self.linear = self.angular = 0.0

    def update(self, linear: float, angular: float, dt: float):
        self.linear, self.angular = linear, angular
        if dt <= 0 or dt > 0.5:        # first sample or a gap: don't jump
            return
        mid = self.theta + 0.5 * angular * dt
        self.x += linear * math.cos(mid) * dt
        self.y += linear * math.sin(mid) * dt
        self.theta = math.atan2(math.sin(self.theta + angular * dt), math.cos(self.theta + angular * dt))
