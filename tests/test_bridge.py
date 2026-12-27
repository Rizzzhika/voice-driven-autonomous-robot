"""Tests for the STM32 serial protocol, skid-steer kinematics and the nav_lite controller."""

import math
import os
import struct
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(ROOT, "robot_ws", "src", "stm32_bridge"))
sys.path.insert(0, os.path.join(ROOT, "robot_ws", "src", "nav_lite"))

from nav_lite.controller import GoTo, Params  # noqa: E402
from stm32_bridge import protocol as P  # noqa: E402
from stm32_bridge.kinematics import DriveModel, Odometry2D  # noqa: E402


# ------------------------------------------------------------------ protocol
def test_crc_matches_firmware_reference():
    # CRC-8/poly 0x07 "check" value for "123456789" is 0xF4
    assert P.crc8(b"123456789") == 0xF4


def state_frame(duty_l=0.5, duty_r=-0.25, flags=P.FLAG_OPEN_LOOP, rng=345):
    payload = struct.pack("<IiihhhhBH", 1234, 10, -20, 0, 0, int(duty_l * 1000), int(duty_r * 1000), flags, rng)
    return P.encode(P.MSG_STATE, payload)


def test_parser_handles_garbage_split_and_bad_crc():
    good = state_frame()
    bad = bytearray(state_frame())
    bad[-1] ^= 0xFF
    stream = b"\x00\xAA\x13" + bytes(bad) + good[:7]
    p = P.Parser()
    assert list(p.feed(stream)) == []
    frames = list(p.feed(good[7:]))
    assert len(frames) == 1 and p.bad_frames == 1
    st = P.decode(*frames[0])
    assert st.duty_left == 0.5 and st.duty_right == -0.25
    assert st.range_m == 0.345
    assert st.has(P.FLAG_OPEN_LOOP) and not st.has(P.FLAG_ESTOP_LATCHED)


def test_range_special_values():
    assert P.decode(*next(P.Parser().feed(state_frame(rng=P.RANGE_UNKNOWN)))).range_m is None
    assert math.isinf(P.decode(*next(P.Parser().feed(state_frame(rng=P.RANGE_FAR)))).range_m)


def test_pwm_command_clamps_and_encodes():
    f = P.pwm(1.5, -0.3)
    assert f[:4] == b"\xAA\x55\x02\x04"
    left, right = struct.unpack("<hh", f[4:8])
    assert (left, right) == (1500, -300)  # firmware clamps to MAX_DUTY itself
    assert P.crc8(f[2:8]) == f[8]


# ------------------------------------------------------------------ kinematics
M = DriveModel(track_width=0.13, track_scale=1.6, max_wheel_speed=0.45, min_duty=0.35)


def test_zero_command_gives_zero_duty():
    assert M.twist_to_duty(0, 0) == (0.0, 0.0)


def test_forward_is_symmetric_and_above_deadband():
    l, r = M.twist_to_duty(0.1, 0)
    assert l == r and l > M.min_duty


def test_turn_left_spins_wheels_opposite():
    l, r = M.twist_to_duty(0, 1.0)
    assert l < 0 < r and abs(l) == abs(r)


def test_saturation_keeps_turn_ratio():
    l, r = M.wheel_speeds(0.45, 3.0)
    assert max(abs(l), abs(r)) <= M.max_wheel_speed + 1e-9
    assert r > l


def test_duty_speed_roundtrip():
    for v in (0.05, 0.2, -0.3, 0.45):
        assert abs(M.duty_to_speed(M.speed_to_duty(v)) - v) < 1e-9
    assert M.duty_to_speed(0.2) == 0.0     # below the deadband the motors don't turn


def test_odometry_straight_and_turn():
    o = Odometry2D()
    for _ in range(50):
        o.update(0.2, 0.0, 0.02)
    assert abs(o.x - 0.2) < 1e-6 and abs(o.y) < 1e-9
    for _ in range(50):
        o.update(0.0, math.pi / 2, 0.02)
    assert abs(o.theta - math.pi / 2) < 1e-6


# ------------------------------------------------------------------ nav_lite
def simulate(goal, rng=None, steps=4000, dt=0.05):
    ctl = GoTo(*goal, Params())
    x = y = th = 0.0
    t = 0.0
    for _ in range(steps):
        lin, ang = ctl.step(x, y, th, rng(x, y) if rng else None, t)
        if ctl.phase in (GoTo.DONE, GoTo.FAILED):
            break
        th += ang * dt
        x += lin * math.cos(th) * dt
        y += lin * math.sin(th) * dt
        t += dt
    return ctl, x, y, th


def test_goto_reaches_goal_and_heading():
    ctl, x, y, th = simulate((1.0, 1.0, math.pi))
    assert ctl.phase == GoTo.DONE
    assert math.hypot(1 - x, 1 - y) < 0.06
    assert abs(math.atan2(math.sin(th - math.pi), math.cos(th - math.pi))) < 0.2


def test_goto_goal_behind_turns_first():
    ctl = GoTo(-1.0, 0.0, 0.0, Params())
    lin, ang = ctl.step(0, 0, 0, None, 0)
    assert lin == 0.0 and ang != 0.0


def test_goto_blocked_waits_then_fails():
    ctl, x, y, _ = simulate((2.0, 0.0, 0.0), rng=lambda x, y: 0.2)
    assert ctl.phase == GoTo.FAILED and ctl.reason == "path blocked"
    assert x < 0.01                         # never drove into the obstacle


def test_goto_far_obstacle_does_not_block():
    ctl, x, _, _ = simulate((1.0, 0.0, 0.0), rng=lambda x, y: 2.0)
    assert ctl.phase == GoTo.DONE and x > 0.85


def test_goto_obstacle_that_moves_away_resumes():
    ctl = GoTo(1.0, 0.0, 0.0, Params())
    assert ctl.step(0, 0, 0, 0.2, 0.0) == (0.0, 0.0)          # blocked: wait
    lin, _ = ctl.step(0, 0, 0, 1.5, 3.0)                      # person walked away
    assert lin > 0 and ctl.phase == GoTo.DRIVE


def test_goto_overshoot_does_not_circle():
    ctl = GoTo(0.30, 0.0, 0.0, Params())
    ctl.phase = GoTo.DRIVE
    ctl.step(0.36, 0.0, 0.0, None, 0.0)       # 6 cm past the goal, goal is behind us
    assert ctl.phase in (GoTo.FINAL_TURN, GoTo.DONE)


def test_default_power_cap_round_trips():
    m = DriveModel()                       # defaults match robot.yaml / config.h MAX_DUTY
    assert m.max_duty == 0.6
    assert abs(m.speed_to_duty(10.0) - 0.6) < 1e-9          # never above the cap
    assert abs(m.duty_to_speed(0.6) - m.max_wheel_speed) < 1e-9
    v = 0.2
    assert abs(m.duty_to_speed(m.speed_to_duty(v)) - v) < 1e-9


def test_turning_gets_a_power_floor():
    """Skid steer needs extra torque to turn: every moving side gets >= turn_min_duty."""
    from stm32_bridge.kinematics import DriveModel
    m = DriveModel(min_duty=0.35, max_duty=0.6, max_wheel_speed=0.35, turn_min_duty=0.5)
    dl, dr = m.twist_to_duty(0.0, 0.6)                 # spin left on the spot
    assert dl == -0.5 and dr == 0.5
    dl, dr = m.twist_to_duty(0.1, 0.0)                 # straight: no floor, normal duty
    assert 0.35 < dl < 0.5 and dl == dr
    dl, dr = m.twist_to_duty(0.0, 0.0)
    assert dl == dr == 0.0
    big = DriveModel(max_duty=0.6, turn_min_duty=0.9).twist_to_duty(0.0, 1.0)
    assert abs(big[1]) <= 0.6                          # never above the power cap


def test_curves_keep_their_steering():
    """A curve (both sides forward) must not be flattened to straight by the turn floor."""
    from stm32_bridge.kinematics import DriveModel
    m = DriveModel(track_width=0.13, track_scale=1.6, min_duty=0.35, max_duty=0.6,
                   max_wheel_speed=0.35, turn_min_duty=0.6)   # robot.yaml values
    for lin, ang in [(0.15, 0.1), (0.15, 0.5), (0.10, -0.3), (0.2, 1.0)]:
        dl, dr = m.twist_to_duty(lin, ang)
        assert dl > 0 and dr > 0
        assert (dr > dl) if ang > 0 else (dl > dr), (lin, ang, dl, dr)
    dl, dr = m.twist_to_duty(0.0, 0.16)                # small spin on the spot: still floored
    assert dl == -0.6 and dr == 0.6
    dl, dr = m.twist_to_duty(-0.1, 0.5)                # reversing curve keeps its steering too
    assert dl < 0 and dr < 0 and dl != dr


def test_tight_curve_is_not_turned_into_a_spin():
    """Sides opposite but with real forward speed: keep the forward motion, no floor."""
    from stm32_bridge.kinematics import DriveModel
    m = DriveModel(track_width=0.13, track_scale=1.6, min_duty=0.35, max_duty=0.6,
                   max_wheel_speed=0.35, turn_min_duty=0.6)
    dl, dr = m.twist_to_duty(0.10, 1.0)
    assert abs(dl) < abs(dr), (dl, dr)
    v, _ = m.body_twist(m.duty_to_speed(dl), m.duty_to_speed(dr))
    assert v > 0.05
