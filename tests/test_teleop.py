"""Keyboard-driving guard (robot_gateway/teleop.py): LiDAR + ultrasonic, no ROS needed."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "robot_ws", "src", "robot_gateway"))
from robot_gateway import teleop as T  # noqa: E402

CFG = T.TeleopConfig()


def test_arrow_keys_map_to_speeds():
    assert T.command(1, 0, 1.0, CFG) == (CFG.max_linear, 0.0)
    assert T.command(-1, 0, 0.5, CFG) == (-CFG.max_linear * 0.5, 0.0)
    lin, ang = T.command(0, 1, 1.0, CFG)                      # left = counter-clockwise
    assert lin == 0 and ang > 0
    lin, ang = T.command(-1, 1, 1.0, CFG)                     # reversing still turns left on "left"
    assert lin < 0 and ang > 0
    assert T.command(5, 0, 9, CFG) == (CFG.max_linear, 0.0)                 # clamped
    assert T.command(0, -5, 9, CFG) == (0.0, -CFG.max_angular)              # clamped (spin)
    lin, ang = T.command(1, -1, 1.0, CFG)                                   # curve: turn is limited
    assert lin == CFG.max_linear and -CFG.max_angular < ang < 0


def test_lidar_blocks_front_and_rear_but_not_sides():
    ahead = [(CFG.front_m + 0.10, 0.0)]
    assert T.blocked(ahead, None, CFG)[:2] == (True, False)
    behind = [(-CFG.rear_m - 0.10, 0.02)]
    assert T.blocked(behind, None, CFG)[:2] == (False, True)
    beside = [(0.0, 0.30)]                                    # wall beside the robot: drive past it
    assert T.blocked(beside, None, CFG)[:2] == (False, False)
    far = [(CFG.front_m + 0.60, 0.0)]
    assert T.blocked(far, None, CFG)[:2] == (False, False)


def test_ultrasonic_blocks_forward_only():
    front, rear, reason = T.blocked([], 0.12, CFG)
    assert front and not rear and "Ultrasonic" in reason
    assert T.blocked([], 0.5, CFG)[:2] == (False, False)
    assert T.blocked([], None, CFG)[:2] == (False, False)


def test_guard_keeps_turning_and_reversing():
    assert T.guard(0.2, 0.5, True, False) == (0.0, 0.5)       # can't go forward, can still turn
    assert T.guard(-0.2, 0.0, True, False) == (-0.2, 0.0)     # can back away
    assert T.guard(-0.2, 0.0, False, True) == (0.0, 0.0)


def test_scan_to_base_uses_the_lidar_mount():
    # LiDAR 6 cm in front of centre, facing forward: a hit 0.2 m straight ahead is at x = 0.26
    pts = T.scan_to_base([0.2], 0.0, 0.01, 0.15, 12.0, 0.06, 0.0, 0.0)
    assert abs(pts[0][0] - 0.26) < 1e-9 and abs(pts[0][1]) < 1e-9
    # mounted backwards (yaw = pi): the same reading is behind the LiDAR
    pts = T.scan_to_base([0.2], 0.0, 0.01, 0.15, 12.0, 0.06, 0.0, math.pi)
    assert abs(pts[0][0] - (0.06 - 0.2)) < 1e-9
    # too close (inside range_min) and too far are dropped
    assert T.scan_to_base([0.1, 5.0, float("inf")], 0.0, 0.1, 0.15, 12.0, 0, 0, 0) == []


def test_arrow_key_curves_reach_the_motors_as_curves():
    """The REAL keyboard code through the REAL motor code, with robot.yaml's values, at every
    speed level: forward/back + left/right must curve, never spin and never go straight."""
    import yaml
    root = os.path.join(os.path.dirname(__file__), "..", "robot_ws", "src")
    sys.path.insert(0, os.path.join(root, "stm32_bridge"))
    from stm32_bridge.kinematics import DriveModel
    with open(os.path.join(root, "robot_bringup", "config", "robot.yaml")) as f:
        y = yaml.safe_load(f)["stm32_bridge"]["ros__parameters"]
    keys = ["track_width", "wheel_radius", "track_scale", "max_wheel_speed", "min_duty", "max_duty", "turn_min_duty"]
    m = DriveModel(**{k: y[k] for k in keys})
    assert abs(CFG.half_track_m - m.effective_track / 2) < 1e-3      # the two files must agree
    for level in (0.25, 0.5, 0.75, 1.0):
        for fwd in (1, -1):
            for turn in (1, -1):
                lin, ang = T.command(fwd, turn, level, CFG)
                dl, dr = m.twist_to_duty(lin, ang)
                assert dl * fwd > 0 and dr * fwd > 0, (level, fwd, turn, dl, dr)   # not a spin
                assert (dr - dl) * turn > 0.005, (level, fwd, turn, dl, dr)        # really steers
        lin, ang = T.command(0, 1, level, CFG)                        # left alone is still a spin
        dl, dr = m.twist_to_duty(lin, ang)
        assert dl < 0 < dr
