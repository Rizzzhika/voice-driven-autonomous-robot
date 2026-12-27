"""Sensor positions live in several files: they must agree, and the LiDAR angle rule must hold."""
import math
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..")
SRC = os.path.join(ROOT, "robot_ws", "src")
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import sensor_check as S  # noqa: E402


def values(path, pattern):
    with open(os.path.join(SRC, path)) as f:
        return {k: float(v) for k, v in re.findall(pattern, f.read())}


def test_all_files_have_the_same_sensor_positions():
    name = r'((?:lidar|cam|us|imu)_(?:x|y|z|yaw|pitch))'
    arg = r'DeclareLaunchArgument\("' + name + r'", default_value="(-?[\d.]+)"'
    urdf = values("robot_description/urdf/robot.urdf.xacro", r'arg name="' + name + r'" default="(-?[\d.]+)"')
    assert urdf["lidar_z"] == 0.135 and urdf["cam_z"] == 0.114 and urdf["us_z"] == 0.072
    others = {"description": values("robot_description/launch/description.launch.py", '"' + name + r'": "(-?[\d.]+)"')}
    for f in ("robot", "dashboard", "lidar"):
        others[f] = values(f"robot_bringup/launch/{f}.launch.py", arg)
    for f, vals in others.items():
        assert vals, f
        for k, v in vals.items():
            assert urdf[k] == v, (f, k, v, urdf[k])


def test_lidar_yaw_is_the_direction_the_cable_points():
    """Slamtec's A2 diagram + driver code: device angle t is clockwise from OPPOSITE the cable,
    and the driver publishes it at pi - t, so ROS X (angle 0) is the cable side."""
    # robot-frame direction (counter-clockwise from the front) in which the cable points
    for cable, cable_deg in {"back": 180, "front": 0, "left": 90, "right": -90}.items():
        yaw = math.radians(cable_deg)                    # the rule under test
        device_zero = cable_deg + 180                    # device 0 deg is opposite the cable
        device_deg = (device_zero - 0) % 360             # CLOCKWISE from device 0 to the robot's front
        ros = math.pi - math.radians(device_deg)
        n, inc = 720, math.radians(0.5)
        r = [3.0] * n
        centre = round(((ros + math.pi) % (2 * math.pi)) / inc)
        for k in range(-16, 17):
            r[(centre + k) % n] = 0.4
        m = S.sector_medians(r, -math.pi, inc, 0.15, yaw)
        assert [k for k, v in m.items() if v < 1] == ["AHEAD"], (cable, m)
