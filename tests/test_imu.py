"""MPU-6050 decoding and gyro-bias detection (no hardware, no ROS)."""
import math
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws/src/robot_imu"))

from robot_imu.mpu6050 import decode  # noqa: E402


def test_decode_units():
    raw = struct.pack(">7h", 0, 0, 8192, 0, 0, 0, 655)   # 1 g on z, 10 deg/s about z
    s = decode(raw)
    assert abs(s.az - 9.80665) < 1e-3
    assert abs(s.gz - math.radians(10.0)) < 1e-3
    assert abs(s.temp_c - 36.53) < 1e-6


def test_still_detector_finds_bias_and_rejects_motion():
    import importlib
    import types
    # mpu6050_node imports rclpy at module level; stub it so the pure helper can be tested anywhere
    for name in ("rclpy", "rclpy.node", "rclpy.qos", "sensor_msgs", "sensor_msgs.msg"):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules["rclpy.node"].Node = object
    sys.modules["rclpy.qos"].qos_profile_sensor_data = None
    sys.modules["sensor_msgs.msg"].Imu = object
    node_mod = importlib.import_module("robot_imu.mpu6050_node")
    d = node_mod.StillDetector(window=50)
    out = None
    for i in range(49):
        assert d.add(0.0, 0.0, 0.01, 9.8) is None
    out = d.add(0.0, 0.0, 0.01, 9.8)
    assert out is not None and abs(out[2] - 0.01) < 1e-9
    # a turn in the middle restarts the window
    for i in range(30):
        d.add(0.0, 0.0, 0.01, 9.8)
    assert d.add(0.0, 0.0, 0.8, 9.8) is None
    assert len(d.buf) == 1
