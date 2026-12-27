"""The maths in scripts/sensor_check.py (no ROS): a wrong test tool misled us before."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import sensor_check as S  # noqa: E402

INC = math.radians(1)


def scan_with_box(deg):
    r = [3.0] * 360
    for k in range(-8, 9):
        r[(deg + 180 + k) % 360] = 0.5
    return r


def test_lidar_directions_including_left_and_right():
    for deg, name in ((0, "AHEAD"), (90, "LEFT"), (180, "BEHIND"), (-90, "RIGHT")):
        m = S.sector_medians(scan_with_box(deg), -math.pi, INC, 0.1, 0.0)
        assert [k for k, v in m.items() if v < 1] == [name]
    m = S.sector_medians(scan_with_box(180), -math.pi, INC, 0.1, math.pi)   # LiDAR mounted backwards
    assert [k for k, v in m.items() if v < 1] == ["AHEAD"]


def test_full_turn_reads_360_both_ways():
    for sign in (1, -1):
        u = S.Unwrap()
        for i in range(37):
            a = sign * math.radians(10 * i)
            u.add(math.atan2(math.sin(a), math.cos(a)))
        assert abs(math.degrees(u.total) - sign * 360) < 1e-6


def test_gyro_integration_uses_message_time_and_counts_gaps():
    g = S.RateIntegrator()
    for i in range(101):
        g.add(i * 0.1, math.radians(36))                 # 36 deg/s for 10 s
    assert abs(math.degrees(g.total) - 360) < 1e-6 and g.gaps == 0
    g.add(10.5, math.radians(36))
    assert g.gaps == 1
