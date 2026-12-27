#!/usr/bin/env python3
"""One-shot health check of the running robot (run on the Pi while robot_start.sh is running).

    source ~/dashboard_robotics/robot_ws/install/setup.bash
    python3 ~/dashboard_robotics/scripts/robot_health.py

Listens for 6 s and prints: topic rates, STM32 status, safety state, the TF tree, the LiDAR's
closest returns (self-hits), and a LiDAR-direction check against the ultrasonic.
"""
import json
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
TOPICS = [("/scan", LaserScan, qos_profile_sensor_data, 5), ("/odom", Odometry, 10, 10),
          ("/imu/data_raw", Imu, qos_profile_sensor_data, 15), ("/ultrasonic/range", Range, qos_profile_sensor_data, 5),
          ("/camera/status", String, 10, 0.5), ("/map", OccupancyGrid, LATCHED, 0),
          ("/places", String, LATCHED, 0), ("/stm32/status", String, 10, 3), ("/safety/state", String, 10, 3)]


def main():
    rclpy.init()
    n = rclpy.create_node("robot_health")
    count, last = {}, {}
    for name, typ, qos, _ in TOPICS:
        count[name] = 0

        def cb(m, name=name):
            count[name] += 1
            last[name] = m
        n.create_subscription(typ, name, cb, qos)
    tf = Buffer()
    TransformListener(tf, n)
    t0 = time.time()
    while time.time() - t0 < 6:
        rclpy.spin_once(n, timeout_sec=0.05)
    dt = time.time() - t0

    ok_all = True
    print("TOPICS")
    for name, _, _, min_hz in TOPICS:
        hz = count[name] / dt
        ok = (count[name] > 0) if min_hz == 0 else hz >= min_hz
        ok_all &= ok
        print(f"  {'OK ' if ok else 'BAD'} {name:22s} {hz:5.1f} Hz" + ("" if min_hz else "  (latched)"))

    st = json.loads(last["/stm32/status"].data) if "/stm32/status" in last else {}
    sf = json.loads(last["/safety/state"].data) if "/safety/state" in last else {}
    print("STM32  ", f"connected={st.get('connected')} firmware={st.get('firmware')} flags={st.get('flags')} "
                     f"range={st.get('range_m')} m")
    cam = json.loads(last["/camera/status"].data) if "/camera/status" in last else {}
    print("CAMERA ", f"streaming={cam.get('streaming')} source={cam.get('source')} "
                     f"tag-detector fps={cam.get('detect_fps')} calibrated={cam.get('calibrated')} error={cam.get('error')}")
    if not cam.get("streaming"):
        ok_all = False
    print("SAFETY ", f"E-stop active={sf.get('active')} source={sf.get('source')} "
                     f"physical={sf.get('physical_engaged')}")
    if sf.get("active"):
        ok_all = False

    print("TF")
    for a, b in [("map", "odom"), ("odom", "base_link"), ("base_link", "laser"), ("base_link", "camera_optical_frame"),
                 ("base_link", "imu_link"), ("base_link", "ultrasonic_link")]:
        try:
            t = tf.lookup_transform(a, b, rclpy.time.Time()).transform.translation
            print(f"  OK  {a} -> {b}: ({t.x:+.3f}, {t.y:+.3f}, {t.z:+.3f})")
        except Exception:
            ok_all = False
            print(f"  BAD {a} -> {b}: missing")

    if "/map" in last:
        m = last["/map"].info
        known = sum(1 for v in last["/map"].data if v >= 0)
        print(f"MAP     {m.width} x {m.height} cells ({m.width * m.resolution:.1f} x {m.height * m.resolution:.1f} m), "
              f"{known} known cells")

    s = last.get("/scan")
    if s:
        close = [(round(math.degrees(s.angle_min + i * s.angle_increment)), round(r, 2))
                 for i, r in enumerate(s.ranges) if math.isfinite(r) and s.range_min < r < 0.25]
        print(f"LIDAR   {len(s.ranges)} beams; returns closer than 25 cm (self-hits?): {len(close)} {close[:8]}")

        def sector(deg, half=6):
            v = sorted(r for i, r in enumerate(s.ranges)
                       if math.isfinite(r) and r > s.range_min
                       and abs((math.degrees(s.angle_min + i * s.angle_increment) - deg + 180) % 360 - 180) <= half)
            return v[len(v) // 2] if v else None
        try:   # LiDAR mounting yaw: robot-ahead is at laser angle -yaw
            q = tf.lookup_transform("base_link", s.header.frame_id, rclpy.time.Time()).transform.rotation
            lyaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        except Exception:
            lyaw = 0.0
        us = last.get("/ultrasonic/range")
        if us and us.range < us.max_range - 0.05:
            want = us.range + 0.125 - 0.06          # ultrasonic is 6.5 cm ahead of the LiDAR centre
            f, b = sector(-lyaw), sector(180 - lyaw)      # robot-ahead / robot-behind
            verdict = (f"matches AHEAD: lidar_yaw {math.radians(lyaw):.2f} is right" if f and abs(f - want) < 0.12 else
                       "matches BEHIND: the LiDAR direction is wrong by 180 deg (change lidar_yaw)" if b and abs(b - want) < 0.12 else
                       "unclear: object is probably lower than the LiDAR plane; use a box 30-60 cm tall")
            print(f"        direction check (robot frame): ultrasonic says {want:.2f} m from the LiDAR; LiDAR ahead "
                  f"{f if f is None else round(f, 2)} m, behind {b if b is None else round(b, 2)} m -> {verdict}")
    print("RESULT ", "ALL OK" if ok_all else "SOMETHING NEEDS ATTENTION (see BAD lines)")
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
