#!/usr/bin/env python3
"""Live sensor checks. Run in YOUR OWN terminal so you see the numbers change. READ-ONLY: this
never publishes anything, so it cannot move the robot. Ctrl+C stops it.

    python3 sensor_check.py lidar    # box test: distance ahead / left / behind / right
    python3 sensor_check.py imu      # turn the robot one full 360 by hand, back to a tape mark
    python3 sensor_check.py wheels   # turn each wheel by hand: about 40 counts per turn

Needs the robot software running: bash robot_start.sh mapping nav:=none
"""
import json
import math
import sys
import time


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def sector_medians(ranges, angle_min, angle_inc, range_min, laser_yaw, half_deg=6.0):
    """Median distance in four directions of the ROBOT frame (+90 deg = left)."""
    out = {}
    for name, deg in (("AHEAD", 0), ("LEFT", 90), ("BEHIND", 180), ("RIGHT", -90)):
        v = []
        for i, r in enumerate(ranges):
            if not (math.isfinite(r) and r > range_min):
                continue
            a = math.degrees(angle_min + i * angle_inc + laser_yaw)
            if abs((a - deg + 180) % 360 - 180) <= half_deg:
                v.append(r)
        out[name] = sorted(v)[len(v) // 2] if v else None
    return out


class Unwrap:
    """Adds up heading changes, so a full turn reads 360 and not 0."""

    def __init__(self):
        self.last, self.total = None, 0.0

    def add(self, yaw):
        if self.last is not None:
            self.total += math.atan2(math.sin(yaw - self.last), math.cos(yaw - self.last))
        self.last = yaw
        return self.total


class RateIntegrator:
    """Integrates a turn rate using the messages' OWN timestamps; counts gaps."""

    def __init__(self, gap_s=0.2):
        self.t, self.w, self.total, self.n, self.gaps, self.gap_s = None, 0.0, 0.0, 0, 0, gap_s

    def add(self, t, w):
        if self.t is not None and t > self.t:
            if t - self.t > self.gap_s:
                self.gaps += 1
            self.total += 0.5 * (w + self.w) * (t - self.t)
        self.t, self.w = t, w
        self.n += 1


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    if mode not in ("lidar", "imu", "wheels"):
        sys.exit(__doc__)
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    n = rclpy.create_node("sensor_check")
    d = {}
    if mode == "lidar":
        tf = Buffer()
        listener = TransformListener(tf, n)  # noqa: F841  (keeps the TF subscription alive)
        n.create_subscription(LaserScan, "/scan", lambda m: d.update(scan=m, at=time.monotonic()),
                              qos_profile_sensor_data)

        def ready():
            return "scan" in d and tf.can_transform("base_link", d["scan"].header.frame_id, rclpy.time.Time())
    elif mode == "imu":
        gyro, odo = RateIntegrator(), Unwrap()

        def on_imu(m):
            gyro.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z)
            d.update(imu=True, at=time.monotonic())

        def on_odom(m):
            odo.add(yaw_of(m.pose.pose.orientation))
            d["odom"] = True
        n.create_subscription(Imu, "/imu/data_raw", on_imu, qos_profile_sensor_data)
        n.create_subscription(Odometry, "/odom", on_odom, 10)

        def ready():
            return "imu" in d and "odom" in d
    else:
        n.create_subscription(String, "/stm32/status",
                              lambda m: d.update(st=json.loads(m.data), at=time.monotonic()), 10)

        def ready():
            return bool(d.get("st", {}).get("ticks"))

    print("Connecting to the sensors (up to 30 s; keep the robot STILL) ...", flush=True)
    t0 = time.monotonic()
    while not ready():
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.monotonic() - t0 > 30:
            sys.exit("No data after 30 s. Is the robot running? For imu: it must stand still to calibrate first.")
    if mode == "imu":
        gyro.total = odo.total = 0.0
        gyro.n = gyro.gaps = 0
    t_start = time.monotonic()
    zero = list(d["st"]["ticks"]) if mode == "wheels" else None
    print("\n*** READY, go now. Ctrl+C when finished. ***\n", flush=True)
    shown = 0.0
    try:
        while True:
            rclpy.spin_once(n, timeout_sec=0.05)
            now = time.monotonic()
            if now - shown < 0.4:
                continue
            shown = now
            stale = "   !! NO NEW DATA !!" if now - d["at"] > 1.5 else ""
            if mode == "lidar":
                s = d["scan"]
                q = tf.lookup_transform("base_link", s.header.frame_id, rclpy.time.Time()).transform.rotation
                m = sector_medians(s.ranges, s.angle_min, s.angle_increment, s.range_min, yaw_of(q))
                line = "   ".join(f"{k} {v:5.2f} m" if v is not None else f"{k}   --   " for k, v in m.items())
                line += f"   (lidar_yaw {math.degrees(yaw_of(q)):+.0f})"
            elif mode == "imu":
                line = (f"IMU {math.degrees(gyro.total):+7.1f} deg   odometry {math.degrees(odo.total):+7.1f} deg"
                        f"   ({gyro.n / max(now - t_start, 0.1):4.1f} msg/s, gaps {gyro.gaps})")
            else:
                t = d["st"]["ticks"]
                line = f"LEFT {t[0] - zero[0]:+5d} counts   RIGHT {t[1] - zero[1]:+5d} counts"
            print("\r" + (line + stale).ljust(110), end="", flush=True)
    except KeyboardInterrupt:
        print("\nFinal:", line)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
