"""Mock hardware: stands in for stm32_bridge + RPLIDAR + Pi camera AprilTags when no robot is attached.

    ros2 run robot_mock mock_base
    ros2 launch robot_bringup robot.launch.py hardware:=mock        # the usual way

Same interface as the real drivers, so everything above it (safety_supervisor, Nav2, slam_toolbox,
place_registry, task_manager, robot_gateway) runs unchanged:

  sub  /cmd_vel                 geometry_msgs/Twist   (from safety_supervisor) -> simulated motion
  sub  /safety/motor_enable     std_msgs/Bool (latched) false = motors off
  pub  /odom                    nav_msgs/Odometry     odom -> base_link, 20 Hz (+ the TF)
  pub  /scan                    sensor_msgs/LaserScan frame "laser", 360 beams, 10 Hz  (publish_scan)
  pub  /ultrasonic/range        sensor_msgs/Range     frame "ultrasonic_link", 10 Hz
  pub  /safety/controller_ok    std_msgs/Bool         true (the "STM32" is always connected)
  pub  /safety/physical_estop   std_msgs/Bool         false (or true after /mock/press_estop)
  pub  /safety/stm32_latched    std_msgs/Bool
  pub  /apriltag/detections     std_msgs/String       JSON, same format as robot_vision/apriltag_detector
  TF   odom -> tag_<id>                               for every tag the simulated camera sees
  sub  /mock/press_estop        std_msgs/Bool         simulate pressing (true) / releasing (false) the red button

The simulated odometry is perfect (odom == world), so tag positions and mapping results are exact.
The fixed sensor frames (base_link -> laser, camera_link, ...) come from robot_description, as on the
real robot.
"""

from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from robot_mock.world import WORLDS, tag_quat

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class MockBase(Node):
    def __init__(self):
        super().__init__("mock_base")
        p = self.declare_parameter
        self.world = WORLDS.get(p("world", "default").value, WORLDS["default"])()
        self.publish_scan = p("publish_scan", True).value
        self.lidar_x = float(p("lidar_x", 0.0).value)
        self.lidar_yaw = float(p("lidar_yaw", 0.0).value)
        self.us_x = float(p("us_x", 0.09).value)
        self.cam_x = float(p("cam_x", 0.10).value)
        self.cam_hfov = math.radians(float(p("camera_hfov_deg", 53.5).value))
        self.tag_range = float(p("tag_max_range_m", 1.5).value)
        self.max_v = float(p("max_linear", 0.35).value)
        self.max_w = float(p("max_angular", 2.5).value)
        self.accel = float(p("max_accel", 1.0).value)        # m/s^2 and (x3) rad/s^2
        self.cmd_timeout = float(p("cmd_timeout_s", 0.5).value)
        self.x, self.y, self.yaw = (float(p(n, 0.0).value) for n in ("start_x", "start_y", "start_yaw"))
        p("places_file", "")        # accepted for launch-file symmetry; tags come from the world

        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.enabled = True
        self.estop_pressed = False
        self.estop_latched = False

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data) if self.publish_scan else None
        self.range_pub = self.create_publisher(Range, "/ultrasonic/range", qos_profile_sensor_data)
        self.ok_pub = self.create_publisher(Bool, "/safety/controller_ok", 10)
        self.phys_pub = self.create_publisher(Bool, "/safety/physical_estop", 10)
        self.latched_pub = self.create_publisher(Bool, "/safety/stm32_latched", 10)
        self.det_pub = self.create_publisher(String, "/apriltag/detections", 10)
        self.tf = TransformBroadcaster(self)

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "/safety/motor_enable", self.on_enable, LATCHED)
        self.create_subscription(Bool, "/mock/press_estop", self.on_press, 10)

        self.last_t = time.monotonic()
        self.create_timer(0.05, self.step)          # 20 Hz motion + odometry
        self.create_timer(0.1, self.sensors)        # 10 Hz scan, ultrasonic, tags, safety
        self.get_logger().info(f"mock robot started at ({self.x:.2f}, {self.y:.2f}); "
                               f"{len(self.world.tags)} AprilTags in the world")

    # ---------------------------------------------------------------- inputs
    def on_cmd(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_t = time.monotonic()

    def on_enable(self, msg: Bool):
        self.enabled = bool(msg.data)
        if self.enabled and not self.estop_pressed:
            self.estop_latched = False       # the real STM32 clears its latch on the reset handshake

    def on_press(self, msg: Bool):
        self.estop_pressed = bool(msg.data)
        if self.estop_pressed:
            self.estop_latched = True

    # ---------------------------------------------------------------- motion
    def step(self):
        now = time.monotonic()
        dt, self.last_t = min(now - self.last_t, 0.2), now
        tv, tw = self.cmd
        if (now - self.cmd_t > self.cmd_timeout or not self.enabled or self.estop_latched):
            tv = tw = 0.0
        tv = max(-self.max_v, min(self.max_v, tv))
        tw = max(-self.max_w, min(self.max_w, tw))
        self.v += max(-self.accel * dt, min(self.accel * dt, tv - self.v))
        self.w += max(-3 * self.accel * dt, min(3 * self.accel * dt, tw - self.w))

        nx = self.x + self.v * math.cos(self.yaw) * dt
        ny = self.y + self.v * math.sin(self.yaw) * dt
        # bump into walls/boxes like the real robot would (stop, don't pass through)
        heading = self.yaw if self.v >= 0 else self.yaw + math.pi
        ahead = self.world.cast(self.x, self.y, np.array([heading]), 1.0)[0]
        if ahead > 0.13 + abs(self.v) * dt:
            self.x, self.y = nx, ny
        else:
            self.v = 0.0
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))

        stamp = self.get_clock().now().to_msg()
        q = yaw_quat(self.yaw)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", "base_link"
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w) = q
        self.tf.sendTransform(t)

        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
         o.pose.pose.orientation.z, o.pose.pose.orientation.w) = q
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        for i in (0, 7, 35):
            o.pose.covariance[i] = 1e-4
            o.twist.covariance[i] = 1e-4
        for i in (14, 21, 28):
            o.pose.covariance[i] = o.twist.covariance[i] = 1e6
        self.odom_pub.publish(o)

    # ---------------------------------------------------------------- sensors
    def sensors(self):
        stamp = self.get_clock().now().to_msg()
        c, s = math.cos(self.yaw), math.sin(self.yaw)

        if self.scan_pub is not None:
            lx, ly = self.x + self.lidar_x * c, self.y + self.lidar_x * s
            n = 360
            rel = np.linspace(-math.pi, math.pi, n, endpoint=False)
            r = self.world.cast(lx, ly, rel + self.yaw + self.lidar_yaw, 12.0)
            r = r + np.random.normal(0.0, 0.01, n)          # ~1 cm noise like the A2
            m = LaserScan()
            m.header.stamp, m.header.frame_id = stamp, "laser"
            m.angle_min, m.angle_max, m.angle_increment = -math.pi, math.pi - 2 * math.pi / n, 2 * math.pi / n
            m.scan_time, m.time_increment = 0.1, 0.1 / n
            m.range_min, m.range_max = 0.15, 12.0
            m.ranges = [float(v) if math.isfinite(v) else float("inf") for v in r]
            self.scan_pub.publish(m)

        ux, uy = self.x + self.us_x * c, self.y + self.us_x * s
        cone = self.world.cast(ux, uy, self.yaw + np.radians([-7.5, -3.5, 0.0, 3.5, 7.5]), 4.0).min()
        rg = Range()
        rg.header.stamp, rg.header.frame_id = stamp, "ultrasonic_link"
        rg.radiation_type, rg.field_of_view = Range.ULTRASOUND, math.radians(15)
        rg.min_range, rg.max_range = 0.02, 4.0
        rg.range = float(cone) if math.isfinite(cone) else rg.max_range   # same convention as stm32_bridge
        self.range_pub.publish(rg)

        self.ok_pub.publish(Bool(data=True))
        self.phys_pub.publish(Bool(data=self.estop_pressed))
        self.latched_pub.publish(Bool(data=self.estop_latched))

        cx, cy = self.x + self.cam_x * c, self.y + self.cam_x * s
        tags = []
        for tag, dist, bearing, facing in self.world.visible_tags(cx, cy, self.yaw, self.cam_hfov, self.tag_range):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", f"tag_{tag.id}"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = tag.x, tag.y, 0.2
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = tag_quat(tag.nx, tag.ny)
            self.tf.sendTransform(t)
            u = 320 - 320 * math.tan(bearing) / math.tan(self.cam_hfov / 2)    # pixel column, 640 px image
            tags.append({"id": tag.id, "frame": f"tag_{tag.id}", "center": [round(u, 1), 240.0],
                         "corners": [], "distance": round(dist, 3),
                         "position": [round(dist * math.sin(-bearing), 3), 0.0, round(dist * math.cos(bearing), 3)],
                         "facing": round(facing, 3)})
        self.det_pub.publish(String(data=json.dumps({
            "stamp": time.time(), "frame_id": "camera_optical_frame", "width": 640, "height": 480,
            "family": "36h11", "processing_ms": 0.0, "tags": tags, "mock": True})))


def main():
    rclpy.init()
    node = MockBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
