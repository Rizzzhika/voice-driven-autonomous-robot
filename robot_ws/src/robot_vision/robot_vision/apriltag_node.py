"""apriltag_detector — finds AprilTags in the camera frames and measures where they are.

Uses OpenCV's built-in AprilTag dictionaries (cv2.aruco), so on the Pi it only needs
the stock Ubuntu `python3-opencv` package — no extra ROS packages.

For every tag seen:
  * corner refinement tuned for AprilTags, then the tag's 3-D pose with solvePnP
    (IPPE_SQUARE) using the camera calibration and the printed tag size
  * TF  camera_optical_frame -> tag_<id>   (z axis points out of the tag, toward the camera)
  * JSON on /apriltag/detections (pixel corners, distance) for the place registry
    and for drawing boxes on the dashboard video

Subscribes  /camera/image_raw (mono8 or bgr8), /camera/camera_info
Publishes   /apriltag/detections  std_msgs/String JSON, TF
"""

from __future__ import annotations

import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from robot_vision.tags import FAMILIES, TagDetector, corner_object_points, measure, rot_to_quat

class AprilTagNode(Node):
    def __init__(self):
        super().__init__("apriltag_detector")
        p = self.declare_parameter
        self.family = p("family", "36h11").value
        self.tag_size = float(p("tag_size", 0.15).value)      # black square edge, metres — MEASURE
        self.frame_prefix = p("tag_frame_prefix", "tag_").value
        self.max_rate = float(p("max_rate_hz", 10.0).value)
        if self.family not in FAMILIES:
            raise ValueError(f"family must be one of {list(FAMILIES)}")

        self.detector = TagDetector(self.family, p("quad_decimate", 1.0).value)
        self.obj_pts = corner_object_points(self.tag_size)
        self.K = None
        self.D = None
        self.last_t = 0.0
        self.busy_ms = 0.0

        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(String, "/apriltag/detections", 10)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f"AprilTag detector: tag{self.family}, size {self.tag_size} m, OpenCV {cv2.__version__}")

    def on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

    def on_image(self, msg: Image):
        now = time.monotonic()
        if now - self.last_t < 1.0 / self.max_rate * 0.9:
            return
        self.last_t = now
        img = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding == "mono8":
            gray = img.reshape(msg.height, msg.step)[:, : msg.width]
        elif msg.encoding in ("bgr8", "rgb8"):
            color = img.reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY if msg.encoding == "bgr8" else cv2.COLOR_RGB2GRAY)
        else:
            self.get_logger().error(f"unsupported encoding {msg.encoding}", throttle_duration_sec=5)
            return

        corners, ids = self.detector.detect(gray)
        tags = []
        if ids is not None and self.K is not None:
            for c, tag_id in zip(corners, ids.flatten()):
                tags.append(self.process(int(tag_id), c.reshape(4, 2), msg))
        self.busy_ms = (time.monotonic() - now) * 1000

        out = {
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "frame_id": msg.header.frame_id, "width": msg.width, "height": msg.height,
            "family": self.family, "processing_ms": round(self.busy_ms, 1),
            "tags": [t for t in tags if t],
        }
        self.pub.publish(String(data=json.dumps(out)))

    def process(self, tag_id: int, px: np.ndarray, msg: Image):
        pose = measure(px, self.obj_pts, self.K, self.D)
        if pose is None:
            return None
        tvec, R = pose
        qx, qy, qz, qw = rot_to_quat(R)

        t = TransformStamped()
        t.header = msg.header
        t.child_frame_id = f"{self.frame_prefix}{tag_id}"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, tvec)
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)

        # how squarely the camera sees the tag (1 = head-on); oblique views are less accurate
        facing = float(abs(R[2, 2]))
        return {
            "id": tag_id,
            "frame": t.child_frame_id,
            "corners": [[round(float(x), 1), round(float(y), 1)] for x, y in px],
            "center": [round(float(px[:, 0].mean()), 1), round(float(px[:, 1].mean()), 1)],
            "distance": round(float(np.linalg.norm(tvec)), 3),
            "position": [round(float(v), 3) for v in tvec],
            "facing": round(facing, 3),
        }


def main():
    rclpy.init()
    node = AprilTagNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # second Ctrl+C during shutdown
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
