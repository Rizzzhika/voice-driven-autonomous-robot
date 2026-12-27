"""Named places from AprilTags.

Loads places from a YAML file, publishes them on /places (latched JSON), and adds or
refines places when the camera sees a known tag:

    place pose = (tag position in the map) + standoff along the tag's facing direction,
                 with the robot facing the tag.

`tags:` in the YAML maps tag IDs to names. A tag that is in `tags:` but not yet in
`places:` is added after `min_sightings` consistent sightings (the "add a new place live"
demo). In mapping mode (`update_existing:=true`) existing places are refined by averaging.
Sightings that are too far away or too oblique are ignored (less accurate).

Input: /apriltag/detections (JSON from robot_vision/apriltag_detector) + TF map -> tag_<id>.
Output: /places (latched JSON) — places plus the tag-ID -> name table for the dashboard.

Semantic database interface (the YAML file is the persistent store; every change is saved
within a second, atomically, so a power cut never leaves a half-written file):
    service /places/save        std_srvs/Trigger   write the file now
    service /places/reload      std_srvs/Trigger   re-read the file (after editing it by hand)
    topic   /places/mark_here   std_msgs/String    "PLC1": store the robot's current map pose as that place
    topic   /places/delete      std_msgs/String    "PLC1": forget that place (its tag can re-add it)
Each place also records how many sightings it is based on ("samples") and when it last changed
("updated", Unix time), so stale or weakly supported places are easy to spot.

YAML format (config/places.yaml):
    tags:   {0: Home, 1: Table 1, 2: Table 2}
    places: [{name: Home, tag_id: 0, x: 0.0, y: 0.0, theta: 0.0}, ...]
"""

from __future__ import annotations

import json
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import time

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class PlaceRegistry(Node):
    def __init__(self):
        super().__init__("place_registry")
        self.file = os.path.expanduser(self.declare_parameter("places_file", "~/robot_places.yaml").value)
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.max_range = self.declare_parameter("max_detection_range_m", 2.5).value
        self.min_facing = self.declare_parameter("min_facing", 0.5).value   # 1 = seen head-on
        self.min_sightings = int(self.declare_parameter("min_sightings", 5).value)
        self.standoff = self.declare_parameter("standoff_m", 0.6).value
        self.update_existing = self.declare_parameter("update_existing", False).value
        self.add_new = self.declare_parameter("add_new", True).value

        self.tags: dict[int, str] = {}
        self.places: dict[str, dict] = {}
        self.samples: dict[str, int] = {}
        self.candidates: dict[str, list] = {}   # new tags: sightings collected before adding
        self.version = 0
        self.dirty = False
        self.load()

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, "/places", LATCHED)
        self.publish()
        self.create_timer(1.0, self.flush)  # save + publish at most once a second

        self.create_subscription(String, "/apriltag/detections", self.on_detections, 10)
        self.create_subscription(String, "/places/mark_here", self.on_mark_here, 10)
        self.create_subscription(String, "/places/delete", self.on_delete, 10)
        self.create_service(Trigger, "/places/save", self.on_save)
        self.create_service(Trigger, "/places/reload", self.on_reload)
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.get_logger().info(f"{len(self.places)} places loaded from {self.file}")

    # ------------------------------------------------------------ database interface
    def canonical(self, name: str):
        """Match a typed name to a known one regardless of case ("plc1" -> "PLC1")."""
        name = name.strip()
        for known in list(self.places) + list(self.tags.values()):
            if known.lower() == name.lower():
                return known
        return name

    def on_save(self, _req, res):
        try:
            self.save()
            res.success, res.message = True, f"{len(self.places)} places saved to {self.file}"
        except OSError as e:
            res.success, res.message = False, str(e)
        return res

    def on_reload(self, _req, res):
        self.places.clear()
        self.samples.clear()
        self.candidates.clear()
        self.load()
        self.publish()
        res.success, res.message = True, f"{len(self.places)} places loaded from {self.file}"
        return res

    def on_mark_here(self, msg: String):
        name = self.canonical(msg.data)
        if not name:
            return
        try:
            tf = self.tf.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"mark_here '{name}': robot pose unknown ({e})")
            return
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        tag_id = next((k for k, v in self.tags.items() if v == name), None)
        self.places[name] = {"name": name, "tag_id": tag_id, "x": tf.transform.translation.x,
                             "y": tf.transform.translation.y, "theta": yaw, "samples": 10,
                             "updated": round(time.time())}
        self.samples[name] = 10
        self.dirty = True
        self.get_logger().info(f"place '{name}' set to the robot's pose "
                               f"({tf.transform.translation.x:.2f}, {tf.transform.translation.y:.2f})")

    def on_delete(self, msg: String):
        name = self.canonical(msg.data)
        if self.places.pop(name, None) is not None:
            self.samples.pop(name, None)
            self.dirty = True
            self.get_logger().info(f"place '{name}' deleted")

    def load(self):
        if not os.path.exists(self.file):
            self.get_logger().warn(f"{self.file} not found; starting with no places")
            return
        with open(self.file) as f:
            data = yaml.safe_load(f) or {}
        self.tags = {int(k): str(v) for k, v in (data.get("tags") or {}).items()}
        for p in data.get("places") or []:
            self.places[p["name"]] = {"name": p["name"], "tag_id": p.get("tag_id"),
                                      "x": float(p["x"]), "y": float(p["y"]), "theta": float(p.get("theta", 0.0)),
                                      "samples": int(p.get("samples", 10)), "updated": p.get("updated")}
            self.samples[p["name"]] = max(10, int(p.get("samples", 10)))  # trust saved positions

    def save(self):
        data = {"tags": self.tags, "places": list(self.places.values())}
        tmp = self.file + ".tmp"
        with open(tmp, "w") as f:
            yaml.safe_dump(data, f, sort_keys=False)
        os.replace(tmp, self.file)

    def publish(self):
        self.version += 1
        self.pub.publish(String(data=json.dumps({
            "version": self.version,
            "places": list(self.places.values()),
            "tags": {str(k): v for k, v in self.tags.items()},
        })))

    def flush(self):
        if self.dirty:
            self.dirty = False
            self.save()
            self.publish()

    def on_detections(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        for det in data.get("tags", []):
            name = self.tags.get(int(det["id"]))
            if name is None:
                continue
            if det.get("distance", 99) > self.max_range or det.get("facing", 0) < self.min_facing:
                continue
            known = name in self.places
            if (known and not self.update_existing) or (not known and not self.add_new):
                continue
            pose = self.place_from_tag(det["frame"])
            if pose is None:
                continue
            x, y, theta = pose
            if known:
                p, n = self.places[name], self.samples[name]
                w = 1.0 / (n + 1)
                p["x"] += (x - p["x"]) * w
                p["y"] += (y - p["y"]) * w
                p["theta"] += math.atan2(math.sin(theta - p["theta"]), math.cos(theta - p["theta"])) * w
                self.samples[name] = min(n + 1, 50)
                p["samples"], p["updated"] = self.samples[name], round(time.time())
                self.dirty = True
                continue
            seen = self.candidates.setdefault(name, [])
            seen.append((x, y, theta))
            if len(seen) < self.min_sightings:
                continue
            xs, ys = [s[0] for s in seen], [s[1] for s in seen]
            if max(xs) - min(xs) > 0.3 or max(ys) - min(ys) > 0.3:
                self.candidates[name] = seen[-2:]  # inconsistent; keep collecting
                continue
            th = math.atan2(sum(math.sin(s[2]) for s in seen), sum(math.cos(s[2]) for s in seen))
            self.places[name] = {"name": name, "tag_id": int(det["id"]),
                                 "x": sum(xs) / len(xs), "y": sum(ys) / len(ys), "theta": th,
                                 "samples": len(seen), "updated": round(time.time())}
            self.samples[name] = len(seen)
            del self.candidates[name]
            self.dirty = True
            self.get_logger().info(f"new place '{name}' from tag {det['id']} at "
                                   f"({self.places[name]['x']:.2f}, {self.places[name]['y']:.2f})")

    def place_from_tag(self, frame: str):
        """Goal pose standoff_m in front of the tag, facing it, in the map frame."""
        try:
            tf = self.tf.lookup_transform(self.map_frame, frame, rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        # Tag z-axis points out of the tag, towards the camera that sees it.
        nx = 2 * (q.x * q.z + q.w * q.y)
        ny = 2 * (q.y * q.z - q.w * q.x)
        norm = math.hypot(nx, ny)
        if norm < 0.3:
            return None  # tag lying flat; can't tell which way it faces
        nx, ny = nx / norm, ny / norm
        return t.x + self.standoff * nx, t.y + self.standoff * ny, math.atan2(-ny, -nx)


def main():
    rclpy.init()
    node = PlaceRegistry()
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
