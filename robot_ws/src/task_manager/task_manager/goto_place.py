"""Send the robot to a named place from a terminal (no dashboard, no voice needed).

    ros2 run task_manager goto_place --list            # known places and their poses
    ros2 run task_manager goto_place PLC1              # navigate there
    ros2 run task_manager goto_place station3 --inspect
    ros2 run task_manager goto_place --home            # return to Home
    ros2 run task_manager goto_place --patrol          # visit every place
    ros2 run task_manager goto_place --cancel

It sends exactly what the dashboard and the voice pipeline send: a JSON command on
/task_manager/command. task_manager checks it against /places, then drives with the Nav2
NavigateToPose action (or nav_lite), with safety_supervisor in the loop. This tool prints the
result and then follows /task_manager/state until the task ends (Ctrl+C stops watching, not the robot).
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class GotoPlace(Node):
    def __init__(self):
        super().__init__("goto_place_cli")
        self.places = None
        self.tags = []
        self.result = None
        self.state = None
        self.pub = self.create_publisher(String, "/task_manager/command", 10)
        self.create_subscription(String, "/places", self.on_places, LATCHED)
        self.create_subscription(String, "/task_manager/command_result", self.on_result, 10)
        self.create_subscription(String, "/task_manager/state", self.on_state, 10)

    def on_places(self, msg):
        data = json.loads(msg.data)
        self.places = data.get("places", [])
        self.tags = [str(v) for v in (data.get("tags") or {}).values()]

    def on_result(self, msg):
        self.result = json.loads(msg.data)

    def on_state(self, msg):
        self.state = json.loads(msg.data)

    def spin_until(self, cond, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end and not cond():
            rclpy.spin_once(self, timeout_sec=0.1)
        return cond()


def main(argv=None):
    ap = argparse.ArgumentParser(description="Send the robot to a named place")
    ap.add_argument("place", nargs="?", help="place name, e.g. PLC1, station3, cobot (case does not matter)")
    ap.add_argument("--inspect", action="store_true", help="inspect at the place instead of just going there")
    ap.add_argument("--home", action="store_true", help="return to Home")
    ap.add_argument("--patrol", action="store_true", help="visit every known place")
    ap.add_argument("--cancel", action="store_true", help="cancel the current task")
    ap.add_argument("--list", action="store_true", help="list the known places")
    ap.add_argument("--no-wait", action="store_true", help="send and exit, don't follow the task")
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])

    rclpy.init()
    node = GotoPlace()
    try:
        if not node.spin_until(lambda: node.places is not None, 5.0):
            sys.exit("No /places message: is the robot running (robot.launch.py / dashboard.launch.py)?")
        if a.list:
            for p in node.places:
                print(f"  {p['name']:10s} tag {str(p.get('tag_id')):>4}   x {p['x']:6.2f}  y {p['y']:6.2f}  "
                      f"theta {p.get('theta', 0):5.2f}")
            return
        rid = uuid.uuid4().hex[:8]
        if a.cancel:
            cmd = {"type": "cancel", "request_id": rid}
        elif a.home:
            cmd = {"type": "command", "request_id": rid, "intent": "RETURN", "destination": None}
        elif a.patrol:
            cmd = {"type": "command", "request_id": rid, "intent": "PATROL", "destination": None}
        elif a.place:
            name = next((p["name"] for p in node.places if p["name"].lower() == a.place.lower()), None)
            tagged = next((t for t in node.tags if t.lower() == a.place.lower()), None)
            if name is None and tagged:
                sys.exit(f"{tagged} has a tag but isn't mapped yet: drive past its tag in mapping mode, or stand "
                         f"the robot there and run: ros2 topic pub --once /places/mark_here "
                         f"std_msgs/msg/String \"{{data: {tagged}}}\"")
            if name is None:
                known = ", ".join(p["name"] for p in node.places) or "none yet (map the tags first)"
                sys.exit(f"Unknown place '{a.place}'. Known places: {known}")
            cmd = {"type": "command", "request_id": rid, "intent": "INSPECT" if a.inspect else "NAVIGATE",
                   "destination": name, "transcript": f"goto_place {name}"}
        else:
            ap.print_help()
            return
        node.pub.publish(String(data=json.dumps(cmd)))
        if not node.spin_until(lambda: node.result and node.result.get("request_id") == rid, 5.0):
            sys.exit("No reply from task_manager within 5 s.")
        if not node.result.get("ok"):
            sys.exit(f"Refused: {node.result.get('reason')}")
        print("Accepted.")
        if a.no_wait or a.cancel:
            return
        last, busy = None, False
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            st = node.state or {}
            state = st.get("robot_state")
            line = f"{state}: {st.get('activity', '')}"
            if line != last:
                print("  " + line)
                last = line
            busy = busy or state in ("EXECUTING", "WAITING", "CANCELLING")
            if busy and state in ("IDLE", "TASK_FAILED", "ESTOPPED"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
