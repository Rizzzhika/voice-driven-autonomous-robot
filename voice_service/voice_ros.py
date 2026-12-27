"""Optional ROS 2 publisher on the laptop: every voice result on /voice/recognised.

Active when ROS 2 Humble is sourced in the shell that starts the voice service
(`source /opt/ros/humble/setup.bash`), and VOICE_ROS is not "0". With the laptop and
the Pi on the same network and ROS_DOMAIN_ID, the topic is visible on the robot too:

    ros2 topic echo /voice/recognised

This is for monitoring. The command that actually drives the robot goes
dashboard -> robot_gateway (on the Pi), which publishes it on /voice/command and hands
it to the task manager — that path is acknowledged and checked by the robot's rules.
"""

from __future__ import annotations

import json
import logging
import os
import threading
import time

log = logging.getLogger("voice_service")


class VoiceRosPublisher:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String

        if not rclpy.ok():
            rclpy.init(signal_handler_options=_no_signals())
        self.String = String
        self.node = Node("voice_recogniser")
        self.pub = self.node.create_publisher(String, "/voice/recognised", 10)
        self.lock = threading.Lock()

    def publish(self, res: dict):
        msg = {k: res.get(k) for k in ("status", "transcript", "intent", "destination", "confidence",
                                       "reason", "after_release_ms")}
        msg["stamp"] = time.time()
        with self.lock:
            self.pub.publish(self.String(data=json.dumps(msg)))


def _no_signals():
    from rclpy.signals import SignalHandlerOptions

    return SignalHandlerOptions.NO


def start():
    if os.environ.get("VOICE_ROS", "1") == "0" or not os.environ.get("ROS_DISTRO"):
        return None
    try:
        return VoiceRosPublisher()
    except Exception as exc:  # rclpy missing or ROS not sourced properly
        log.warning("ROS 2 publishing disabled: %s", exc)
        return None
