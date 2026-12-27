"""Dashboard stack for the Raspberry Pi 4 (ROS 2 Humble).

    ros2 launch robot_bringup dashboard.launch.py                     # navigation, Pi camera (OV5647)
    ros2 launch robot_bringup dashboard.launch.py mode:=mapping       # while building the map
    ros2 launch robot_bringup dashboard.launch.py picam_backend:=legacy   # force the legacy Pi camera driver
    ros2 launch robot_bringup dashboard.launch.py camera:=usb         # USB webcam instead
    ros2 launch robot_bringup dashboard.launch.py camera:=test        # no camera: moving test pattern
    ros2 launch robot_bringup dashboard.launch.py encoder:=x264enc    # software H.264 (no hardware encoder)

Starts
    MediaMTX            RTSP in, WebRTC out (http://<pi>:8889/cam/whep)
    camera              ONE capture: H.264 -> MediaMTX, 10 fps frames -> /camera/image_raw
    apriltag_detector   tags -> TF + /apriltag/detections
    camera mount TF     base_link -> camera_link -> camera_optical_frame (launch args below)
    place_registry, task_manager, safety_supervisor, robot_gateway

NOT started here (use your existing bringup): the STM32 bridge, LiDAR driver, SLAM
(slam_toolbox) or localization (AMCL + map_server), and Nav2. Nav2's velocity output
must be remapped to /cmd_vel_unsafe so the Safety Supervisor can gate it (see SETUP.md).

Camera mount: measure where the camera sits relative to base_link (the robot's centre
on the floor, x forward, z up) and pass cam_x/cam_y/cam_z (metres) and cam_pitch
(radians, positive = tilted down). Tag positions on the map depend on it.
"""

import os
import shutil

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERA_SOURCES = {"picam": "picam", "usb": "v4l2", "test": "test"}


def sync_places_file(package_file: str, live_file: str):
    """First run: copy the package's places.yaml to the live file. Later runs: keep the live file's
    recorded positions, but take the tag-ID -> name table from the package (so printing a new tag
    sheet and editing config/places.yaml is enough), and fix each place's tag_id to match."""
    if not os.path.exists(live_file):
        shutil.copy(package_file, live_file)
        return
    with open(package_file) as f:
        pkg = yaml.safe_load(f) or {}
    with open(live_file) as f:
        live = yaml.safe_load(f) or {}
    tags = {int(k): str(v) for k, v in (pkg.get("tags") or {}).items()}
    if {int(k): str(v) for k, v in (live.get("tags") or {}).items()} == tags:
        return
    by_name = {v.lower(): k for k, v in tags.items()}
    for place in live.get("places") or []:
        place["tag_id"] = by_name.get(str(place.get("name", "")).lower(), place.get("tag_id"))
    live["tags"] = tags
    shutil.copy(live_file, live_file + ".bak")
    with open(live_file, "w") as f:
        yaml.safe_dump(live, f, sort_keys=False)


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    share = get_package_share_directory("robot_bringup")
    cfg = os.path.join(share, "config")
    params = os.path.join(cfg, "dashboard.yaml")
    mode = arg("mode")
    places_file = os.path.expanduser(arg("places_file"))
    sync_places_file(os.path.join(cfg, "places.yaml"), places_file)

    actions = []

    # 1. MediaMTX first, so the camera's RTSP output has somewhere to go.
    mediamtx = shutil.which("mediamtx") or os.path.expanduser("~/mediamtx/mediamtx")
    if os.path.exists(mediamtx):
        actions.append(ExecuteProcess(cmd=[mediamtx, os.path.join(cfg, "mediamtx.yml")], output="screen",
                                      name="mediamtx"))
    else:
        actions.append(LogInfo(msg="MediaMTX not found (run scripts/setup_pi.sh): no live video on the dashboard"))

    # 2. Camera + AprilTags (started 2 s later so MediaMTX is listening).
    vision = [
        Node(package="robot_vision", executable="camera_node", name="camera",
             parameters=[params, {"source": CAMERA_SOURCES[arg("camera")], "device": arg("device"),
                                  "encoder": arg("encoder"), "picam_backend": arg("picam_backend")}]),
    ]
    if arg("apriltag") == "true":     # robot.launch.py hardware:=mock sets false: robot_mock simulates the tags
        vision.append(Node(package="robot_vision", executable="apriltag_detector", name="apriltag_detector",
                           parameters=[params, {"tag_size": float(arg("tag_size"))}]))
    actions.append(TimerAction(period=2.0, actions=vision))

    # 3. Where the camera is mounted on the robot (robot.launch.py sets publish_static_tf:=false
    #    because robot_description's URDF publishes these frames).
    if arg("publish_static_tf") == "true":
      actions += [
        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_mount_tf",
             arguments=["--x", arg("cam_x"), "--y", arg("cam_y"), "--z", arg("cam_z"),
                        "--roll", "0", "--pitch", arg("cam_pitch"), "--yaw", "0",
                        "--frame-id", "base_link", "--child-frame-id", "camera_link"]),
        # optical frame convention: z forward, x right, y down
        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_optical_tf",
             arguments=["--roll", "-1.5707963", "--pitch", "0", "--yaw", "-1.5707963",
                        "--frame-id", "camera_link", "--child-frame-id", "camera_optical_frame"]),
      ]

    # 4. Places, tasks, safety, dashboard bridge.
    actions += [
        Node(package="task_manager", executable="place_registry", name="place_registry",
             parameters=[params, {"places_file": places_file, "update_existing": mode == "mapping"}]),
        Node(package="task_manager", executable="task_manager", name="task_manager", parameters=[params]),
        Node(package="safety_supervisor", executable="safety_supervisor", name="safety_supervisor",
             parameters=[params, {"require_stm32_ack": arg("require_stm32_ack") == "true"}]),
        Node(package="robot_gateway", executable="gateway", name="robot_gateway",
             parameters=[params, {"mode": mode}]),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="navigation", choices=["navigation", "mapping"]),
        DeclareLaunchArgument("camera", default_value="picam", choices=list(CAMERA_SOURCES)),
        DeclareLaunchArgument("picam_backend", default_value="auto", choices=["auto", "libcamera", "legacy"],
                              description="auto: libcamera if installed, else the legacy driver"),
        DeclareLaunchArgument("device", default_value="/dev/video0",
                              description="V4L2 device (legacy Pi camera driver or USB camera)"),
        DeclareLaunchArgument("encoder", default_value="v4l2h264enc", choices=["v4l2h264enc", "x264enc"]),
        DeclareLaunchArgument("tag_size", default_value="0.04",
                              description="printed tag black-square edge, m (apriltag_landmarks_printable.pdf: 40 mm)"),
        DeclareLaunchArgument("apriltag", default_value="true", choices=["true", "false"],
                              description="run the camera AprilTag detector"),
        DeclareLaunchArgument("publish_static_tf", default_value="true", choices=["true", "false"],
                              description="false when robot_description (URDF) publishes the camera frames"),
        DeclareLaunchArgument("cam_x", default_value="0.06"),
        DeclareLaunchArgument("cam_y", default_value="-0.07"),
        DeclareLaunchArgument("cam_z", default_value="0.114"),
        DeclareLaunchArgument("cam_pitch", default_value="-0.10"),
        DeclareLaunchArgument("places_file", default_value="~/robot_places.yaml"),
        DeclareLaunchArgument("require_stm32_ack", default_value="false", choices=["true", "false"],
                              description="true when stm32_bridge runs (robot.launch.py sets it)"),
        OpaqueFunction(function=setup),
    ])
