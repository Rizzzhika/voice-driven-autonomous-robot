"""Mapping / localization + Nav2 for the LiDAR robot (ROS 2 Humble).

    ros2 launch robot_bringup nav2.launch.py mode:=mapping                 # build a map with slam_toolbox
    ros2 launch robot_bringup nav2.launch.py mode:=navigation map:=~/maps/map.yaml   # AMCL on a saved map

robot.launch.py includes this when nav:=nav2 (the default once the LiDAR is fitted), so you
normally don't start it yourself. Needs /scan (lidar.launch.py) and odom -> base_link (stm32_bridge).

    mapping     slam_toolbox publishes /map and map -> odom while you drive around.
                Nav2 also runs, so you can send goals into explored space while mapping.
                Save with scripts/save_map.sh.
    navigation  map_server loads the saved map, AMCL publishes map -> odom.
                Start the robot where you started mapping (or set "2D Pose Estimate" in RViz).

Nav2's velocity output goes to /cmd_vel_unsafe, so the Safety Supervisor still gates it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV_NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator", "velocity_smoother"]


def missing(pkgs):
    out = []
    for p in pkgs:
        try:
            get_package_share_directory(p)
        except Exception:
            out.append(p)
    return out


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    share = get_package_share_directory("robot_bringup")
    nav_yaml = os.path.join(share, "config", "nav2.yaml")
    slam_yaml = os.path.join(share, "config", "slam.yaml")
    mode = arg("mode")
    map_file = os.path.expanduser(arg("map"))

    need = ["nav2_controller", "nav2_planner", "nav2_behaviors", "nav2_bt_navigator", "nav2_velocity_smoother",
            "nav2_lifecycle_manager", "nav2_regulated_pure_pursuit_controller", "nav2_navfn_planner"]
    need += ["slam_toolbox"] if mode == "mapping" or not os.path.exists(map_file) else ["nav2_map_server", "nav2_amcl"]
    gone = missing(need)
    if gone:
        return [LogInfo(msg="Nav2/SLAM packages missing: " + ", ".join(gone) +
                        ". Install: sudo apt install ros-humble-navigation2 ros-humble-slam-toolbox")]

    actions = []
    if mode == "navigation" and not os.path.exists(map_file):
        actions.append(LogInfo(msg=f"No saved map at {map_file}: starting in MAPPING mode instead. "
                                   "Drive around, then run scripts/save_map.sh."))
        mode = "mapping"

    if mode == "mapping":
        actions.append(Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                            output="screen", parameters=[slam_yaml]))
    else:
        actions += [
            Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                 parameters=[nav_yaml, {"yaml_filename": map_file}]),
            Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen", parameters=[nav_yaml]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_localization", output="screen",
                 parameters=[{"autostart": True, "bond_timeout": 10.0, "node_names": ["map_server", "amcl"]}]),
        ]

    actions += [
        Node(package="nav2_controller", executable="controller_server", output="screen",
             parameters=[nav_yaml], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[nav_yaml]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[nav_yaml]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[nav_yaml]),
        # smoothed Nav2 output -> /cmd_vel_unsafe -> safety_supervisor -> /cmd_vel -> STM32
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             output="screen", parameters=[nav_yaml],
             remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "/cmd_vel_unsafe")]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen",
             parameters=[{"autostart": True, "bond_timeout": 10.0, "node_names": NAV_NODES}]),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="navigation", choices=["navigation", "mapping"]),
        DeclareLaunchArgument("map", default_value="~/maps/map.yaml", description="saved map (navigation mode)"),
        OpaqueFunction(function=setup),
    ])
