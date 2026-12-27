#!/usr/bin/env bash
# Start the whole robot in the background on the Pi.   Log: ~/robot_launch.log
#   bash ~/dashboard_robotics/scripts/robot_start.sh mapping       # build a new map (arrow keys drive)
#   bash ~/dashboard_robotics/scripts/robot_start.sh               # navigate on ~/maps/map.yaml (autonomous)
#   bash ~/dashboard_robotics/scripts/robot_start.sh mapping lidar_yaw:=3.14159   # extra launch args
set -e
MODE="${1:-navigation}"; shift || true
if pgrep -f "[r]os2 launch robot_bringup" >/dev/null; then
  echo "The robot is already running. Stop it first: bash ~/dashboard_robotics/scripts/robot_stop.sh"; exit 1
fi
setsid nohup bash -c "source /opt/ros/humble/setup.bash
  [ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
  source ~/dashboard_robotics/robot_ws/install/setup.bash
  exec ros2 launch robot_bringup robot.launch.py mode:=$MODE $*" > ~/robot_launch.log 2>&1 < /dev/null &
echo "Robot starting in $MODE mode (log: ~/robot_launch.log). Ready in ~40 s."
