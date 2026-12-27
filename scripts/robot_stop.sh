#!/usr/bin/env bash
# Stop everything robot_start.sh (or ros2 launch robot_bringup ...) started on the Pi.
PAT='ros2 launch robot_bringup|robot_ws/install|mediamtx/mediamtx|rplidar_node|nav2_|slam_toolbox|robot_state_publisher|static_transform_publisher|teleop_twist'
pids() { ps -eo pid,args | grep -E "$PAT" | grep -vE "grep|robot_stop.sh" | awk '{print $1}'; }
P=$(pids); [ -n "$P" ] && kill -INT $P 2>/dev/null
for _ in 1 2 3 4 5 6 7 8; do [ -z "$(pids)" ] && break; sleep 1; done
P=$(pids); [ -n "$P" ] && kill -9 $P 2>/dev/null
echo "Robot stopped ($(pids | wc -l) processes left)."
