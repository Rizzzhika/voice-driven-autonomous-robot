#!/usr/bin/env bash
# Save the map slam_toolbox has built so far (run on the Pi while mode:=mapping is running).
#   scripts/save_map.sh            -> ~/maps/map.yaml + map.pgm   (what navigation mode loads)
#   scripts/save_map.sh kitchen    -> ~/maps/kitchen.yaml          (then launch with map:=~/maps/kitchen.yaml)
set -eo pipefail
# ROS's setup files use unset variables, so source them before turning on "set -u"
source /opt/ros/humble/setup.bash
HERE="$(cd "$(dirname "$0")/.." && pwd)"
for ws in "$HERE/robot_ws" "$HOME/dashboard_robotics/robot_ws"; do
  if [ -f "$ws/install/setup.bash" ]; then source "$ws/install/setup.bash"; break; fi
done
set -u

NAME="${1:-map}"
mkdir -p "$HOME/maps"
OUT="$HOME/maps/$NAME"

if [ -f "$OUT.yaml" ]; then
  cp "$OUT.yaml" "$OUT.yaml.bak"; cp "$OUT.pgm" "$OUT.pgm.bak" 2>/dev/null || true
  echo "Old map kept as $OUT.yaml.bak"
fi

echo "Saving the occupancy map to $OUT.yaml / .pgm ..."
ros2 run nav2_map_server map_saver_cli -f "$OUT" --ros-args -p save_map_timeout:=10.0

echo "Saving the SLAM pose graph (to continue this map later) ..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT'}" >/dev/null \
  && echo "   $OUT.posegraph / .data" || echo "   (skipped: slam_toolbox not running)"

echo
echo "Done. Navigate on it with:"
if [ "$NAME" = "map" ]; then
  echo "   ros2 launch robot_bringup robot.launch.py"
else
  echo "   ros2 launch robot_bringup robot.launch.py map:=$OUT.yaml"
fi
echo "Start the robot where you started mapping, facing the same way."
