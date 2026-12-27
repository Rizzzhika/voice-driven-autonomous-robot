#!/usr/bin/env bash
# Turn everything on from the laptop: robot software on the Pi, dashboard, browser and RViz.
#   ./start_all.sh               MAPPING: SLAM + arrow keys. Nav2 stays off (robot can't drive itself)
#   ./start_all.sh navigation    AUTONOMOUS: Nav2 on the saved map. Only with a clean map!
# Turn everything off: ./stop_all.sh
cd "$(dirname "$0")" || exit 1
PI=pi@raspberrypi.local
MODE="${1:-mapping}"
LOGS="$HOME/.cache/inspection_robot"; mkdir -p "$LOGS"
SSH=(ssh -o ConnectTimeout=5 -o BatchMode=yes "$PI")
case "$MODE" in
  mapping)    ARGS="nav:=none" ;;
  navigation) ARGS="" ;;
  *) echo "Usage: ./start_all.sh [mapping|navigation]"; exit 1 ;;
esac

echo "[1/4] Waiting for the Raspberry Pi (up to 2 min) ..."
ok=; for _ in $(seq 24); do "${SSH[@]}" true 2>/dev/null </dev/null && { ok=1; break; }; sleep 5; done
[ -n "$ok" ] || { echo "Can't reach $PI. Check that it's powered on and on the same Wi-Fi as this laptop."; exit 1; }

echo "[2/4] Starting the robot in $MODE mode (keep it STILL: the IMU is calibrating) ..."
# [r]os2: the pattern must not match the ssh command that contains it
if "${SSH[@]}" 'pgrep -f "[r]os2 launch robot_bringup" >/dev/null' </dev/null; then
  echo "The robot software is already running. To restart it, run ./stop_all.sh first."; exit 1
fi
"${SSH[@]}" "bash ~/dashboard_robotics/scripts/robot_start.sh $MODE $ARGS" </dev/null || exit 1
ready() { "${SSH[@]}" 'for s in "robot_gateway on" "health status : OK" "gyro calibrated" "STM32 firmware"; do grep -q "$s" ~/robot_launch.log || { echo "$s"; exit 1; }; done' </dev/null 2>/dev/null; }
ok=; for _ in $(seq 30); do missing=$(ready) && { ok=1; break; }; sleep 3; done
if [ -z "$ok" ]; then
  echo "NOT READY. No \"${missing:-answer from the Pi}\" in ~/robot_launch.log on the Pi."
  echo "  (gyro = IMU wiring or the robot moved; health = LiDAR; STM32 = its USB cable)"
  echo "  Run ./stop_all.sh, fix it, then try again."; exit 1
fi

if [ "$MODE" = mapping ]; then   # SLAM without Nav2
  "${SSH[@]}" 'source /opt/ros/humble/setup.bash; source ~/dashboard_robotics/robot_ws/install/setup.bash
    Y=$(ros2 pkg prefix robot_bringup 2>/dev/null)/share/robot_bringup/config/slam.yaml
    [ -f "$Y" ] || Y=~/dashboard_robotics/robot_ws/src/robot_bringup/config/slam.yaml
    setsid nohup /opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file "$Y" > ~/slam_only.log 2>&1 < /dev/null &
    sleep 6; pgrep -x async_slam_tool >/dev/null' </dev/null \
    || { echo "SLAM didn't start. See ~/slam_only.log on the Pi. Run ./stop_all.sh before trying again."; exit 1; }
  echo "      SLAM is running. Nav2 is off."
fi

echo "[3/4] Starting the dashboard ..."
if ! ss -ltn | grep -q ":8000 "; then
  setsid nohup .venv/bin/python voice_service/app.py > "$LOGS/dashboard.log" 2>&1 < /dev/null &
fi
ok=; for _ in $(seq 40); do curl -s -o /dev/null -m 2 localhost:8000 && { ok=1; break; }; sleep 0.5; done
[ -n "$ok" ] || { echo "The dashboard didn't start. See $LOGS/dashboard.log"; exit 1; }
URL="http://localhost:8000/?robot=raspberrypi.local"
xdg-open "$URL" >/dev/null 2>&1 &

echo "[4/4] Opening RViz ..."
if ! pgrep -x rviz2 >/dev/null; then
  setsid nohup bash -c "source /opt/ros/humble/setup.bash; source robot_ws/install/setup.bash
    export DISPLAY=\${DISPLAY:-:0}; exec rviz2 -d robot_ws/src/robot_bringup/config/mapping.rviz" > "$LOGS/rviz.log" 2>&1 < /dev/null &
  ok=; for _ in $(seq 20); do pgrep -x rviz2 >/dev/null && { ok=1; break; }; sleep 0.5; done
  [ -n "$ok" ] || echo "      RViz didn't open (the robot and dashboard are fine). See $LOGS/rviz.log"
fi

echo
echo "ALL ON ($MODE mode). Dashboard: $URL"
echo "THE MOTORS CAN MOVE. Keep the red button within reach. Turn everything off: ./stop_all.sh"
