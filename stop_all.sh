#!/usr/bin/env bash
# Turn everything off: robot software on the Pi, then the dashboard and RViz on the laptop.
# The Pi itself stays on. To shut it down: ssh -t pi@raspberrypi.local 'sudo poweroff'
PI=pi@raspberrypi.local
rc=0
echo "Stopping the robot ..."
timeout 40 ssh -o ConnectTimeout=8 -o BatchMode=yes "$PI" 'bash ~/dashboard_robotics/scripts/robot_stop.sh' </dev/null \
  || { echo "COULD NOT CONFIRM THAT THE ROBOT STOPPED. Press the red button and unplug the motor battery."; rc=1; }
echo "Stopping the dashboard and RViz ..."
for p in $(pgrep -f '[v]oice_service/app.py'); do
  case "$(ps -o comm= -p "$p")" in python*) kill "$p" ;; esac
done
pkill -x rviz2
for _ in $(seq 10); do if ss -ltn | grep -q ":8000 " || pgrep -x rviz2 >/dev/null; then sleep 1; else break; fi; done
ss -ltn | grep -q ":8000 " && { echo "Something is still using port 8000."; rc=1; }
pgrep -x rviz2 >/dev/null && { echo "RViz is still running."; rc=1; }
[ $rc = 0 ] && echo "ALL OFF (the Pi itself is still on)."
exit $rc
