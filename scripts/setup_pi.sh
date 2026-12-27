#!/usr/bin/env bash
# One-time setup of the Raspberry Pi 4 (Ubuntu 22.04 64-bit) for the whole robot:
# ROS 2 Humble, STM32 bridge, navigation, camera pipeline, AprilTags, MediaMTX, gateway.
#
#   bash scripts/setup_pi.sh
#
# Safe to run again. Needs internet and sudo. Asks before changing the boot config
# (Pi camera) and before installing the auto-start service. Answer those questions up front with:
#   CAMERA_LEGACY=yes AUTOSTART=no bash scripts/setup_pi.sh
# The Pi keeps its hostname (raspberrypi -> raspberrypi.local from the laptop). Only if you set
# ROBOT_HOSTNAME=<name> is it renamed (then reachable as <name>.local).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="$REPO/robot_ws"
MEDIAMTX_VERSION="${MEDIAMTX_VERSION:-v1.9.3}"
ROBOT_HOSTNAME="${ROBOT_HOSTNAME:-}"
ask() {  # ask "question" VAR  -> uses $VAR (yes/no) if set, else asks
  local v="${!2:-}"
  if [ -n "$v" ]; then echo "   $1 -> $v (from $2)"; [[ "$v" =~ ^[Yy] ]]; return; fi
  read -r -p "   $1 [y/N] " v; [[ "$v" =~ ^[Yy]$ ]]
}

say() { printf '\n== %s\n' "$*"; }

say "0/9  System check"
. /etc/os-release
echo "   $PRETTY_NAME on $(uname -m)"
if [ "${VERSION_ID:-}" != "22.04" ]; then
  echo "   !! ROS 2 Humble needs Ubuntu 22.04. Flash 'Ubuntu Server 22.04 LTS (64-bit)' with Raspberry Pi Imager."
  exit 1
fi

say "1/9  ROS 2 Humble"
if [ ! -f /opt/ros/humble/setup.bash ]; then
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y ros-humble-ros-base
else
  echo "   already installed"
fi

say "2/9  System packages"
sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions python3-serial \
  ros-humble-tf2-ros ros-humble-nav2-msgs ros-humble-camera-calibration ros-humble-teleop-twist-keyboard \
  ros-humble-rplidar-ros ros-humble-slam-toolbox ros-humble-navigation2 \
  ros-humble-xacro ros-humble-robot-state-publisher \
  python3-opencv python3-numpy python3-yaml python3-pip python3-gi \
  gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-rtsp \
  v4l-utils curl libraspberrypi-bin \
  avahi-daemon i2c-tools python3-smbus

say "3/9  Python packages for the gateway"
# NOTE: do NOT pip-install numpy>=2 — Ubuntu's OpenCV is built for numpy 1.x.
pip3 install --user "fastapi>=0.110" "uvicorn[standard]>=0.29"

say "4/9  MediaMTX ${MEDIAMTX_VERSION} (live video to the dashboard)"
if [ ! -x "$HOME/mediamtx/mediamtx" ]; then
  mkdir -p "$HOME/mediamtx"
  curl -fL "https://github.com/bluenviron/mediamtx/releases/download/${MEDIAMTX_VERSION}/mediamtx_${MEDIAMTX_VERSION}_linux_arm64v8.tar.gz" \
    | tar -xz -C "$HOME/mediamtx"
fi
"$HOME/mediamtx/mediamtx" --version || true

say "5/9  Permissions + STM32 / LiDAR USB names"
sudo usermod -aG video,dialout,i2c "$USER"  # camera/encoder + serial port + IMU (log out/in or reboot once)
# The Nucleo's ST-LINK always appears as /dev/stm32, whatever ttyACM number it gets.
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="374b", SYMLINK+="stm32", MODE="0660", GROUP="dialout"' \
  | sudo tee /etc/udev/rules.d/99-stm32.rules >/dev/null
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "   /dev/stm32 rule installed"
# The RPLIDAR's USB adapter (Silicon Labs CP210x) always appears as /dev/rplidar.
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="rplidar", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-rplidar.rules >/dev/null
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "   /dev/rplidar rule installed"
mkdir -p "$HOME/maps"
# Name on the network: <name>.local via mDNS (avahi), so the dashboard finds the Pi even if its IP changes.
CUR="$(hostname)"
if [ -n "$ROBOT_HOSTNAME" ] && [ "$CUR" != "$ROBOT_HOSTNAME" ]; then
  sudo hostnamectl set-hostname "$ROBOT_HOSTNAME"
  if grep -q "^127.0.1.1" /etc/hosts; then
    sudo sed -i "s/^127.0.1.1.*/127.0.1.1 $ROBOT_HOSTNAME/" /etc/hosts
  else
    echo "127.0.1.1 $ROBOT_HOSTNAME" | sudo tee -a /etc/hosts >/dev/null
  fi
  echo "   hostname: $CUR -> $ROBOT_HOSTNAME"
else
  echo "   hostname: $CUR (kept)"
fi
sudo systemctl enable --now avahi-daemon >/dev/null 2>&1 || true
echo "   reachable as $(hostname).local"

say "6/9  Pi camera (OV5647 / Camera Module v1) — legacy driver"
CONFIG=/boot/firmware/config.txt
[ -f "$CONFIG" ] || CONFIG=/boot/config.txt
REBOOT=0
if grep -q "^start_x=1" "$CONFIG" 2>/dev/null; then
  echo "   legacy camera driver already enabled in $CONFIG"
else
  if ask "Enable the legacy Pi camera driver in $CONFIG (backup made first)?" CAMERA_LEGACY; then
    sudo cp "$CONFIG" "$CONFIG.bak.$(date +%Y%m%d%H%M%S)"
    sudo sed -i 's/^camera_auto_detect=1/#camera_auto_detect=1  # disabled for the legacy camera driver/' "$CONFIG"
    printf '\n[all]\n# Pi camera (legacy driver) for the inspection robot\nstart_x=1\ngpu_mem=128\n' | sudo tee -a "$CONFIG" >/dev/null
    echo "bcm2835-v4l2" | sudo tee /etc/modules-load.d/bcm2835-v4l2.conf >/dev/null
    echo "   enabled — REBOOT needed"
    REBOOT=1
  else
    echo "   skipped (use camera:=test, camera:=usb, or picam_backend:=libcamera)"
  fi
fi

# IMU (GY-521) on I2C bus 3: SDA pin 7 (GPIO4), SCL pin 29 (GPIO5)
if grep -q "^dtoverlay=i2c3" "$CONFIG" 2>/dev/null; then
  echo "   IMU I2C bus 3 (pins 7/29) already enabled"
else
  sudo cp "$CONFIG" "$CONFIG.bak.i2c3.$(date +%Y%m%d%H%M%S)"
  printf '\n[all]\n# GY-521 IMU: I2C bus 3, SDA pin 7 (GPIO4), SCL pin 29 (GPIO5)\ndtoverlay=i2c3,pins_4_5\n' | sudo tee -a "$CONFIG" >/dev/null
  echo "   IMU I2C bus 3 enabled (SDA pin 7, SCL pin 29): REBOOT needed"
  REBOOT=1
fi

say "7/9  Build the ROS 2 workspace"
set +u; source /opt/ros/humble/setup.bash; set -u
(cd "$WS" && rm -rf build install log && colcon build --symlink-install)
for line in "source /opt/ros/humble/setup.bash" "source $WS/install/setup.bash"; do
  grep -qxF "$line" "$HOME/.bashrc" || echo "$line" >> "$HOME/.bashrc"
done
echo "   built; ~/.bashrc now sources ROS 2 and the workspace"

say "8/9  Start the robot automatically at boot? (optional)"
if ask "Install the 'robot' systemd service (starts robot.launch.py at boot)?" AUTOSTART; then
  sudo tee /etc/systemd/system/robot.service >/dev/null <<EOF
[Unit]
Description=Inspection robot (ROS 2: robot.launch.py)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER
Environment=HOME=$HOME
ExecStart=/bin/bash -c 'source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && exec ros2 launch robot_bringup robot.launch.py'
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload
  sudo systemctl enable robot.service
  echo "   enabled. Logs: journalctl -u robot -f    Stop: sudo systemctl stop robot"
else
  echo "   skipped (start by hand: ros2 launch robot_bringup robot.launch.py)"
fi

say "9/9  Checks"
if ls /dev/stm32 >/dev/null 2>&1 || ls /dev/ttyACM* >/dev/null 2>&1; then
  echo "   OK  STM32 found: $(ls /dev/stm32 /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
else
  echo "   !!  STM32 not found — plug the Nucleo into a Pi USB port (the USB port next to the ST-LINK)"
fi
if [ "$REBOOT" = 1 ]; then
  echo "   Reboot now (sudo reboot), then run this script again to check the camera."
else
  vcgencmd get_camera 2>/dev/null | sed 's/^/   camera firmware: /' || true   # want: supported=1 detected=1
  if v4l2-ctl --list-devices 2>/dev/null | grep -qi "mmal\|bcm2835"; then
    echo "   OK  Pi camera on the legacy driver"
  else
    echo "   !!  Pi camera not found as a V4L2 device — check the ribbon (contacts face the HDMI side), or use camera:=test"
  fi
fi
if gst-inspect-1.0 v4l2h264enc >/dev/null 2>&1 && [ -e /dev/video11 ]; then
  echo "   OK  hardware H.264 encoder"
else
  echo "   !!  hardware encoder not found — launch with encoder:=x264enc"
fi
python3 -c "import cv2; assert hasattr(cv2.aruco, 'DICT_APRILTAG_36h11'); print('   OK  OpenCV', cv2.__version__, 'with AprilTag 36h11')"
python3 -c "import fastapi, serial; print('   OK  fastapi + pyserial')"

cat <<'MSG'

Done. Log out and back in (or reboot) once so the new groups apply. Then:
  ros2 launch robot_bringup robot.launch.py                 # whole robot
  ros2 launch robot_bringup robot.launch.py camera:=test    # no camera yet
On the laptop: ./run_laptop.sh, open http://localhost:8000 and set the robot address in ⚙.
MSG
