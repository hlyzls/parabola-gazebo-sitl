#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
export PX4_DIR

echo "=== PARABOLA: Ubuntu 24.04 / ROS 2 Jazzy / PX4 / Gazebo ==="
if ! grep -q "24.04" /etc/os-release; then
  echo "WARNING: this guide is written for Ubuntu 24.04 (ROS 2 Jazzy)."
fi

sudo apt update
sudo DEBIAN_FRONTEND=noninteractive apt install -y --no-install-recommends git curl cmake build-essential python3-pip python3-venv \
  v4l-utils mesa-utils gstreamer1.0-tools gstreamer1.0-plugins-base \
  gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-plugins-bad \
  gstreamer1.0-libav python3-gi gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 python3-opencv

# ROS 2 Jazzy apt source
sudo DEBIAN_FRONTEND=noninteractive apt install -y software-properties-common
sudo add-apt-repository universe -y
sudo apt update
if ! command -v ros2 >/dev/null 2>&1; then
  export ROS_APT_SOURCE_VERSION
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${VERSION_CODENAME})_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt update
  sudo DEBIAN_FRONTEND=noninteractive apt install -y ros-jazzy-ros-base \
    python3-colcon-common-extensions python3-rosdep ros-jazzy-launch-ros \
    ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-image \
    ros-jazzy-cv-bridge ros-jazzy-image-transport
fi
set +u
source /opt/ros/jazzy/setup.bash
set -u

# PX4 + Gazebo
if [[ ! -d "$PX4_DIR/.git" ]]; then
  git clone https://github.com/PX4/PX4-Autopilot.git --recursive "$PX4_DIR"
else
  echo "PX4 already cloned: $PX4_DIR"
fi
cd "$PX4_DIR"
git submodule update --init --recursive || true
# Keep NumPy 1.x: Ubuntu 24.04's OpenCV 4.6 and ROS cv_bridge are built
# against it, and a pip-installed NumPy 2.x can break both.
printf 'numpy<2\n' > /tmp/parabola-pip-constraints.txt
export PIP_CONSTRAINT=/tmp/parabola-pip-constraints.txt
bash Tools/setup/ubuntu.sh --no-nuttx

# Custom fixed-wing dual-camera assets
bash "$ROOT/scripts/install_px4_assets.sh"

# ROS 2 workspace
bash "$ROOT/scripts/build_ros2.sh"

# ArUco check
if ! python3 -c "import cv2, cv2.aruco" >/dev/null 2>&1; then
  echo "cv2.aruco missing; installing opencv-contrib-python for the system Python."
  python3 -m pip install --user --break-system-packages opencv-contrib-python
fi

echo
echo "=== setup complete ==="
echo "On the Windows side:"
echo "  - install QGroundControl"
echo "  - QGC Video: UDP h.264, 0.0.0.0:5602"
echo "  - allow UDP 5600-5602/14550 in Windows firewall"
echo
echo "Start:"
echo "  bash $ROOT/scripts/run_sitl.sh"
echo
echo "If Gazebo GUI is black:"
echo "  export LIBGL_ALWAYS_SOFTWARE=1"
echo "  bash $ROOT/scripts/run_sitl.sh"
