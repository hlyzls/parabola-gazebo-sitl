#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
QGC_HOST="${QGC_HOST:-127.0.0.1}"
QGC_PORT="${QGC_PORT:-5602}"
WORLD="${WORLD:-parabola_baylands}"
MODEL="${MODEL:-rc_cessna_dual_cam_0}"
TARGET_ID="${TARGET_ID:-0}"
ARUCO_DICTIONARY="${ARUCO_DICTIONARY:-DICT_4X4_50}"
FPS="${FPS:-30}"
BITRATE="${BITRATE:-4000}"
PX4_PID=""
ROS_PID=""

if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4 dir not found: $PX4_DIR"
  echo "Run scripts/setup_ubuntu.sh first, or set PX4_DIR."
  exit 1
fi

cleanup() {
  echo
  echo "Stopping SITL..."
  [[ -n "$ROS_PID" ]] && kill "$ROS_PID" 2>/dev/null || true
  [[ -n "$PX4_PID" ]] && kill "$PX4_PID" 2>/dev/null || true
}
trap cleanup INT TERM EXIT

cd "$PX4_DIR"
if [[ -z "${DISPLAY:-}" && "${HEADLESS:-0}" != "1" ]]; then
  echo "ERROR: DISPLAY is empty, so the Gazebo GUI cannot open."
  echo "  Use Windows 11 + WSLg, run 'wsl --update', or set HEADLESS=1 for headless SITL."
  exit 1
fi
echo "Starting PX4 + Gazebo (GUI)..."
PX4_SYS_AUTOSTART="${PX4_SYS_AUTOSTART:-22000}" \
PX4_GZ_WORLD="$WORLD" \
make px4_sitl &
PX4_PID=$!

# PX4 was started before sourcing ROS so it picks /usr/bin/gz (complete
# Gazebo CLI), not the ROS vendored gz-tools. The bridge can use ROS now.
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u

echo "Waiting for Gazebo camera topics..."
for i in $(seq 1 60); do
  if [[ -x /usr/bin/gz ]] && env -u GZ_CONFIG_PATH /usr/bin/gz topic -l 2>/dev/null | grep -q "down_camera"; then
    echo "Camera topics found."
    break
  fi
  sleep 2
done

if ! kill -0 "$PX4_PID" 2>/dev/null; then
  echo "PX4 exited before ROS 2 bridge startup."
  exit 1
fi

echo "Starting ROS 2 image bridge and QGC video..."
QGC_HOST="$QGC_HOST" QGC_PORT="$QGC_PORT" WORLD="$WORLD" MODEL="$MODEL" \
  TARGET_ID="$TARGET_ID" ARUCO_DICTIONARY="$ARUCO_DICTIONARY" \
  FPS="$FPS" BITRATE="$BITRATE" \
  bash "$ROOT/scripts/run_ros2.sh" &
ROS_PID=$!

echo
echo "QGC: Video = UDP h.264 / 0.0.0.0:${QGC_PORT}"
echo "Gazebo GUI opens via WSLg; press Ctrl+C to stop all."
wait "$ROS_PID"
