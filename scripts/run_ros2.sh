#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
QGC_HOST="${QGC_HOST:-127.0.0.1}"
QGC_PORT="${QGC_PORT:-5602}"
WORLD="${WORLD:-parabola_open_field}"
MODEL="${MODEL:-rc_cessna_dual_cam_0}"
DICT="${ARUCO_DICTIONARY:-DICT_4X4_50}"
TARGET_ID="${TARGET_ID:-0}"
FPS="${FPS:-30}"
BITRATE="${BITRATE:-4000}"

set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

cat <<EOF
ROS 2 camera bridge
  world/model: ${WORLD}/${MODEL}
  QGC video:   UDP ${QGC_HOST}:${QGC_PORT}
  ArUco:       ${DICT}, target_id=${TARGET_ID}
  Video:       ${FPS} fps, ${BITRATE} kbps
  ROS topics:  /parabola/target/annotated, /parabola/target/status
EOF
if [[ "$QGC_HOST" == "127.0.0.1" ]] && grep -qi microsoft /proc/version; then
  echo "WSL detected: 127.0.0.1 assumes .wslconfig networkingMode=mirrored."
  echo "If using NAT, set QGC_HOST to the Windows host IP (ip route default gateway)."
fi

exec ros2 launch parabola_gz_bridge sitl_cameras.launch.py \
  world:="${WORLD}" model:="${MODEL}" \
  qgc_host:="${QGC_HOST}" qgc_port:="${QGC_PORT}" \
  fps:="${FPS}" bitrate_kbps:="${BITRATE}" \
  aruco_dictionary:="${DICT}" target_id:="${TARGET_ID}"
