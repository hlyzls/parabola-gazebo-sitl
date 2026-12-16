#!/usr/bin/env bash
# PARABOLA autonomous strike demo:
#   standalone Gazebo (open field) + ROS 2 vision/LiDAR video + mission director
#   + fake PX4 MAVLink telemetry to QGroundControl (video 5602, MAVLink 14550).
#
# Env:
#   HEADLESS=1        run Gazebo server only (no GUI)
#   WORLD=...         Gazebo world name (default parabola_open_field)
#   MODEL=...         aircraft model name in the world (default rc_cessna_dual_cam_0)
#   QGC_HOST=...      host where QGC runs for video/MAVLink (default 127.0.0.1,
#                     WSL mirrored networking)
#   QGC_PORT=...      QGC video UDP port (default 5602)
#   SKIP_INSTALL=1    skip refreshing PX4 gz assets before launch
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD="${WORLD:-parabola_open_field}"
MODEL="${MODEL:-rc_cessna_dual_cam_0}"
QGC_HOST="${QGC_HOST:-127.0.0.1}"
QGC_PORT="${QGC_PORT:-5602}"
FPS="${FPS:-30}"
BITRATE="${BITRATE:-4000}"
GZ_PID=""
ROS_PID=""

if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4 dir not found: $PX4_DIR"
  echo "Run scripts/setup_ubuntu.sh first, or set PX4_DIR."
  exit 1
fi
if [[ ! -x /usr/bin/gz ]]; then
  echo "System Gazebo not found: /usr/bin/gz"
  echo "Run scripts/setup_ubuntu.sh first."
  exit 1
fi

cleanup() {
  trap - INT TERM EXIT
  echo
  echo "Stopping PARABOLA strike demo..."
  [[ -n "$ROS_PID" ]] && kill "$ROS_PID" 2>/dev/null || true
  [[ -n "$GZ_PID" ]] && kill "$GZ_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

cd "$ROOT"

if [[ "${SKIP_INSTALL:-0}" != "1" ]]; then
  echo "[1/4] Installing Gazebo assets (models/world/airframe)..."
  bash "$ROOT/scripts/install_px4_assets.sh" >/tmp/parabola_install.log 2>&1 || {
    cat /tmp/parabola_install.log
    exit 1
  }
fi

WORLD_FILE="$PX4_DIR/Tools/simulation/gz/worlds/${WORLD}.sdf"
if [[ ! -f "$WORLD_FILE" ]]; then
  echo "World not found: $WORLD_FILE"
  echo "Run scripts/install_px4_assets.sh first."
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u

# All ROS 2 processes run on this machine; keep DDS discovery on loopback so
# mission startup does not wait for Ethernet/WSL multicast discovery.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1

export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds"
export GZ_SIM_SERVER_CONFIG_PATH="$ROOT/px4_assets/gz_server.config"
if [[ -d "$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins" ]]; then
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins"
fi

echo "[2/4] Starting standalone Gazebo (${WORLD})..."
GZ_ARGS=(-r -s)
if [[ "${HEADLESS:-0}" != "1" ]]; then
  if [[ -n "${DISPLAY:-}" ]]; then
    GZ_ARGS=(-r)
  else
    echo "  (DISPLAY is empty; starting headless server. Use WSLg for the Gazebo GUI.)"
  fi
fi
env -u GZ_CONFIG_PATH /usr/bin/gz sim "${GZ_ARGS[@]}" "$WORLD_FILE" >/tmp/parabola_gz.log 2>&1 &
GZ_PID=$!

# With the Gazebo GUI enabled, ask the 3D view to follow the aircraft once the
# GUI transport is up (harmless if the service is not available/headless).
if [[ "${HEADLESS:-0}" != "1" && -n "${DISPLAY:-}" ]]; then
  (
    sleep 5
    env -u GZ_CONFIG_PATH /usr/bin/gz service -s /gui/follow \
      --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
      --timeout 4000 --req "data: \"${MODEL}\"" >/dev/null 2>&1 || true
  ) &
fi

CAM_FOUND=0
for _ in $(seq 1 60); do
  if ! kill -0 "$GZ_PID" 2>/dev/null; then
    echo "Gazebo exited during startup. Last log lines:"
    tail -n 20 /tmp/parabola_gz.log || true
    exit 1
  fi
  if env -u GZ_CONFIG_PATH /usr/bin/gz topic -l 2>/dev/null | grep -q "down_camera"; then
    CAM_FOUND=1
    break
  fi
  sleep 2
done
if [[ "$CAM_FOUND" == "1" ]]; then
  echo "  Gazebo camera topics ready."
else
  echo "  WARN: camera topics not seen yet; continuing (log: /tmp/parabola_gz.log)."
fi

echo "[3/4] Starting ROS 2 bridge + vision + LiDAR composite -> UDP ${QGC_HOST}:${QGC_PORT}..."
WORLD="$WORLD" MODEL="$MODEL" QGC_HOST="$QGC_HOST" QGC_PORT="$QGC_PORT" \
  FPS="$FPS" BITRATE="$BITRATE" \
  bash "$ROOT/scripts/run_ros2.sh" >/tmp/parabola_ros2.log 2>&1 &
ROS_PID=$!

echo "[4/4] Starting autonomous mission director..."
echo "  QGC video  : UDP h.264 0.0.0.0:${QGC_PORT}"
echo "  QGC MAVLink: auto-connect listening on UDP 14550 (telemetry from this host)"
echo "  Mission log: this terminal    /tmp/parabola_gz.log    /tmp/parabola_ros2.log"
echo "  Press Ctrl+C to stop everything."
echo
python3 "$ROOT/ground/parabola_mission.py" --qgc-host "$QGC_HOST" "$@"
