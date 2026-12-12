#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"

if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4 dir not found: $PX4_DIR"
  echo "Run scripts/setup_ubuntu.sh first, or set PX4_DIR."
  exit 1
fi

# PX4 uses the system Gazebo (installed by Tools/setup/ubuntu.sh).
# Do not source ROS here: its vendored gz-tools has no `gz sim` command.
if ! command -v gz >/dev/null 2>&1; then
  echo "System Gazebo not found. Run scripts/setup_ubuntu.sh first."
  exit 1
fi

if [[ -z "${DISPLAY:-}" && "${HEADLESS:-0}" != "1" ]]; then
  echo "ERROR: DISPLAY is empty, so the Gazebo GUI cannot open."
  echo "  Use Windows 11 + WSLg, run 'wsl --update', or set HEADLESS=1 for headless SITL."
  exit 1
fi

echo "Gazebo GUI DISPLAY=${DISPLAY:-<empty>}"
cd "$PX4_DIR"
export PX4_SYS_AUTOSTART="${PX4_SYS_AUTOSTART:-22000}"
export PX4_GZ_WORLD="${PX4_GZ_WORLD:-parabola_baylands}"
echo "PX4_SYS_AUTOSTART=$PX4_SYS_AUTOSTART PX4_GZ_WORLD=$PX4_GZ_WORLD"
echo "Starting PX4 + Gazebo (GUI). QGC should auto-connect to UDP 14550."
exec make px4_sitl
