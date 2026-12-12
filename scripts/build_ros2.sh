#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"

set +u
source /opt/ros/jazzy/setup.bash
set -u
cd "$WS"
colcon build
set +u
source "$WS/install/setup.bash"
set -u
echo "ROS 2 workspace built: $WS"
