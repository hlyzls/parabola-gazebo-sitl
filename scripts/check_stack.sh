#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WS="$ROOT/ros2_ws"

set +u
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  source /opt/ros/jazzy/setup.bash
else
  echo "ROS 2 Jazzy not found: /opt/ros/jazzy/setup.bash"
fi
if [[ -f "$WS/install/setup.bash" ]]; then
  source "$WS/install/setup.bash"
fi
set -u

echo "== PARABOLA Gazebo SITL check =="
echo "DISPLAY=${DISPLAY:-<empty>}"
if [[ -z "${DISPLAY:-}" ]]; then
  echo "  WARN: Gazebo GUI needs WSLg (Windows 11). Run wsl --update."
fi
if [[ -x /usr/bin/gz ]]; then
  echo "gz(system): $(env -u GZ_CONFIG_PATH /usr/bin/gz sim --versions 2>/dev/null | head -1)"
else
  echo "gz(system): MISSING /usr/bin/gz (PX4 needs the OSRF Gazebo package)"
fi
command -v ros2 >/dev/null && echo "ros2: $(ros2 --version 2>/dev/null || echo installed)" || echo "ros2: MISSING"
command -v glxinfo >/dev/null && (glxinfo -B 2>/dev/null | head -n 8 || true) || echo "glxinfo: install mesa-utils"
command -v gst-inspect-1.0 >/dev/null && echo "gstreamer: $(gst-inspect-1.0 --version | head -n 1)" || echo "gstreamer: MISSING"

for element in x264enc rtph264pay udpsink h264parse; do
  if gst-inspect-1.0 "$element" >/dev/null 2>&1; then
    echo "gst $element: OK"
  else
    echo "gst $element: MISSING"
  fi
done

python3 - <<'PY'
try:
    import cv2
    print(f"opencv: {cv2.__version__}  aruco={hasattr(cv2, 'aruco')}")
except Exception as exc:
    print(f"opencv: ERROR {exc}")
try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
    print(f"python-gst: {Gst.version_string()}")
except Exception as exc:
    print(f"python-gst: ERROR {exc}")
PY
ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1 && echo "ros_gz_bridge: OK" || echo "ros_gz_bridge: MISSING"
ros2 pkg prefix parabola_gz_bridge >/dev/null 2>&1 && echo "parabola_gz_bridge: OK" || echo "parabola_gz_bridge: not built"
for f in \
  "$PX4_DIR/Tools/simulation/gz/models/rc_cessna_dual_cam/model.sdf" \
  "$PX4_DIR/Tools/simulation/gz/models/rc_cessna_strike/model.sdf" \
  "$PX4_DIR/Tools/simulation/gz/models/parabola_payload/model.sdf" \
  "$PX4_DIR/Tools/simulation/gz/models/parabola_arucotag/model.sdf" \
  "$PX4_DIR/Tools/simulation/gz/worlds/parabola_aruco.sdf" \
  "$PX4_DIR/Tools/simulation/gz/worlds/parabola_baylands.sdf" \
  "$PX4_DIR/Tools/simulation/gz/worlds/parabola_open_field.sdf"; do
  [[ -f "$f" ]] && echo "asset: OK $f" || echo "asset: MISSING $f"
done

echo
echo "When the strike demo is running:"
echo "  ros2 topic list | grep parabola"
echo "  ros2 topic echo /parabola/target/status --once"
echo "  ros2 topic hz /parabola/composite"
echo "  gz topic -l | grep -E 'fpv_camera|down_camera|lidar'"
