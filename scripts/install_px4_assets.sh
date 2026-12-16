#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"

if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4 dir not found: $PX4_DIR"
  echo "Set PX4_DIR or run scripts/setup_ubuntu.sh first."
  exit 1
fi

MODEL_SRC="$ROOT/px4_assets/models/rc_cessna_dual_cam"
MODEL_DST="$PX4_DIR/Tools/simulation/gz/models/rc_cessna_dual_cam"
TARGET_SRC="$ROOT/px4_assets/models/parabola_arucotag"
TARGET_DST="$PX4_DIR/Tools/simulation/gz/models/parabola_arucotag"
STRIKE_SRC="$ROOT/px4_assets/models/rc_cessna_strike"
STRIKE_DST="$PX4_DIR/Tools/simulation/gz/models/rc_cessna_strike"
PAYLOAD_SRC="$ROOT/px4_assets/models/parabola_payload"
PAYLOAD_DST="$PX4_DIR/Tools/simulation/gz/models/parabola_payload"
WORLD_SRC="$ROOT/px4_assets/worlds/parabola_aruco.sdf"
WORLD_DST="$PX4_DIR/Tools/simulation/gz/worlds/parabola_aruco.sdf"
WORLD_BAY_SRC="$ROOT/px4_assets/worlds/parabola_baylands.sdf"
WORLD_BAY_DST="$PX4_DIR/Tools/simulation/gz/worlds/parabola_baylands.sdf"
WORLD_OPEN_SRC="$ROOT/px4_assets/worlds/parabola_open_field.sdf"
WORLD_OPEN_DST="$PX4_DIR/Tools/simulation/gz/worlds/parabola_open_field.sdf"
AIRFRAME_SRC="$ROOT/px4_assets/airframes/22000_gz_rc_cessna_dual_cam"
AIRFRAME_DST="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/22000_gz_rc_cessna_dual_cam"
CMAKE="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt"

if [[ ! -f "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4003_gz_rc_cessna" ]]; then
  echo "ERROR: 4003_gz_rc_cessna not found. PX4 layout/version differs."
  echo "Check: $PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/"
  exit 1
fi

if [[ ! -d "$PX4_DIR/Tools/simulation/gz/models/rc_cessna" ]]; then
  echo "ERROR: Gazebo rc_cessna model not found."
  echo "Run: git -C \"$PX4_DIR\" submodule update --init --recursive"
  exit 1
fi
if [[ ! -d "$PX4_DIR/Tools/simulation/gz/worlds" ]]; then
  echo "ERROR: Gazebo worlds directory not found: $PX4_DIR/Tools/simulation/gz/worlds"
  echo "Run: git -C \"$PX4_DIR\" submodule update --init --recursive"
  exit 1
fi

rm -rf "$MODEL_DST" "$TARGET_DST" "$STRIKE_DST" "$PAYLOAD_DST"
cp -r "$MODEL_SRC" "$MODEL_DST"
cp -r "$TARGET_SRC" "$TARGET_DST"
cp -r "$STRIKE_SRC" "$STRIKE_DST"
cp -r "$PAYLOAD_SRC" "$PAYLOAD_DST"
cp "$WORLD_SRC" "$WORLD_DST"
cp "$WORLD_BAY_SRC" "$WORLD_BAY_DST"
cp "$WORLD_OPEN_SRC" "$WORLD_OPEN_DST"
cp "$AIRFRAME_SRC" "$AIRFRAME_DST"

# PX4's build tree keeps a copy of the ROMFS airframes.  Update it as well so
# an already-built SITL binary picks up the new default world without a rebuild.
BUILD_AIRFRAME_DST="$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/airframes/22000_gz_rc_cessna_dual_cam"
if [[ -d "$(dirname "$BUILD_AIRFRAME_DST")" ]]; then
  cp "$AIRFRAME_SRC" "$BUILD_AIRFRAME_DST"
fi

if ! grep -q "22000_gz_rc_cessna_dual_cam" "$CMAKE"; then
  if grep -q "Reserve for custom models" "$CMAKE"; then
    # PX4 reserves airframe IDs 22000-22999 for custom models.
    sed -i '/Reserve for custom models/i\22000_gz_rc_cessna_dual_cam' "$CMAKE"
  elif grep -q "4003_gz_rc_cessna" "$CMAKE"; then
    sed -i '/4003_gz_rc_cessna/a\22000_gz_rc_cessna_dual_cam' "$CMAKE"
  else
    echo "ERROR: could not find the custom-model block in $CMAKE."
    echo "Add 22000_gz_rc_cessna_dual_cam to px4_add_romfs_files() manually."
    exit 1
  fi
fi

# PX4's gz model directory can be a submodule; ensure the model is present.
echo "Installed:"
echo "  $MODEL_DST"
echo "  $TARGET_DST"
echo "  $STRIKE_DST"
echo "  $PAYLOAD_DST"
echo "  $WORLD_DST"
echo "  $WORLD_BAY_DST"
echo "  $WORLD_OPEN_DST"
echo "  $AIRFRAME_DST"
echo "  CMake entry 22000_gz_rc_cessna_dual_cam"
echo
echo "Run the autonomous strike demo (standalone Gazebo, no PX4 flight):"
echo "  bash $ROOT/scripts/run_strike_demo.sh"
echo "Legacy PX4-flown path:"
echo "  cd $PX4_DIR && PX4_SYS_AUTOSTART=22000 PX4_GZ_WORLD=parabola_baylands make px4_sitl"
