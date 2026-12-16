#!/usr/bin/env bash
# One-command PARABOLA demo (open-field autonomous strike with LiDAR video).
# The legacy PX4-flown path is still available through scripts/run_px4.sh.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$ROOT/scripts/run_strike_demo.sh" "$@"
