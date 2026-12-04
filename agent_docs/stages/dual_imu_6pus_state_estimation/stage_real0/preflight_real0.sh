#!/usr/bin/env bash
# Stage Real-0 One-Click Read-Only Pre-Flight Checker (Zero Physical Hardware Access)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../../../.." && pwd)"

set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT_DIR/bone_ws/install/setup.bash"
set -u

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1

exec python3 "$SCRIPT_DIR/preflight_check.py" "$@"
