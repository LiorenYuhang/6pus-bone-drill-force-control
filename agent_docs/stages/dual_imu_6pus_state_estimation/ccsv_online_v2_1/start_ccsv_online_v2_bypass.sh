#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../../../.." && pwd)"

set +u
source /opt/ros/jazzy/setup.bash
if [ -f "$ROOT/bone_ws/install/setup.bash" ]; then
  source "$ROOT/bone_ws/install/setup.bash"
fi
set -u

export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1

exec python3 "$SCRIPT_DIR/ccsv_online_ros2_node_v2.py" "$@"
