#!/usr/bin/env bash
# This process never opens hardware. Stop with Ctrl-C.
set -euo pipefail
repo=$(cd -- "$(dirname -- "$0")/../.." && pwd)
mode=${1:-pid}
case "$mode" in pid|shadow|pid_dual_gyro);; *) echo 'Use pid, shadow or pid_dual_gyro' >&2; exit 2;; esac
set +u
source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/setup.bash"
set -u
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
profile="$repo/bone_ws/src/pus6_force_control/config/active_stabilization_joint_force_v2.yaml"
exec python3 "$repo/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/controller.py" \
    --ros-args --params-file "$profile" -p "attitude_feedback:=$mode" -p auto_enable:=false
