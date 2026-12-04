#!/usr/bin/env bash
# Read-only ROS subscriptions. Stop with Ctrl-C to finalize bag metadata.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/../.." && pwd)
if (( $# != 1 )); then echo 'Usage: record_dual_gyro_attitude_ab.sh NEW_BAG_DIR' >&2; exit 2; fi
source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/setup.bash"
exec ros2 bag record -o "$1" /pus6/imu_base/data /pus6/imu_platform/data /pus6/joint_feedback/timed \
    /pus6/force_control/diagnostics /pus6/force_control/axial_forces_dry_run /pus6/command_axial_forces \
    /pus6/force_control/calibrated_feedback
