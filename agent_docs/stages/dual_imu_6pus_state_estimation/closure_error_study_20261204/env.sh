# Source this file from Bash before running the offline experiments.
study_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
study_repo="$(cd -- "$study_dir/../../../.." && pwd)"
if [[ -z "${ROS_DISTRO:-}" && -f /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
fi
study_stage="$(dirname -- "$study_dir")"
export PYTHONPATH="$study_dir:$study_stage/dual_gyro_attitude_feedback:$study_stage/dual_gyro_v4:$study_stage/dual_gyro_v5:$study_stage/dual_gyro_v5_1:$study_repo/bone_ws/src/pus6_force_control:$study_repo/bone_ws/src/pus6_kinematics:$study_repo/bone_ws/src/pus6_motor_driver:$study_repo/bone_ws/src/pus6_state_estimation${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
