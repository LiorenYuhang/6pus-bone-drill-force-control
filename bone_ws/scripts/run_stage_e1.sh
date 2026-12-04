#!/usr/bin/env bash
set -euo pipefail
task_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "$task_root/bone_ws/install/setup.bash"
set -u
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$task_root/bone_ws/src/pus6_state_estimation:$task_root/bone_ws/src/pus6_kinematics:$task_root/bone_ws/src/pus6_force_control:$task_root/bone_ws/src/pus6_motor_driver:$task_root/bone_ws/src/pus6_control:${PYTHONPATH:-}"
exec python3 "$task_root/agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/run_stage_e1.py" "$@"
