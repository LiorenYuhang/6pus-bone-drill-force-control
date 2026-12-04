#!/usr/bin/env bash
set -eo pipefail
project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$project"
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
exec python3 agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a082/run_a082.py "$@"
