#!/usr/bin/env bash
# Stage Sim-3 One-Click SIL Launcher (Zero Physical Hardware Access)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../../../.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT_DIR/bone_ws/install/setup.bash"
set -u
OUT_DIR="${1:-/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/Stage_Sim3_SIL_manual_$(date +%Y%m%d_%H%M%S)}"
CONTROLLER_MODE="${2:-deploy_xyz_on}"
PROFILE="${3:-xyz_combined}"
DURATION="${4:-8.0}"
BASELINE="${5:-2.0}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"

export ROS_DOMAIN_ID
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1

mkdir -p "$OUT_DIR"
PLANT_DIR="$OUT_DIR/sim_hardware"
DEPLOY_DIR="$OUT_DIR/deploy_run"
PID_FILE="$OUT_DIR/sil_pids.txt"

echo "=== Stage Sim-3 Deployment-Oriented SIL Launch ==="
echo "  OUT_DIR=$OUT_DIR"
echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID (LOCALHOST isolated)"
echo "  MODE=$CONTROLLER_MODE  PROFILE=$PROFILE  DURATION=${DURATION}s"

python3 "$SCRIPT_DIR/sim_hardware_daemon.py" \
  --out "$PLANT_DIR" \
  --profile "$PROFILE" \
  --dist-start-s "$(python3 -c "print(${BASELINE} + 1.5)")" \
  --dist-duration-s "$(python3 -c "print(max(1.0, ${DURATION} - 1.5))")" \
  >"$OUT_DIR/sim_hardware_daemon.log" 2>&1 &
PLANT_PID=$!
echo "$PLANT_PID" >"$PID_FILE"

cleanup() {
  if kill -0 "$PLANT_PID" 2>/dev/null; then
    kill -INT "$PLANT_PID" 2>/dev/null || true
    wait "$PLANT_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

# Wait for virtual PTY ready file
READY_FILE="$PLANT_DIR/sim_hardware_ready.json"
for _ in $(seq 1 100); do
  if [[ -f "$READY_FILE" ]]; then
    break
  fi
  if ! kill -0 "$PLANT_PID" 2>/dev/null; then
    echo "ERROR: sim_hardware_daemon exited prematurely:" >&2
    cat "$OUT_DIR/sim_hardware_daemon.log" >&2
    exit 1
  fi
  sleep 0.1
done

if [[ ! -f "$READY_FILE" ]]; then
  echo "ERROR: Timed out waiting for $READY_FILE" >&2
  exit 1
fi

PTY_PATH="$(python3 -c "import json; print(json.load(open('$READY_FILE'))['pty_path'])")"
echo "  Virtual PTY ready: $PTY_PATH (physical hardware writes = 0)"

python3 "$SCRIPT_DIR/run_deploy.py" \
  --sim-pty "$PTY_PATH" \
  --out "$DEPLOY_DIR" \
  --controller-mode "$CONTROLLER_MODE" \
  --duration "$DURATION" \
  --baseline-seconds "$BASELINE"
