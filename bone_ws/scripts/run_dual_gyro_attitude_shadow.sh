#!/usr/bin/env bash
# Own only our two sensor processes and the register-read-only diagnostic.
set -euo pipefail
repo=$(cd -- "$(dirname -- "$0")/../.." && pwd)
if (( $# < 1 || $# > 2 )); then
    echo 'Usage: run_dual_gyro_attitude_shadow.sh OUTPUT_DIR [SECONDS]' >&2
    exit 2
fi
out=$1
seconds=${2:-25}
base=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00
platform=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00
encoder=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
for port in "$base" "$platform" "$encoder"; do
    [[ -c "$port" ]] || { echo "Missing device $port" >&2; exit 1; }
    if fuser -s "$port"; then echo "Device already in use: $port" >&2; exit 1; fi
done
set +u
source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
driver="$(ros2 pkg prefix h30_imu)/lib/h30_imu/h30_imu_node"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$driver" --ros-args -r __node:=dg_base -p port:="$base" -p frame_id:=pus6_base_imu_link \
    -p imu_topic:=/pus6/imu_base/data -p publish_euler:=false &
pids+=("$!")
"$driver" --ros-args -r __node:=dg_platform -p port:="$platform" -p frame_id:=pus6_platform_imu_link \
    -p imu_topic:=/pus6/imu_platform/data -p publish_euler:=false &
pids+=("$!")
python3 "$repo/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/shadow_live.py" \
    --out "$out" --seconds "$seconds" --port "$encoder"
