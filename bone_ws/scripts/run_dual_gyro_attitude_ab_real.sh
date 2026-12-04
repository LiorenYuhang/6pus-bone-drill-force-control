#!/usr/bin/env bash
# The explicit owner confirmation is checked before launching any process.
set -eo pipefail
if (( $# != 5 )) || [[ $5 != --confirm-active || ( $1 != A && $1 != B ) ]]; then
    echo "Usage: $0 A|B roll|pitch|yaw|combined NEW_OUTPUT_DIR SECONDS --confirm-active" >&2
    exit 2
fi
case "$2" in roll|pitch|yaw|combined) ;; *) exit 2 ;; esac
[[ ! -e "$3" ]] || { echo 'Choose a new output directory.' >&2; exit 2; }
repo=$(cd -- "$(dirname -- "$0")/../.." && pwd)
base=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00
platform=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00
motor=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
for port in "$base" "$platform" "$motor"; do
    [[ -c "$port" ]] || { echo "Missing device $port" >&2; exit 1; }
    if fuser -s "$port"; then echo "Device already in use: $port" >&2; exit 1; fi
done
source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
driver="$(ros2 pkg prefix h30_imu)/lib/h30_imu/h30_imu_node"
pids=()
owner=
cleanup() {
    if [[ -n "$owner" ]]; then
        kill -TERM "$owner" 2>/dev/null || true
        wait "$owner" 2>/dev/null || true
    fi
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$driver" --ros-args -r __node:=ab_base -p port:="$base" -p frame_id:=pus6_base_imu_link \
    -p imu_topic:=/pus6/imu_base/data -p publish_euler:=false &
pids+=("$!")
"$driver" --ros-args -r __node:=ab_platform -p port:="$platform" -p frame_id:=pus6_platform_imu_link \
    -p imu_topic:=/pus6/imu_platform/data -p publish_euler:=false &
pids+=("$!")
python3 "$repo/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/owned_ab.py" \
    --mode "$1" --axis "$2" --out "$3" --duration "$4" --execute --hardware-qualified &
owner=$!
status=0
wait "$owner" || status=$?
owner=
exit "$status"
