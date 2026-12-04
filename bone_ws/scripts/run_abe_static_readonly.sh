#!/usr/bin/env bash
# Reuse existing H30 and E0 read-only publishers. Own only these processes.
set -eo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if (( $# != 2 )) || [[ ! $2 =~ ^[0-9]+$ ]] || (( $2 < 60 || $2 > 120 )); then
    echo "Usage: $0 NEW_OUTPUT_DIR SECONDS (60 to 120)" >&2
    exit 2
fi
out=$(realpath -m -- "$1")
seconds=$2
base=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00
platform=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00
motor=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
for port in "$base" "$platform" "$motor"; do
    [[ -c $port ]] || { echo "Missing serial device: $port" >&2; exit 1; }
    if fuser -s "$(readlink -f -- "$port")"; then
        echo "Serial device already owned: $port" >&2
        exit 1
    fi
done
source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/local_setup.bash"
source "$repo/bone_ws/install_abe_shadow/local_setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p -- "$(dirname -- "$out")"
mkdir -- "$out"
h30="$(ros2 pkg prefix h30_imu)/lib/h30_imu/h30_imu_node"
encoder="$(ros2 pkg prefix pus6_state_estimation)/lib/pus6_state_estimation/read_only_feedback"
shadow="$(ros2 pkg prefix pus6_abe_shadow)/lib/pus6_abe_shadow/shadow"
{
    hostname
    date --iso-8601=seconds
    printf 'ROS_DOMAIN_ID=%s\n' "$ROS_DOMAIN_ID"
    ls -l -- "$base" "$platform" "$motor"
    printf '%s\n' "$h30" "$encoder" "$shadow"
} >"$out/environment.txt"

pids=()
cleanup() {
    for pid in "${pids[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    for pid in "${pids[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$h30" --ros-args -r __node:=abe_static_base -r __ns:=/pus6/imu_base \
    -p port:="$base" -p baud_rate:=460800 -p frame_id:=pus6_base_imu_link \
    -p imu_topic:=/pus6/imu_base/data -p publish_euler:=false >"$out/base_imu.log" 2>&1 &
pids+=("$!")
"$h30" --ros-args -r __node:=abe_static_platform -r __ns:=/pus6/imu_platform \
    -p port:="$platform" -p baud_rate:=460800 -p frame_id:=pus6_platform_imu_link \
    -p imu_topic:=/pus6/imu_platform/data -p publish_euler:=false >"$out/platform_imu.log" 2>&1 &
pids+=("$!")
"$encoder" --port "$motor" --duration "$((seconds + 10))" \
    --output-dir "$out/driver" --static-confirmed >"$out/encoder.log" 2>&1 &
encoder_pid=$!
pids+=("$encoder_pid")

sleep 2
for pid in "${pids[@]}"; do
    kill -0 "$pid" 2>/dev/null || { echo "A sensor publisher exited during startup. See $out" >&2; exit 1; }
done

"$shadow" --repo-root "$repo" --out "$out/run" --source hardware --feedback-profile legacy --duration "$seconds" \
    >"$out/shadow.log" 2>&1 &
shadow_pid=$!
pids+=("$shadow_pid")
(
    for topic in /pus6/imu_base/data /pus6/imu_platform/data /pus6/joint_feedback/timed /pus6/abe_shadow/state; do
        printf '\n%s\n' "$topic"
        ros2 topic info --verbose --no-daemon "$topic"
    done
) >"$out/ros_topics.txt" 2>&1 &
graph_pid=$!

wait "$shadow_pid"
wait "$encoder_pid"
wait "$graph_pid" || true
