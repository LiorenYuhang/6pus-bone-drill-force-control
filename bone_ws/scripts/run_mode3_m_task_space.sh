#!/usr/bin/env bash
# Launch M-estimator + 6-DoF pose & velocity-damping Force control on the J14 3-process chain.
set -eo pipefail
if (( $# < 2 || $# > 3 )) || [[ ${3:-} != --confirm-active && ${3:-} != --dry-run ]]; then
    echo "Usage: $0 NEW_OUTPUT_DIR SECONDS --confirm-active|--dry-run" >&2
    exit 2
fi
out=$(realpath -m -- "$1")
seconds=$2
mode_flag=$3
[[ ! -e "$out" ]] || { echo "Choose a new output directory: $out" >&2; exit 2; }
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)

if [[ $mode_flag == --confirm-active ]]; then
    base=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00
    platform=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00
    motor=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
    for port in "$base" "$platform" "$motor"; do
        [[ -c $port ]] || { echo "Missing device $port" >&2; exit 1; }
        if fuser -s "$(readlink -f -- "$port")"; then
            echo "Device already in use: $port" >&2
            exit 1
        fi
    done
fi

source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

if [[ $mode_flag == --confirm-active ]]; then
    exec ros2 run pus6_force_control mode3_m_task_space \
        --repo-root "$repo" --hardware --hardware-qualified --start-imus \
        --duration-seconds "$seconds" --output-dir "$out"
else
    exec ros2 run pus6_force_control mode3_m_task_space \
        --repo-root "$repo" --dry-run \
        --duration-seconds "$seconds" --output-dir "$out"
fi
