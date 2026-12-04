#!/usr/bin/env bash
# Attach to the existing Force bridge. This script only starts Shadow.
set -eo pipefail
if (( $# < 1 || $# > 2 )); then
    echo "Usage: $0 NEW_OUTPUT_DIR [SECONDS]" >&2
    exit 2
fi
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
out="$(realpath -m -- "$1")"
source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/local_setup.bash"
source "$repo/bone_ws/install_abe_shadow/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONDONTWRITEBYTECODE=1
exec ros2 run pus6_abe_shadow shadow --repo-root "$repo" --out "$out" \
    --source hardware --feedback-profile force --duration "${2:-95}"
