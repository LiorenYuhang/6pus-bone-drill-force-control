#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$(git -C "$here" rev-parse --show-toplevel)"
out=${1:?usage: run_lttng.sh new_out_dir}
mkdir "$out"
out=$(cd "$out" && pwd)
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
set -u
session=ccsv-a061-$$
trap 'lttng destroy "$session" >> "$out/lttng.log" 2>&1 || true' EXIT
{
    lttng create "$session" --output "$out/trace"
    lttng list --kernel || true
    lttng enable-event -u -s "$session" 'ros2:rcl_take,ros2:rmw_take,ros2:rcl_publish,ros2:rmw_publish'
    lttng add-context -u -s "$session" --type=vpid --type=vtid
    lttng start "$session"
} > "$out/lttng.log" 2>&1
rc=0
python3 "$here/run_a061.py" --out "$out/runtime" --seconds 30 --mode single --load 4 > "$out/runtime.log" 2>&1 || rc=$?
lttng stop "$session" >> "$out/lttng.log" 2>&1
lttng destroy "$session" >> "$out/lttng.log" 2>&1
trap - EXIT
if [[ -d $out/trace ]]; then
    babeltrace "$out/trace" > "$out/trace_events.txt" 2> "$out/decode.log"
fi
exit "$rc"
