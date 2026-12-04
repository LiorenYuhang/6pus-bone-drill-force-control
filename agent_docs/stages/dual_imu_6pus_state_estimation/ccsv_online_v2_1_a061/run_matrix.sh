#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(git -C "$here" rev-parse --show-toplevel)
out=${1:?usage: run_matrix.sh out_dir [seconds] [mode ...]}
seconds=${2:-30}
if (( $# > 2 )); then
    shift 2
    modes=("$@")
else
    modes=(single multi process)
fi
cd "$repo"
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
set -u
mkdir -p "$out"
for mode in "${modes[@]}"; do
    for profile in nominal load4 pinned_nominal pinned_load4; do
        opts=()
        if [[ $profile == *load4 ]]; then opts+=(--load 4); fi
        if [[ $profile == pinned* ]]; then opts+=(--pin-runtime); fi
        run="$out/trial_${mode}_${profile}"
        if [[ -s $run/transport_report.json ]]; then continue; fi
        rc=0
        python3 "$here/run_a061.py" --out "$run" --seconds "$seconds" --mode "$mode" "${opts[@]}" > "$run.log" 2>&1 || rc=$?
        if (( rc > 1 )) || [[ ! -s $run/transport_report.json ]]; then
            tail -25 "$run.log"
            exit 2
        fi
        printf '%s %s\n' "$run" "$rc"
    done
done
