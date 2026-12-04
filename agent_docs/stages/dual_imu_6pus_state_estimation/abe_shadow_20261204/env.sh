# Source from Bash for the offline companion tools.
abe_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$abe_dir/../velocity_constraint_study_20261204/env.sh"
export PYTHONPATH="$abe_dir:$study_repo/bone_ws/src/pus6_abe_shadow:$PYTHONPATH"
