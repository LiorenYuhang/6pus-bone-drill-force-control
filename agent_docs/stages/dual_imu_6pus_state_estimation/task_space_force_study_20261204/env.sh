task_stage="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_stage/../shadow_refinement_20261204/env.sh"
export PYTHONPATH="$task_stage:$task_stage/../shadow_refinement_20261204:$PYTHONPATH"
