# Source from Bash. Uses the same offline dependencies as the closure study.
velocity_study="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$velocity_study/../closure_error_study_20261204/env.sh"
export PYTHONPATH="$velocity_study:$study_dir:$PYTHONPATH"
