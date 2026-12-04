refinement_stage="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$refinement_stage/../abe_shadow_20261204/env.sh"
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 MPLBACKEND=Agg
