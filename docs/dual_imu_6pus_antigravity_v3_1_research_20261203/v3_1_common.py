"""V3.1 common imports and helpers."""
from __future__ import annotations

import sys
from pathlib import Path

V3_DIR = Path("/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203")
if str(V3_DIR) not in sys.path:
    sys.path.insert(0, str(V3_DIR))

from v3_common import (  # noqa: E402, F401
    CALIB_PATH,
    DATA_ROOT,
    GEOM_PATH,
    SESSIONS,
    block_bootstrap_gain_ci,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
    read_jsonl,
    steps_to_meters,
)
from v3_estimator import V3AdaptiveEstimator, V3Config  # noqa: E402, F401
