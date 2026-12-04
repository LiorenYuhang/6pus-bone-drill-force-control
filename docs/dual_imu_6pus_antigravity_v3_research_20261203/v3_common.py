"""V3 common data loader, causal pairing, and block-bootstrap statistics."""
from __future__ import annotations

import sys
from pathlib import Path

V2_DIR = Path("/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_v2_20261203")
if str(V2_DIR) not in sys.path:
    sys.path.insert(0, str(V2_DIR))

from v2_common import (  # noqa: E402, F401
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
