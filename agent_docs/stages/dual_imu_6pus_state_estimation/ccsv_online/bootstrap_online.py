"""Isolated bootstrap for ccsv_online (no ROS/serial imports, single-thread BLAS)."""
from __future__ import annotations

import os
from pathlib import Path
import sys

for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[_v] = "1"

ONLINE_DIR = Path(__file__).resolve().parent
STAGES_DIR = ONLINE_DIR.parent
ROOT = ONLINE_DIR.parents[3]

for _p in (
    ONLINE_DIR,
    STAGES_DIR / "state_feedback_research",
    STAGES_DIR / "stage_c",
    STAGES_DIR / "eskf_v1",
    ROOT / "bone_ws/src/pus6_kinematics",
    ROOT / "bone_ws/src/pus6_state_estimation",
):
    _s = str(_p)
    if _s not in sys.path:
        sys.path.insert(0, _s)

DEFAULT_CALIBRATION = (
    ROOT / "results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json"
)
DEFAULT_GEOMETRY = ROOT / "bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml"
