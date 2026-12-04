"""Bootstrap paths for Stage Sim-3 Deployment-Oriented SIL.

Never initializes ROS or opens any serial port on import.
"""
import os
import sys
from pathlib import Path

# Prevent OpenBLAS/OMP multi-thread futex convoy stalls in multi-process real-time ROS2 loops
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

STAGE_SIM3 = Path(__file__).resolve().parent
STAGES_DIR = STAGE_SIM3.parent
ROOT = STAGE_SIM3.parents[3]

_EXTRA_PATHS = [
    STAGE_SIM3,
    STAGES_DIR / "stage_g22",
    STAGES_DIR / "stage_g21",
    STAGES_DIR / "stage_g2",
    STAGES_DIR / "stage_g",
    STAGES_DIR / "stage_e1",
    STAGES_DIR / "stage_e",
    STAGES_DIR / "stage_d",
    STAGES_DIR / "stage_c",
    STAGES_DIR / "dynamic_experiments",
    STAGES_DIR / "stage_sim",
    ROOT / "bone_ws/src/pus6_force_control",
    ROOT / "bone_ws/src/pus6_motor_driver",
    ROOT / "bone_ws/src/pus6_kinematics",
    ROOT / "bone_ws/src/pus6_control",
    ROOT / "bone_ws/src/pus6_state_estimation",
]

for p in _EXTRA_PATHS:
    s = str(p)
    if s not in sys.path:
        sys.path.insert(0, s)

# Also ensure child processes spawned by ProcessClient inherit bone_ws packages
_BONE_PKGS = [
    str(ROOT / "bone_ws/src" / pkg)
    for pkg in (
        "pus6_force_control",
        "pus6_motor_driver",
        "pus6_kinematics",
        "pus6_control",
        "pus6_state_estimation",
    )
]
_cur_py = os.environ.get("PYTHONPATH", "")
_cur_parts = [x for x in _cur_py.split(os.pathsep) if x]
for bp in _BONE_PKGS:
    if bp not in _cur_parts:
        _cur_parts.insert(0, bp)
os.environ["PYTHONPATH"] = os.pathsep.join(_cur_parts)

DEFAULT_CALIBRATION = (
    ROOT
    / "results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json"
)
DEFAULT_ATTITUDE_YAML = (
    ROOT / "bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml"
)
DEFAULT_EXECUTION_MODEL = STAGES_DIR / "stage_g21/execution_model.json"
