"""Stage Real-0: Isolated bootstrap for real-hardware deployment preparation.

Never initializes ROS, never opens any serial port, and never modifies Stage Sim-3 files.
Enforces single-thread BLAS and LOCALHOST ROS2 discovery to prevent real-time stalls.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[_var] = "1"
os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")

STAGE_REAL0 = Path(__file__).resolve().parent
STAGES_DIR = STAGE_REAL0.parent
ROOT = STAGE_REAL0.parents[3]
STAGE_SIM3 = STAGES_DIR / "stage_sim3"

_EXTRA_PATHS = [
    STAGE_REAL0,
    STAGE_SIM3,  # Shared hardware-agnostic deploy_core.py & deploy_plan.py only
    STAGES_DIR / "stage_g22",
    STAGES_DIR / "stage_g21",
    STAGES_DIR / "stage_g2",
    STAGES_DIR / "stage_g",
    STAGES_DIR / "stage_e1",
    STAGES_DIR / "stage_e",
    STAGES_DIR / "stage_d",
    STAGES_DIR / "stage_c",
    STAGES_DIR / "dynamic_experiments",
    ROOT / "bone_ws/src/pus6_force_control",
    ROOT / "bone_ws/src/pus6_motor_driver",
    ROOT / "bone_ws/src/pus6_kinematics",
    ROOT / "bone_ws/src/pus6_control",
    ROOT / "bone_ws/src/pus6_state_estimation",
]

for _p in _EXTRA_PATHS:
    _s = str(_p)
    if _s not in sys.path:
        sys.path.insert(0, _s)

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
for _bp in _BONE_PKGS:
    if _bp not in _cur_parts:
        _cur_parts.insert(0, _bp)
os.environ["PYTHONPATH"] = os.pathsep.join(_cur_parts)

# Persistent USB-by-ID device paths (verified on lyapunov-NUC13ANKi5; NEVER guessed by /dev/ttyUSB*)
REAL_MOTOR_UART_BY_ID = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
REAL_BASE_IMU_BY_ID = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00"
REAL_PLATFORM_IMU_BY_ID = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00"

DEFAULT_CALIBRATION = (
    ROOT
    / "results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json"
)
DEFAULT_ATTITUDE_YAML = ROOT / "bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml"
DEFAULT_GEOMETRY_YAML = ROOT / "bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml"
DEFAULT_EXECUTION_MODEL = STAGES_DIR / "stage_g21/execution_model.json"
