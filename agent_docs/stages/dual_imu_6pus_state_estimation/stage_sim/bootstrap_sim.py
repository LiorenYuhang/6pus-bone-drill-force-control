"""Bootstrap environment for 6PUS simulation platform."""
import sys
from pathlib import Path

STAGE_DIR = Path(__file__).resolve().parent
ROOT_DIR = STAGE_DIR.parents[3]

paths_to_add = [
    str(STAGE_DIR),
    str(ROOT_DIR / "bone_ws/src/h30_imu/scripts"),
    str(ROOT_DIR / "bone_ws/src/pus6_kinematics"),
    str(ROOT_DIR / "bone_ws/src/pus6_force_control"),
    str(ROOT_DIR / "bone_ws/src/pus6_state_estimation"),
    str(STAGE_DIR.parent / "stage_g22"),
]

for p in paths_to_add:
    if p not in sys.path:
        sys.path.insert(0, p)
