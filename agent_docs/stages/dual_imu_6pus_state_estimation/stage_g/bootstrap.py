"""Local research imports; no nodes, ports or global environment changes."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[4]
STAGE=Path(__file__).resolve().parent
for package in ['pus6_state_estimation','pus6_kinematics','pus6_force_control','pus6_motor_driver','pus6_control']:
    sys.path.insert(0,str(ROOT/'bone_ws/src'/package))
for stage in ['stage_c','stage_d','stage_e','stage_e1']:
    sys.path.insert(0,str(STAGE.parent/stage))
