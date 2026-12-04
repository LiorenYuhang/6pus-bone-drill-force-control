"""Existing offline components only: importing this module never imports ROS/serial."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
BASELINE = HERE.parent / 'offline_kinematic_baseline'
sys.path.insert(0, str(BASELINE))
from offline_kinematics import (so3_hat as hat, so3_exp as exp, so3_log,
    quat_normalize, quat_to_rot_matrix, Analytical6PusKinematicsBaseline)
from data_io import load_jsonl, channel
from alignment import SixAxisAsynchronousAligner
from interfaces import UnifiedState, StateQuality, serializable


def log(R):
    return so3_log(R)[1]


def left_jacobian(a):
    import numpy as np
    a = np.asarray(a); t = float(np.linalg.norm(a)); A = hat(a)
    if t < 1e-5:
        return np.eye(3) + .5*A + A@A/6
    return np.eye(3)+(1-np.cos(t))/t**2*A+(t-np.sin(t))/t**3*(A@A)
