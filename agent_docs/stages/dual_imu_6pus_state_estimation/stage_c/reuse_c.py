"""Pure offline dependencies; no ROS or serial imports."""
import json,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
sys.path.insert(0,str(HERE.parent/'eskf_v1'))
from reuse import hat,exp,log,UnifiedState,StateQuality,serializable,Analytical6PusKinematicsBaseline
from data import load,Slots
from model import Extrinsics
from scipy.spatial.transform import Rotation

def save(path,value):Path(path).write_text(json.dumps(serializable(value),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def bundle():return json.loads((ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json').read_text())
def extrinsics(b):return Extrinsics(**{k:b[k] for k in ['C_B_IB','C_P_IP','l_B_m','l_P_m','status']})
def rms(x):return np.sqrt(np.nanmean(np.asarray(x)**2,axis=0))
