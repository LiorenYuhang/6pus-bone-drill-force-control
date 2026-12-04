"""Explicit future hardware entry; no execution on import. Not run in G2 development."""
import g2_bootstrap
from g2_bootstrap import STAGE_G2
from g2_adapter import StageG2Plan
import run_stage_e1 as e1
import run_stage_e as retained
from pathlib import Path
import argparse,json

def make_plan(*args,**kwargs):
    p=argparse.ArgumentParser(add_help=False);p.add_argument('--calibration',type=Path,default=g2_bootstrap.ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json');a,_=p.parse_known_args()
    return StageG2Plan(*args,calibration=json.loads(a.calibration.read_text()),**kwargs)

retained.E=STAGE_G2;retained.StageEPlan=make_plan;retained.STAGE='G2'
retained.FIXED_PARENT_CADENCE=True;retained.COMPACT_REFERENCE_DIAGNOSTICS=True;retained.Prompts=e1.ProcessPrompts
if __name__=='__main__':
    result=retained.main();p=argparse.ArgumentParser(add_help=False);p.add_argument('--out',type=Path);a,_=p.parse_known_args()
    print('STAGE_G2_RESULT',a.out.resolve(),flush=True);raise SystemExit(result)
