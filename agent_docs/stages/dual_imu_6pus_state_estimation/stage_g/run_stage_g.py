"""Explicit hardware entry only; retained native three-process lifecycle."""
from g_adapter import *
import run_stage_e1 as e1
import run_stage_e as retained

def make_plan(*args,**kwargs):
    import argparse,json
    parser=argparse.ArgumentParser(add_help=False)
    parser.add_argument('--calibration',type=Path,default=ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json')
    calibration,_=parser.parse_known_args()
    return StageGPlan(*args,calibration=json.loads(calibration.calibration.read_text()),**kwargs)

retained.E=STAGE;retained.StageEPlan=make_plan;retained.STAGE='G'
retained.FIXED_PARENT_CADENCE=True;retained.COMPACT_REFERENCE_DIAGNOSTICS=True;retained.Prompts=e1.ProcessPrompts
if __name__=='__main__':
    result=retained.main()
    import argparse
    parser=argparse.ArgumentParser(add_help=False);parser.add_argument('--out',type=Path);args,_=parser.parse_known_args()
    print('STAGE_G_RESULT',str(args.out.resolve()),flush=True)
    raise SystemExit(result)
