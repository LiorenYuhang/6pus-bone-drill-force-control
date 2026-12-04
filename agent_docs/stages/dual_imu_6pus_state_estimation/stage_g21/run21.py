"""Future explicit hardware entry. This module never executes on import."""
import bootstrap21
from bootstrap21 import STAGE,ROOT
from adapter21 import StageG21Plan
import run_stage_e1 as e1
import run_stage_e as runner
from pathlib import Path
from functools import partial
import argparse,sys

if __name__=='__main__':
    p=argparse.ArgumentParser(add_help=False);p.add_argument('--return-to-start',action='store_true');p.add_argument('--phase-match',action='store_true');p.add_argument('--model',type=Path,default=STAGE/'execution_model.json');a,rest=p.parse_known_args();sys.argv=[sys.argv[0]]+rest
    def factory(*args,**kwargs):
        import json
        p=argparse.ArgumentParser(add_help=False);p.add_argument('--calibration',type=Path,default=ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json');c,_=p.parse_known_args()
        return StageG21Plan(*args,calibration=json.loads(c.calibration.read_text()),model_path=a.model,return_to_start=a.return_to_start,phase_match=a.phase_match,**kwargs)
    runner.E=STAGE;runner.StageEPlan=factory;runner.STAGE='G21';runner.FIXED_PARENT_CADENCE=True;runner.COMPACT_REFERENCE_DIAGNOSTICS=True;runner.Prompts=e1.ProcessPrompts
    raise SystemExit(runner.main())

