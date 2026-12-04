"""Hardware and offline entrypoint for Stage G2.2."""
import bootstrap22
from bootstrap22 import STAGE, ROOT
from adapter22 import StageG22Plan
import run_stage_e1 as e1
import run_stage_e as runner
from pathlib import Path
import argparse, sys, json

if __name__ == '__main__':
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--shadow-mode', dest='shadow_mode', action='store_true', default=True, help='Enable translation shadow mode (default: True)')
    p.add_argument('--no-shadow-mode', dest='shadow_mode', action='store_false', help='Disable shadow mode and actively drive XYZ')
    p.add_argument('--weight-b', type=float, default=None, help='Override Base weight in translation estimator (e.g. 1.0 for Base-only)')
    p.add_argument('--deadband-vel', type=float, default=None, help='Velocity deadband in m/s (e.g. 0.0025)')
    p.add_argument('--deadband-acc', type=float, default=None, help='Acceleration deadband in m/s2')
    p.add_argument('--vmax', type=float, default=None, help='Override max reference velocity in m/s (default: 0.006283 = 6.28 mm/s)')
    p.add_argument('--amax', type=float, default=None, help='Override max reference acceleration in m/s2 (default: 0.019928 = 19.9 mm/s2)')
    p.add_argument('--return-to-start', action='store_true', help='Smooth return to initial relative pose on runout')
    p.add_argument('--phase-match', action='store_true', help='Enable optional causal phase matching')
    p.add_argument('--model', type=Path, default=STAGE.parent / 'stage_g21/execution_model.json')
    
    a, rest = p.parse_known_args()
    sys.argv = [sys.argv[0]] + rest

    def factory(*args, **kwargs):
        parser = argparse.ArgumentParser(add_help=False)
        parser.add_argument('--calibration', type=Path, default=ROOT / 'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json')
        c, _ = parser.parse_known_args()
        calib_data = json.loads(c.calibration.read_text())
        return StageG22Plan(
            *args,
            calibration=calib_data,
            shadow_mode=a.shadow_mode,
            weight_b_override=a.weight_b,
            deadband_vel_m_s=a.deadband_vel,
            deadband_acc_m_s2=a.deadband_acc,
            vmax_m_s=a.vmax,
            amax_m_s2=a.amax,
            model_path=a.model,
            return_to_start=a.return_to_start,
            phase_match=a.phase_match,
            **kwargs
        )

    runner.E = STAGE
    runner.StageEPlan = factory
    runner.STAGE = 'G22'
    runner.FIXED_PARENT_CADENCE = True
    runner.COMPACT_REFERENCE_DIAGNOSTICS = True
    runner.Prompts = e1.ProcessPrompts
    raise SystemExit(runner.main())

