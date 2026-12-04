"""Stage G2.2 Three-process Mock: FakeBus + ROS software IMU, zero hardware writes."""
import bootstrap22
from bootstrap22 import STAGE
from adapter22 import StageG22Plan
import argparse, importlib.util, sys
from functools import partial

spec = importlib.util.spec_from_file_location('native_fake_chain', STAGE.parent / 'stage_g/mock_chain.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)

if __name__ == '__main__':
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--shadow-mode', dest='shadow_mode', action='store_true', default=True)
    p.add_argument('--no-shadow-mode', dest='shadow_mode', action='store_false')
    p.add_argument('--weight-b', type=float, default=None)
    p.add_argument('--deadband-vel', type=float, default=None)
    p.add_argument('--return-to-start', action='store_true')
    p.add_argument('--phase-match', action='store_true')
    a, rest = p.parse_known_args()
    sys.argv = [sys.argv[0]] + rest
    
    runner.StageGPlan = partial(
        StageG22Plan,
        shadow_mode=a.shadow_mode,
        weight_b_override=a.weight_b,
        deadband_vel_m_s=a.deadband_vel,
        return_to_start=a.return_to_start,
        phase_match=a.phase_match
    )
    runner.__file__ = __file__
    runner.main()

