"""Only native FakeBus plus isolated ROS software sources, never serial."""
import bootstrap21
from bootstrap21 import STAGE
from adapter21 import StageG21Plan
import argparse,importlib.util,sys
from functools import partial
spec=importlib.util.spec_from_file_location('native_fake_chain',STAGE.parent/'stage_g/mock_chain.py')
runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
if __name__=='__main__':
    p=argparse.ArgumentParser(add_help=False);p.add_argument('--return-to-start',action='store_true');p.add_argument('--phase-match',action='store_true');a,rest=p.parse_known_args();sys.argv=[sys.argv[0]]+rest
    runner.StageGPlan=partial(StageG21Plan,return_to_start=a.return_to_start,phase_match=a.phase_match);runner.__file__=__file__;runner.main()

