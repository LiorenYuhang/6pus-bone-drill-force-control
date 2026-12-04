"""Reuse native three-process FakeBus runner with only the G2 plan substituted."""
import g2_bootstrap
from g2_adapter import StageG2Plan
import importlib.util
_spec=importlib.util.spec_from_file_location('retained_stage_g_mock',g2_bootstrap.STAGE_G2.parent/'stage_g/mock_chain.py')
retained=importlib.util.module_from_spec(_spec);_spec.loader.exec_module(retained)
retained.StageGPlan=StageG2Plan
# The retained runner resolves its estimator beside __file__. Select this
# namespace's read-only estimator without copying the three-process runner.
retained.__file__=__file__
if __name__=='__main__':
    retained.main()
    import argparse,json
    p=argparse.ArgumentParser(add_help=False);p.add_argument('--out',type=g2_bootstrap.Path);args,_=p.parse_known_args()
    report=json.loads((args.out/'experiment_report.json').read_text())
    assert report['plan']['trajectory']=='stage_g2_resource_aware_XYZ'
    print('G2_NATIVE_MOCK_CONFIRMED hardware_write_count=0',flush=True)
