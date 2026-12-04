"""Check recorded software outcomes, preserving failed Mock outcomes explicitly."""
import g2_bootstrap
from validate_g1 import check_mock
from replay_g2 import rows
from reuse_c import *
import argparse

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();out=a.root/'validation';out.mkdir(parents=True,exist_ok=False);mocks=[]
    for name in ['mock','mock_domain121']:
        directory=a.root/name
        if not directory.exists():continue
        report=json.loads((directory/'experiment_report.json').read_text())
        if report['outcome']=='motion_complete':
            result=check_mock(directory.resolve());result.update(status='passed_native_4s_hold_and_exit')
            raw=next((directory/'raw').glob('*/summary.json'));result['raw_collector_summary']=json.loads(raw.read_text())
        else:
            bridge=rows(directory/'control/bridge_lifecycle.jsonl')[-1]
            result=dict(status='FAILED',outcome=report['outcome'],error=report['error'],cycles=report['control_cycles'],
                mode0_all=report['all_mode0_exit_confirmed'],serial_closed=report['serial_closed'],
                anchors_all=all(r['anchor_confirmed'] and r['observation_confirmed'] for r in report['terminal_recovery']['axes']),
                max_bridge_feedback_gap_ms=bridge.get('max_feedback_gap_ms'),bridge_max_ipc_age_ms=bridge.get('max_ipc_age_ms'),hardware_write_count=report['hardware_write_count'])
        assert report['hardware_write_count']==0
        mocks.append(dict(name=name,**result))
    replay=json.loads((a.root/'replay/metrics.json').read_text());runtime=json.loads((a.root/'runtime_replay/metrics.json').read_text()) if (a.root/'runtime_replay/metrics.json').exists() else None
    assert all(m['complete'] and m['future_source_uses']==0 for m in replay)
    assert all(m['vmax_mm_s']<=6.283001 and m['amax_mm_s2']<=19.9281 for m in replay)
    save(out/'software_summary.json',dict(reference_replay_cases=len(replay),reference_replay_cycles=sum(m['cycles'] for m in replay),all_reference_replays_completed=True,
         all_reference_bounds_checked=True,future_uses=sum(m['future_source_uses'] for m in replay),mocks=mocks,runtime_replay=runtime,
         hardware_write_count=0,production_hardware_performance_verified=False,release_scope='experimental G2, partial gains and regressions retained; not universal XYZ/attitude PASS'))
    print(json.dumps(serializable(mocks),indent=2))
if __name__=='__main__':main()
