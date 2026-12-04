import sys,json,gc
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parents[1];sys.path.insert(0,str(HERE));sys.path.insert(0,str(HERE.parent))
from aggregate_quality import QualityStatistics
from analyze_history import harmonic,lag_correlation

def test_statistics_equal_original_real_data():
    root=HERE.parents[4];path=root/'results/dual_imu_6pus_state_estimation/M1_real_20261126_200236/control/tracking.jsonl'
    expected={};actual=QualityStatistics()
    for line in path.open():
        row=json.loads(line);actual.observe(row);key=row.get('attitude',{}).get('m1_trial');p=row.get('actual_pose_m_rad')
        if key and p is not None:expected.setdefault(key,[]).append(row)
    assert len(actual.rows)==len(expected)
    for key,rows in expected.items():
        summary=actual.rows[key];poses=np.array([r['actual_pose_m_rad'] for r in rows]);assert summary['samples']==len(rows)
        np.testing.assert_array_equal(summary['minimum'],poses.min(0));np.testing.assert_array_equal(summary['maximum'],poses.max(0));assert summary['max_error_m']==max(max(map(abs,r['position_error_steps']))*.000025 for r in rows)
        assert set(summary)=={'samples','minimum','maximum','max_error_m'}

def test_memory_bounded_and_no_input_mutation():
    q=QualityStatistics();row=dict(attitude={'m1_trial':'test'},actual_pose_m_rad=[0.]*6,position_error_steps=[1]*6);old=json.dumps(row)
    for _ in range(20000):q.observe(row)
    assert q.rows['test']['samples']==20000;assert len(q.rows)==1;assert json.dumps(row)==old

def test_known_phase_no_rmse_shift():
    t=np.arange(0,40,.005);d=.005*np.sin(np.pi*t);a=.004*np.sin(np.pi*(t-.3));h=harmonic(t,a);hd=harmonic(t,d)
    assert abs(h['amplitude_m']/hd['amplitude_m']-.8)<1e-10
    assert abs((hd['phase_rad']-h['phase_rad'])/np.pi-.3)<1e-10
    assert abs(lag_correlation(t,d,a)['lag_s']-.3)<1e-8
    assert np.sqrt(np.mean((d-a)**2))>.002

def test_async_perf_and_gc_cleanup(tmp_path):
    import m1_native # local source paths for native module imports
    from pus6_force_control.realtime_diagnostics import RealtimeDiagnostics
    before=list(gc.callbacks);perf=RealtimeDiagnostics(tmp_path,'unit')
    perf.cycle(dict(cycle_start_ns=1,cycle_end_ns=30_000_001,work_end_ns=25_000_001,reference_publish_ns=2,process_cpu_time_ns=3));gc.collect(2);health=perf.close()
    assert health['closed'] and not health['dropped'];assert gc.callbacks==before
    row=json.loads((tmp_path/'unit_cycles.jsonl').read_text().splitlines()[0]);assert row['missed_deadline_count']==1 and row['queue_depth']>=0
    assert any(json.loads(s)['generation']==2 for s in (tmp_path/'unit_gc.jsonl').open())
