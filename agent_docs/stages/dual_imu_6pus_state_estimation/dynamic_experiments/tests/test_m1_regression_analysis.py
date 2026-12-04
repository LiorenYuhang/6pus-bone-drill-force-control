import importlib.util
import json
from pathlib import Path

import numpy as np

spec=importlib.util.spec_from_file_location('regression',Path(__file__).resolve().parents[1]/'analyze_m1_regression.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def test_distribution_strict_thresholds_and_median():
    s=module.distribution([20,21,40,41,100,101,np.nan])
    assert s['n']==6 and s['p50']==40.5
    assert (s['over20'],s['over40'],s['over100'])==(5,3,1)


def test_tracking_preserves_lag_in_rmse():
    t=np.arange(0,60,.02);d=.005*np.sin(np.pi*t);a=.004*np.sin(np.pi*(t-.3))
    rows=[dict(target_timestamp_ns=int(1e12+i*2e7),
               attitude={'m1_trial_elapsed_s':float(tt)},
               target_pose_m_rad=[float(dd)]*6,actual_pose_m_rad=[float(aa)]*6)
          for i,(tt,dd,aa) in enumerate(zip(t,d,a))]
    result=module.tracking(rows,0);steady=result['steady_5_to_55s']
    assert result['completed_duration']
    assert abs(steady['amplitude_ratio']-.8)<1e-10
    assert abs(steady['phase_equivalent_lag_ms']-300)<1e-8
    assert steady['rmse_mm']>2


def test_feedback_fields_and_sequence_gaps(tmp_path):
    rows=[dict(raw=dict(raw_steps=[1000]*6,currents_ma=[3]*6,forces_g_raw=[-2]*6,
        temperatures_c=[24]*6,fault_codes=[0]*6,force_valid=[True]*6,
        uart_cycle_sequence=seq,per_axis_rx_done_monotonic_ns=list(range(0,6000000,1000000)),
        source='REAL_HARDWARE')) for seq in [1,2,4]]
    path=tmp_path/'joint_feedback.jsonl';path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    result=module.feedback_quality(path)
    assert result['uart_sequence_gaps']==1 and result['nonzero_fault_messages']==0
    assert result['temperatures_c']['maximum']==[24]*6
    assert result['rx_scan_span_ms']['max']==5
