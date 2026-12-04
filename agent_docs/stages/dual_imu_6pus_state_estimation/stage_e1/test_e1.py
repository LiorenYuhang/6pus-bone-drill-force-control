"""Targeted E1 tests: no ROS nodes, serial ports or actuator writes."""
from adapter import *
import pytest
from pus6_force_control.mode3_process_child import validate_imu_timestamps
from scipy.linalg import expm

def test_incremental_closed_form_matches_existing_matrix_exponential():
    b=dict(filter_clock_s=2.,filter_state=np.arange(9).reshape(3,3)*.001,filter_low_rad_s=.9424777960769379,filter_washout_rad_s=.5026548245743669)
    old=IncrementalTranslation(b,[.02,-.01,.005]);new=ExactIncrementalTranslation(b,[.02,-.01,.005])
    for t in [0.,1e-7,.005,.02,.3,3.,25.,100.]:
        packet=dict(b,filter_clock_s=t+2.,stamp_ns=1,R_WB=np.eye(3),omega_B=[0,0,0])
        a=old.get(packet);c=new.get(packet)
        np.testing.assert_allclose(a.p_WB,c.p_WB,atol=1e-14);np.testing.assert_allclose(a.v_WB,c.v_WB,atol=1e-14)

def test_cached_fits_do_not_renew_measurement_timestamps_or_use_future():
    g=Analytical6PusKinematicsBaseline().kin.geometry_config;h=CachedActuatorHistory(g);original=ActuatorHistory(g);epoch=10**12
    for k in range(8):
        q=[1000+k*k]*6;rx=[epoch+k*20_000_000+i*1000 for i in range(6)];h.ingest(q,rx);original.ingest(q,rx)
    a=h.at(epoch+141_000_000);b=original.at(epoch+141_000_000)
    for key in ['q_m','qd_m_s','qdd_m_s2','axis_rx_ns']:np.testing.assert_allclose(a[key],b[key],atol=1e-12)
    count=h.fit_count;c=h.at(epoch+146_000_000);assert h.fit_count==count and c['axis_rx_ns']==a['axis_rx_ns']
    assert max(c['age_s'])>max(a['age_s'])
    early=h.at(epoch+139_000_000);assert max(early['axis_rx_ns'])<epoch+139_000_000
    assert h.at(epoch+400_000_000) is None

def test_fresh_live_imu_cannot_redeem_stale_reference():
    now=1_000_000_000;fresh=dict(sample_ns=now-5_000_000);old=dict(sample_ns=now-101_000_000)
    with pytest.raises(RuntimeError,match='^IMU orientation stale'):validate_imu_timestamps(dict(imu=old,latest_imu=fresh),now,{})
    with pytest.raises(RuntimeError,match='latest IMU'):validate_imu_timestamps(dict(imu=fresh,latest_imu=old),now,{})
    with pytest.raises(RuntimeError):validate_imu_timestamps(dict(imu=dict(sample_ns=now+1)),now,{})
    assert validate_imu_timestamps(dict(imu=fresh),now,{}) is fresh

def test_timed_governor_retains_whole_task_pose_constraints():
    g=TimedCoordinatedReference(np.full(6,.05));p0=g.p.copy()
    for k in range(500):
        p=p0+np.array([.008*np.sin(k*.04),.006*np.sin(k*.054),.003*np.sin(k*.036)])
        R=exp(np.array([.03*np.sin(k*.034),.025*np.sin(k*.043),.02*np.sin(k*.028)]))
        d=g.update(p,R,.02)
        assert max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7
        np.testing.assert_allclose(g.ik(g.p,g.R),d['q'],atol=1e-12)
        assert np.all(d['q']>=g.low) and np.all(d['q']<=g.high)

def test_budget_without_feasible_candidate_stops_instead_of_reusing_old_output():
    g=TimedCoordinatedReference(np.full(6,.05));g.deadline=time.perf_counter_ns()-1;g.budget_exits=0
    with pytest.raises(RuntimeError,match='without a feasible'):
        g.optimize(lambda x:-x[0],np.array([0.]),constraints=dict(type='ineq',fun=lambda x:np.array([-1.]),jac=lambda x:np.array([[0.]])),method='SLSQP',bounds=[(0.,1.)])

def test_all_recorded_e1_feedback_fits_existing_socket_after_compaction():
    import json
    from pus6_force_control.reference_diagnostics import compact_reference_diagnostics
    from pus6_motor_driver.j14_process_uart import socket_pair,send_packet,receive_packets
    path=ROOT/'results/dual_imu_6pus_state_estimation/Stage_E1_real_20261128_01/control/tracking.jsonl'
    if not path.exists():pytest.skip('real E1 corpus not present')
    corpus=[json.loads(line) for line in path.open()]
    snapshot=path.parent/'fault_snapshot.json'
    if snapshot.exists():corpus.append(json.loads(snapshot.read_text())['last_complete_frame'])
    a,b=socket_pair();maximum=0
    try:
        for original in corpus:
            row=dict(original,attitude=compact_reference_diagnostics(original['attitude']))
            packet=dict(type='feedback',epoch=1,cycle_seq=row['uart_cycle_sequence'],positions=row['actual_positions_steps'],currents=row['currents_ma'],faults=row['fault_codes'],
                rx_ns=row['feedback_rx_ns'],motion=row)
            maximum=max(maximum,len(json.dumps(packet,separators=(',',':')).encode()))
            assert send_packet(a,packet)
            received,_=receive_packets(b)
            assert received[0]['motion']['pid']==original['pid']
            assert received[0]['motion']['target_positions_steps']==original['target_positions_steps']
            assert received[0]['motion']['attitude']['imu']['sample_ns']==original['attitude']['imu']['sample_ns']
        assert maximum<12000 # headroom in the unchanged 16384-byte socket
    finally:a.close();b.close()
