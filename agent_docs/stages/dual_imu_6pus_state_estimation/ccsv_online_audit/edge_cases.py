"""Deterministic software reproducers for the unmodified CCSV-Online-1 core."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'ccsv_online'))
import bootstrap_online
import numpy as np
from scipy.optimize import lsq_linear
import yaml
from online_estimator import CcsvOnlineEstimator, _AnchorSnap
from ccsv_fusion import ChannelCredibility

NS = 1_000_000_000
MS = 1_000_000
CAL = json.loads(bootstrap_online.DEFAULT_CALIBRATION.read_text())
GEO = yaml.safe_load(bootstrap_online.DEFAULT_GEOMETRY.read_text())


def new():
    return CcsvOnlineEstimator(CAL,GEO)


def t(offset_ms):
    return NS + int(1e6*offset_ms)


def sensor(est, side, at, bad=None):
    c=est.cal.C_B_IB if side=='B' else est.cal.C_P_IP
    gyro=np.array(CAL['biases']['gyro_bias_'+side])
    accel=c.T@np.array([0.,0.,9.81])+CAL['biases']['accel_bias_'+side]
    if bad is not None:
        gyro[0]=bad
    return est.on_imu(side,at,gyro,accel)


def batch(at, seq, rx=None, steps=None, faults=None):
    return dict(monotonic_ns=at,raw=dict(
        raw_steps=[1000]*6 if steps is None else steps,
        per_axis_rx_done_monotonic_ns=[at-2*MS]*6 if rx is None else rx,
        fault_codes=[0]*6 if faults is None else faults,
        uart_cycle_sequence=seq))


def build(end=160, platform=True):
    est=new()
    for ms in range(0,end+1,5):
        sensor(est,'B',t(ms))
        if platform:
            sensor(est,'P',t(ms))
        if not ms%20:
            est.on_joint_feedback(batch(t(ms),ms//20))
    assert est._anchor is not None
    return est


def ordering():
    est=build()
    before=est._imu_latest['B'][1].copy()
    ns=est._imu_latest['B'][0]
    extra=est.stats['imu_b_in']
    changed=before+np.array([.2,0.,0.])
    est.on_imu('B',ns,changed,est._imu_latest['B'][2])
    assert est.stats['imu_b_in']==extra+1 and np.array_equal(est._imu_latest['B'][1],changed)
    # The strictly older event from that same IMU is separately rejected.
    sensor(est,'B',ns-1)
    assert est.stats['imu_rejected']==1
    ring_before=[x[0] for x in est._imu_ring]
    sensor(est,'P',t(170))
    pkt=sensor(est,'B',t(165))
    assert pkt['imu_stale'] and est._live_cur_ns==t(170)
    assert all(a<b for a,b in zip([x[0] for x in est._imu_ring][:-1],[x[0] for x in est._imu_ring][1:]))
    assert est._live_raw is None

    rep=build()
    prev=rep._anchor.anchor_ns
    last_rx=[int(a.samples[-1][0]*1e9+rep._origin_ns) for a in rep.geo.axes]
    # Use the exact original hardware RX identity and cycle number at a new callback time.
    dup=batch(t(170),8,[t(158)]*6)
    rep.on_joint_feedback(dup)
    assert rep._anchor.anchor_ns==t(170)
    same=rep._anchor.anchor_ns
    anchor_ring_before=len(rep._anchor_ring)
    rep.on_joint_feedback(dup)
    assert rep._anchor.anchor_ns==same and len(rep._anchor_ring)==anchor_ring_before+1
    old=t(50)
    nfuture=sum(x[0]>old for x in rep.verifier._buf)
    rep.on_joint_feedback(batch(old,2))
    assert nfuture>0 and rep._cred.eff_samples>0
    far=build()
    fp=sensor(far,'P',t(1000))
    assert fp is None
    poison=sensor(far,'B',t(165))
    assert poison['imu_stale']
    return dict(equal_same_imu_accepted=True, strict_older_same_imu_rejected=True,
        cross_side_order=dict(output_ms=165,live_cursor_ms=170,emits_stale=True,overwrote_raw=True,
        retained_ring_ordered=True, preprobe_ring_size=len(ring_before)),
        duplicate_joint=dict(old_anchor_ms=(prev-NS)/MS,new_anchor_ms=(same-NS)/MS,
            old_axis_rx_ms=[(x-NS)/MS for x in last_rx],exact_repeated_batch_mints_anchor_again=True),
        out_of_order_joint=dict(callback_ms=50,future_history_rows=nfuture,
                                estimator_effective_samples=float(rep._cred.eff_samples)),
        outlier_future_imu_taints_pair=True)


def cv_contract():
    home=np.array([0.,0.,GEO['geometry']['nominal_height_m']])
    absent=ChannelCredibility(0.,0.,0.,0.,0.,0.,1.,0.,'encoder_hold')
    def run(tail_ms, ready_ms):
        est=new()
        for ms in range(0,151,5):
            sensor(est,'B',t(ms))
            sensor(est,'P',t(ms))
        hold=np.asarray(est.kin.inverse_kinematics(np.r_[home,np.zeros(3)]))
        a=_AnchorSnap(t(0),home,np.eye(3),np.array([0.,0.,.0004]),np.zeros(3),hold,absent)
        obs=est._verify_interval(a,t(ready_ms),np.array([t(20)]+[t(tail_ms)]*5),hold)
        assert obs['scored'][0]['axis']==0
        return obs,hold
    a,hold=run(20,25)
    b,_=run(40,45)
    cut,_=run(130,135)
    assert a['scored'][0]['q_ccsv']!=b['scored'][0]['q_ccsv']
    assert len(cut['scored'])==1 and len(a['scored'])==6
    values=[1e6*(x['scored'][0]['q_ccsv']-hold[0]) for x in (a,b,cut)]
    true_one=abs(values[2])
    assert np.isclose(cut['res_rms_um'],true_one/np.sqrt(6))
    return dict(first_axis_offset_um_same_anchor_rx_and_label=values,
      cases=['all_axes_20ms','axis0_20ms_other_axes_40ms','axis0_20ms_other_axes_130ms_outside_gate'],
      partial_axis_true_rms_um=true_one,partial_axis_reported_rms_um=cut['res_rms_um'])


def faults_and_state():
    est=build(platform=False)
    startup=sensor(est,'B',t(165))
    assert startup['imu_stale'] and np.isinf(startup['imu_age_ms'])
    try:
        json.dumps(startup,allow_nan=False)
    except ValueError as exc:
        json_error=str(exc)
    else:
        raise AssertionError('expected JSON serialization failure')
    # Fresh input returns on both channels, but no new geometry anchor yet.
    sensor(est,'P',t(167))
    pre=sensor(est,'B',t(170))
    assert pre['imu_age_ms']<=5. and pre['imu_stale']
    sensor(est,'P',t(170))
    est.on_joint_feedback(batch(t(180),9))
    post=sensor(est,'B',t(185))
    assert not post['imu_stale']

    good=build()
    for bad in (float('nan'),float('inf')):
        assert sensor(good,'P',t(162),bad) is None
    t_valid=good._imu_latest['P'][0]
    first=sensor(good,'B',t(165))
    assert not first['imu_stale'] and t_valid==t(160)
    # Stop B while Platform remains online.
    packets=[sensor(good,'P',t(x)) for x in range(170,201,5)]
    assert all(p is None for p in packets)

    enc=build()
    invalid=[
        batch(t(180),9,faults=[1,0,0,0,0,0]),
        batch(t(200),10,steps=[float('nan')]+[1000]*5),
        batch(t(220),11,rx=[t(221)]+[t(219)]*5),
        batch(t(240),12,rx=[t(238)]*5),
    ]
    for row in invalid:
        enc.on_joint_feedback(row)
    assert enc.stats['joint_rejected']==4
    for ms in range(165,666,5):
        out=sensor(enc,'B',t(ms))
        sensor(enc,'P',t(ms))
    assert out and out['encoder_age_ms']>500 and not out['imu_stale']
    # Force the already-unbounded path to enter the real IK workspace check.
    enc._anchor=replace(enc._anchor,v0=np.array([2.,0.,0.]))
    try:
        sensor(enc,'B',t(670))
    except Exception as exc:
        ik_error=type(exc).__name__+': '+str(exc)
    else:
        raise AssertionError('expected an unhandled IK failure')

    vel=build()
    vel._anchor=replace(vel._anchor,v0=np.array([0.,0.,.001]))
    vel._live_raw=None
    epoch=vel._anchor.anchor_ns+round(1e9*1.5*vel.cfg.quant_std_m/.001)
    delta=10_000
    p0=vel._emit_state(epoch-delta,30.)
    p1=vel._emit_state(epoch+delta,30.)
    pm=vel._emit_state(epoch,30.)
    finite=(p1['p_BP_m'][2]-p0['p_BP_m'][2])/(2*delta*1e-9)
    assert abs(finite-pm['v_BP_m_s'][2])>4e-4
    return dict(missing_platform_startup=dict(imu_age_ms='Inf',strict_json_exception=json_error,
        weights=[startup[k] for k in ('w_cv','w_rot','w_trans')]),
        recovered_sensor_before_next_joint=dict(age_ms=pre['imu_age_ms'],imu_stale=pre['imu_stale'],
                                               after_anchor_imu_stale=post['imu_stale']),
        nonfinite_rejected=good.stats['imu_rejected'],old_sample_used_after_rejection_ms=first['imu_age_ms'],
        base_missing_output_count=0, partial_and_invalid_joints_rejected=enc.stats['joint_rejected'],
        after_encoder_loss=dict(encoder_age_ms=out['encoder_age_ms'],imu_stale=out['imu_stale'],
           published=True, unhandled_ik_exception_under_extrapolation=ik_error),
        twist=dict(w_cv=pm['w_cv'],v_reported_mm_s=1000*pm['v_BP_m_s'][2],
                   derivative_of_emitted_pose_mm_s=1000*finite,status='CV plus dynamic weight'))


def inherited_statistics():
    est=new()
    warm=est.verifier.verify_at(t(100))
    for k in range(12):
        for _ in range(6):
            est.verifier.observe(t(k*20),0.,-4e-6,-4e-6,-4e-6,-2e-6)
    c=est.verifier.verify_at(t(250))
    assert c.w_trans==1.
    dependent=new()
    for k in range(8):
        d=(k+2)*1e-5
        dependent.verifier.observe(t(k*20),4*d,0.,0.,d,3*d)
    col=dependent.verifier.verify_at(t(180))
    assert col.separability<1e-10 and col.w_trans==0.
    zero=new()
    for k in range(8):
        zero.verifier.observe(t(k*20),0.,0.,0.,0.,0.)
    z=zero.verifier.verify_at(t(180))
    assert z.separability==1. and z.w_rot==1.
    H=np.array([[2.,1.],[1.,2.]])
    mean=np.array([1.4,.4])
    A=np.linalg.cholesky(H).T
    box=lsq_linear(A,A@mean,bounds=(0.,1.),tol=1e-14).x
    return dict(warmup_no_history=vars(warm), repeated_in_quantization_bin=vars(c),
        collinear_schur=vars(col), zero_regressor=vars(z),
        map_box=dict(coordinate_clip=np.clip(mean,0.,1.).tolist(),exact_solution=box.tolist()))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True,type=Path)
    a=p.parse_args()
    if a.out.exists():
        raise FileExistsError(a.out)
    report=dict(ordering=ordering(),cv_contract=cv_contract(),faults_and_state=faults_and_state(),
                inherited_statistics=inherited_statistics())
    bad=sorted({m.split('.')[0] for m in sys.modules}&{'rclpy','serial','pus6_motor_driver'})
    assert not bad
    with a.out.open('x') as f:
        json.dump(dict(report,hardware_write_count=0,imported_hardware_modules=bad),
                  f,ensure_ascii=False,indent=2,allow_nan=False)


if __name__=='__main__':
    main()
