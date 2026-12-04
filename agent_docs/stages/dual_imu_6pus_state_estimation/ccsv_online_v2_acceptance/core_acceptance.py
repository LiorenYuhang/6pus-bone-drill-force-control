"""Deterministic frozen acceptance assertions against the actual Online-1/2 core."""
import argparse
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
RULE = json.loads((HERE/'fixtures/contract.json').read_text())
A = RULE['core']
import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation
import yaml

R = ROOT/'results/dual_imu_6pus_state_estimation'
CAL = json.loads((R/'extrinsic_calibration/dual_imu_extrinsics_20261128_01.json').read_text())
GEO = yaml.safe_load((ROOT/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml').read_text())
MS=1_000_000


def ts(ms):
    return A['epoch_ns']+round(ms*MS)


def verify(ok, detail):
    if not ok:
        raise AssertionError(detail)


class Target:
    """Thin adapter. It never sanitizes failures or supplies missing algorithm behavior."""
    def __init__(self, version):
        self.version=version
        sys.path.insert(0,str(HERE.parent/('ccsv_online' if version==1 else 'ccsv_online_v2')))
        if version==1:
            from online_estimator import CcsvOnlineEstimator as Est, _AnchorSnap as Snap
        else:
            from online_estimator_v2 import CcsvOnlineEstimatorV2 as Est, _AnchorSnapV2 as Snap
        self.estimator,self.snap=Est,Snap

    def new(self):
        if self.version==2:
            return self.estimator(CAL,GEO,imu_max_age_ms=A['imu_timeout_ms'],
                 max_encoder_hold_ms=A['encoder_timeout_ms'],nominal_horizon_s=A['nominal_horizon_ms']/1000.)
        return self.estimator(CAL,GEO,imu_max_age_ms=A['imu_timeout_ms'])

    def gyro(self, est, side, ms, change=0., bad_a=None):
        c=est.cal.C_B_IB if side=='B' else est.cal.C_P_IP
        raw_g=np.array(CAL['biases']['gyro_bias_'+side])+c.T@np.array([change,0.,0.])
        raw_a=c.T@np.array([0.,0.,9.81])+CAL['biases']['accel_bias_'+side]
        if bad_a is not None:
            raw_a[0]=bad_a
        return est.on_imu(side,ts(ms),raw_g,raw_a)

    def build(self,end=160, platform=True):
        est=self.new()
        for n in range(0,end+1,A['imu_period_ms']):
            self.gyro(est,'B',n)
            if platform:
                self.gyro(est,'P',n)
            if n%A['encoder_period_ms']==0:
                est.on_joint_feedback(joint(n,n//A['encoder_period_ms']))
        verify(est._anchor is not None,'positive control: nominal six-axis input did not initialize')
        return est

    def train(self,est,ms,q,hold,cv,rot,iner,axis=0):
        if self.version==2:
            est.verifier.observe(ts(ms),q,hold,cv,rot,iner,axis=axis)
        else:
            est.verifier.observe(ts(ms),q,hold,cv,rot,iner)

    def score_window(self, others_ms):
        est=self.new()
        for ms in range(0,146,5):
            self.gyro(est,'B',ms); self.gyro(est,'P',ms)
        home=np.array([0.,0.,GEO['geometry']['nominal_height_m']])
        v=np.array([0.,0.,.0004])
        hold=np.asarray(est.kin.inverse_kinematics(np.r_[home,np.zeros(3)]))
        cred=est.verifier.verify_at(ts(0),cur_d_cv_rms=0.)
        from dataclasses import replace
        cred=replace(cred,w_rot=0.,w_trans=0.)
        base_args=(ts(0),home,np.eye(3),v,np.zeros(3),hold)
        if self.version==2:
            qnom=np.asarray(est.kin.inverse_kinematics(np.r_[home+v*A['nominal_horizon_ms']/1000.,np.zeros(3)]))
            snap=self.snap(*base_args,float(np.sqrt(np.mean((qnom-hold)**2))),cred)
        else:
            snap=self.snap(*base_args,cred)
        first=A['fixed_cv_first_axis_ms']
        info=est._verify_interval(snap,ts(max(others_ms,first)+5),
                                  np.array([ts(first)]+[ts(others_ms)]*5),hold)
        verify(info is not None and info['scored'][0]['axis']==0,'missing first-axis comparison')
        return info


def joint(ready,seq,rx=None,steps=None,faults=None):
    return dict(monotonic_ns=ts(ready),raw=dict(uart_cycle_sequence=seq,
       raw_steps=[1000]*6 if steps is None else steps,
       fault_codes=[0]*6 if faults is None else faults,
       per_axis_rx_done_monotonic_ns=[ts(ready-2)]*6 if rx is None else rx))


def history(est):
    return (est._anchor.anchor_ns,len(est._anchor_ring),est.stats['verified_batches'],
            est.stats['verified_axes'],len(est.verifier._buf),est._cred.w_cv,est._cred.w_rot,est._cred.w_trans)


def packet_contract(packet):
    verify(packet is not None,'no output or explicit degraded packet')
    json.dumps(packet,allow_nan=False)
    verify(packet.get('hardware_write_count')==0,'hardware_write_count must be zero')
    w=[packet.get(k) for k in ('w_cv','w_rot','w_trans')]
    verify(all(isinstance(x,(int,float)) and 0<=x<=1 for x in w),f'invalid weights {w}')


def exact_duplicate(target):
    est=target.build()
    before=history(est)
    est.on_joint_feedback(joint(160,8))
    verify(history(est)==before,'identical joint packet mutated anchor or evidence')
    return dict(anchor_ms=160)


def restamped_duplicate(target):
    est=target.build()
    before=history(est)
    for ready in (170,175):
        est.on_joint_feedback(joint(ready,8,rx=[ts(158)]*6,steps=[1001]*6))
        verify(history(est)==before,'repackaged same UART cycle/RX created a new anchor')
    return dict(mutations=0)


def past_batch(target):
    est=target.build()
    before=history(est)
    frozen=vars(est._cred).copy()
    est.on_joint_feedback(joint(50,2))
    verify(history(est)==before and vars(est._cred)==frozen,'old ready blurred existing causal history')
    est.on_joint_feedback(joint(175,3,rx=[ts(58)]*6))
    verify(history(est)==before and vars(est._cred)==frozen,'old source repackaged at newer ready mutated state')
    return dict(future_rows_applied=0)


def expired_batch(target):
    est=target.build()
    before=history(est)
    est.on_joint_feedback(joint(501,9,rx=[ts(181)]*6))
    verify(history(est)==before,'out-of-age encoder feedback refreshed anchor or evidence')
    return dict(anchor_ms=160,oldest_new_rx_age_ms=320)


def future_imu(target):
    est=target.build()
    target.gyro(est,'P',1000,.3)
    b=target.gyro(est,'B',165)
    verify(b and b.get('imu_stale') is False,'future IMU poisoned a still-fresh actual pair')
    target.gyro(est,'P',166)
    verify(est._imu_latest['P'][0]==ts(166),'normal IMU cannot recover until time catches the outlier')
    return dict(accepted_recovery_ms=166)


def equal_imu(target):
    est=target.build()
    before=est._imu_latest['B'][1].copy()
    target.gyro(est,'B',160,.5)
    target.gyro(est,'B',159,.5)
    verify(np.array_equal(before,est._imu_latest['B'][1]),'duplicate or older IMU overwrote retained input')
    return dict(retained=True)


def cross_stream(target):
    est=target.build()
    target.gyro(est,'P',170,.25)
    before=est._live_raw
    pkt=target.gyro(est,'B',165)
    verify((pkt is None or pkt['stamp_ns']>=ts(170)) and est._live_cur_ns>=ts(170) and
           (before is None or est._live_raw is not None),'older cross-stream event backdated output or erased input')
    return dict(cursor_ns=int(est._live_cur_ns))


def cv_fixed_axes(target):
    rows=[target.score_window(ms) for ms in A['fixed_cv_other_axes_ms']]
    vals=[r['scored'][0]['q_ccsv'] for r in rows]
    verify(np.ptp(vals)<=A['numeric_atol_m'],f'future other-axis inclusion changed first-axis prediction {vals}')
    return dict(first_axis_prediction_m=vals)


def partial_metric(target):
    info=target.score_window(130)
    errors=np.array([r['actual']-r['q_ccsv'] for r in info['scored']])
    expected=float(1e6*np.sqrt(np.mean(errors**2)))
    verify(len(errors)==1 and abs(expected-info['res_rms_um'])<1e-7,
           f'valid-axis RMS {expected:.9g} vs displayed {info["res_rms_um"]:.9g} µm')
    return dict(valid_axes=len(errors),rms_um=expected)


def invalid_packets(target):
    est=target.build()
    old=est._imu_latest['P'][0]
    for n,bad in ((161,float('nan')),(162,float('inf'))):
        verify(target.gyro(est,'P',n,bad_a=bad) is None,'invalid IMU was used')
    verify(est._imu_latest['P'][0]==old,'NaN/Inf refreshed source age')
    for n,ev in ((170,joint(170,9,steps=[float('nan')]+[1000]*5)),
                 (175,joint(175,10,faults=[1,0,0,0,0,0])),
                 (180,joint(180,11,rx=[ts(181)]+[ts(179)]*5)),
                 (185,joint(185,12,rx=[ts(183)]*5))):
        est.on_joint_feedback(ev)
        verify(est._anchor.anchor_ns==ts(160), f'invalid joint updated trusted anchor at {n}')
    return dict(retained_anchor_ms=160)


def malformed_timestamp(target):
    est=target.build()
    last=history(est)
    for n,bad in ((170,float('inf')),(180,float('nan'))):
        est.on_joint_feedback(joint(n,9,rx=[bad]+[ts(n-2)]*5))
        verify(history(est)==last,'malformed timestamp entered geometry or verifier')
    return dict(exceptions=0)


def missing_start(target):
    est=target.build(platform=False)
    pkt=target.gyro(est,'B',165)
    packet_contract(pkt)
    verify(pkt.get('imu_stale') and pkt['w_rot']==0 and pkt['w_trans']==0,'unavailable IMU used in startup')
    return dict(mode=pkt['mode'],age_ms=pkt['imu_age_ms'])


def platform_only(target):
    est=target.build()
    pkt=None
    for ms in range(165,221,5):
        item=target.gyro(est,'P',ms)
        if item is not None:
            pkt=item
    packet_contract(pkt)
    verify(pkt.get('imu_stale') is True and pkt['w_rot']==pkt['w_trans']==0,
           'lost Base should have finite degraded output without inertia')
    return dict(mode=pkt['mode'])


def both_lost(target):
    est=target.build()
    verify(hasattr(est,'on_watchdog_tick'),'no watchdog API for both IMUs absent')
    packets=[est.on_watchdog_tick(ts(ms)) for ms in (170,180,190,200,210)]
    valid=[p for p in packets if p is not None]
    verify(bool(valid),'no loss notification within 50 ms')
    first=valid[0]
    packet_contract(first)
    verify(first.get('imu_stale') and first['w_rot']==first['w_trans']==0,'watchdog not degraded')
    return dict(first_timeout_packet_ms=(first['stamp_ns']-ts(160))/MS)


def encoder_timeout(target):
    est=target.build()
    anchor=est._anchor.p0.copy()
    for ms in range(165,501,5):
        packet=target.gyro(est,'B',ms)
        target.gyro(est,'P',ms)
    packet_contract(packet)
    verify(packet.get('encoder_stale') is True,'old geometry still published as valid')
    verify(all(packet[k]==0 for k in ('w_rot','w_trans','w_cv')) and
           np.allclose(packet['p_BP_m'],anchor,rtol=0,atol=A['numeric_atol_m']),
           'expired anchor amplified propagation instead of holding')
    return dict(age_ms=packet['encoder_age_ms'],mode=packet['mode'])


def recover(target):
    est=target.build(platform=False)
    for ms in range(165,211,5):
        target.gyro(est,'P',ms)
        p=target.gyro(est,'B',ms)
        if ms%20==0:
            est.on_joint_feedback(joint(ms,ms//20))
        if p is not None and p.get('imu_stale') is False:
            packet_contract(p)
            verify(ms-165<=A['maximum_recovery_ms'],'recovery too late')
            return dict(ms_after_pair=ms-165)
    raise AssertionError('fresh paired input and new encoder batch never recovered')


def ik_fallback(target):
    from unittest.mock import patch
    est=target.build()
    target.gyro(est,'P',165,.2)
    with patch.object(est.kin,'inverse_kinematics',side_effect=ValueError('fixture IK failure')):
        pkt=target.gyro(est,'B',170)
    packet_contract(pkt)
    anchor=est._anchor
    flagged=pkt.get('ik_valid') is False or pkt.get('state_valid') is False or 'degraded' in pkt['mode']
    p_held=np.allclose(pkt['p_BP_m'],anchor.p0,rtol=0,atol=A['numeric_atol_m'])
    r_held=np.allclose(Rotation.from_quat(pkt['quat_BP_xyzw']).as_matrix(),anchor.R0,rtol=0,atol=1e-8)
    q_held=np.allclose(pkt['q_pred_m'],anchor.q_hold,rtol=0,atol=A['numeric_atol_m'])
    verify(flagged or (p_held and r_held and q_held and all(pkt[w]==0 for w in ('w_cv','w_rot','w_trans'))),
           f'IK fallback published unflagged pose/joint discrepancy in {pkt["mode"]}')
    return dict(mode=pkt['mode'],explicitly_invalid=flagged)


def quantization(target,profile):
    spec=RULE['quantization']
    est=target.new()
    for b in range(spec['batches']):
        for axis in range(6):
            if profile=='audit':
                q=0.; err,corrected=spec['audit_static_error_um']
            elif profile=='distinct':
                q=.05+spec['distinct_fixed_axis_offset_steps'][axis]*spec['encoder_step_um']*1e-6
                err,corrected=spec['distinct_static_error_um']
            else:
                q=.05+b*spec['encoder_step_um']*1e-6
                err=b*spec['encoder_step_um'];corrected=0.
            qh=q-err*1e-6
            target.train(est,b*spec['batch_period_ms'],q,qh,qh,qh,q-corrected*1e-6,axis)
    c=est.verifier.verify_at(ts(250),cur_d_cv_rms=0.)
    if profile=='cross_grid':
        verify(c.w_trans>=spec['minimum_cross_grid_weight'],'positive control: genuine cross-grid motion never admitted')
    else:
        verify(c.w_trans<=spec['maximum_rejected_weight'],f'static per-axis codes admitted translation, w_trans={c.w_trans:.6g}')
    return dict(w_trans=c.w_trans,f=c.f_trans_orth)


def warmup_label(target):
    est=target.build(end=40)
    c=est.verifier.verify_at(ts(41),cur_d_cv_rms=0.)
    verify('verified' not in c.mode,f'cold prior marked {c.mode!r}')
    target.gyro(est,'P',45,.1)
    pkt=target.gyro(est,'B',50)
    packet_contract(pkt)
    angle=float(np.linalg.norm(Rotation.from_quat(pkt['quat_BP_xyzw']).as_rotvec()))
    hold=pkt.get('mode') in ('warmup_hold','encoder_hold','degraded_encoder_hold','degraded_encoder_stale')
    verify(not hold or angle<=1e-8 or pkt.get('rot_state')=='provisional',
           f'hold mode {pkt["mode"]} used a rotating prior; measured angle={angle:.6g} rad')
    verify('verified' not in pkt['mode'],'published warmup as verified')
    return dict(mode=pkt['mode'],angle_rad=angle)


def applied_weights(target):
    from dataclasses import replace
    est=target.build()
    verify(target.version==2,'no V2 per-frame weight synthesis interface')
    anchor=est._anchor
    est._anchor=replace(anchor,v0=np.array([0.,0.,.004]),nu0=np.array([0.,0.,.1]))
    est._reset_live_from_anchor(est._anchor)
    est._cred=replace(est._cred,w_rot=.6,w_trans=.2,verified_batches=5,mode='dual_inertial_verified')
    target.gyro(est,'P',165,.2)
    pkt=target.gyro(est,'B',185)
    packet_contract(pkt)
    from model import pose
    a=est._anchor
    w_cv,w_rot,w_trans=(pkt[k] for k in ('w_cv','w_rot','w_trans'))
    verify(0<w_cv<1 and w_rot==.6 and w_trans==.2,'fixture did not activate three channels')
    accel_pos,_=pose(est._live_state,est.cal)
    expected_p=a.p0+w_cv*.025*a.v0+w_trans*(accel_pos-(a.p0+.025*a.v0))
    cv_rot=Rotation.from_rotvec(.025*a.nu0).as_matrix()@a.R0
    d_cv=Rotation.from_matrix(cv_rot@a.R0.T).as_rotvec()
    d_gyro=Rotation.from_matrix(est._live_rot_d@cv_rot.T).as_rotvec()
    expected_R=(Rotation.from_rotvec(w_rot*d_gyro).as_matrix()@
                Rotation.from_rotvec(w_cv*d_cv).as_matrix()@a.R0)
    verify(np.allclose(pkt['p_BP_m'],expected_p,rtol=0,atol=A['numeric_atol_m']) and
           np.allclose(Rotation.from_quat(pkt['quat_BP_xyzw']).as_matrix(),expected_R,rtol=0,atol=1e-8),
           'published weights do not reproduce the applied pose')
    expected_q=est.kin.inverse_kinematics(np.r_[expected_p,Rotation.from_matrix(expected_R).as_euler('xyz')])
    verify(np.allclose(pkt['q_pred_m'],expected_q,rtol=0,atol=A['numeric_atol_m']),
           'published q is inconsistent with applied pose')
    return dict(mode=pkt['mode'],w_cv=w_cv,w_rot=w_rot,w_trans=w_trans)


def exact_box(target):
    verify(target.version==2,'no exposed box-constrained solver in Online-1')
    from ccsv_verifier_v2 import solve_2x2_box_qp as solve
    spec=RULE['map']
    H0=np.array(spec['boundary_hessian'],float)
    h0=H0@np.array(spec['boundary_unconstrained'])
    rng=np.random.default_rng(spec['seed'])
    cases=[(H0,h0)]
    for k in range(spec['random_valid_cases']):
        x=rng.normal(size=(2,2))
        h=x.T@x+np.eye(2)*.1
        h*=10.**int(rng.integers(-10,3))
        cases.append((h,h@rng.uniform(-1,2,2)))
    worst=0.
    for H,b in cases:
        u,v,_,ok=solve(H[0,0],H[0,1],H[1,1],*b)
        scale=np.max(np.abs(H))
        L=np.linalg.cholesky(H/scale).T
        ref=lsq_linear(L,np.linalg.solve(L.T,b/scale),bounds=(0.,1.),tol=1e-13).x
        w=np.array([u,v])
        error=float(np.max(np.abs(w-ref)))
        diff=float((.5*(w@H@w-ref@H@ref)-b@(w-ref))/scale)
        verify(ok and np.all((0<=w)&(w<=1)) and error<=spec['solution_atol'] and
               diff<=spec['normalized_objective_atol'],f'box solver differs from independent constrained oracle: {w}, {ref}')
        worst=max(error,worst)
    verify(np.allclose(solve(2.,1.,2.,*h0)[:2],spec['boundary_constrained'],rtol=0,atol=1e-10),'boundary fixture failed')
    return dict(valid_cases=len(cases),max_coordinate_delta=worst)


def degenerate_map(target):
    verify(target.version==2,'no exposed box-constrained solver in Online-1')
    from ccsv_verifier_v2 import solve_2x2_box_qp as solve
    verify(all(not solve(a,b,c,r,s)[3] for a,b,c,r,s in
               [(1.,1.,1.,1.,1.),(1.,2.,1.,1.,1.),(1.,0.,1e-9,1.,1.),(float('nan'),0.,1.,1.,1.)]),
           'degenerate/nonfinite solver falsely accepted')
    est=target.new()
    for k in range(12):
        d=(k+1)*25e-6
        target.train(est,20*k,4*d,0.,0.,d,3*d)
    c=est.verifier.verify_at(ts(250),cur_d_cv_rms=0.)
    verify(c.w_trans<1e-12 and c.separability<1e-8,'collinear rotation/translation incorrectly admits translation')
    return dict(collinear_w_trans=c.w_trans)


CASES={
 'A01_clean_positive':lambda t: dict(anchor=t.build()._anchor.anchor_ns),
 'A01_exact_dup':exact_duplicate,'A01_retimed_dup':restamped_duplicate,'A01_ooo_batch':past_batch,
 'A01_expired_batch':expired_batch,'A01_imu_dup':equal_imu,'A01_imu_future':future_imu,
 'A01_cross_order':cross_stream,'A01_fixed_cv':cv_fixed_axes,'A01_partial_rms':partial_metric,
 'A02_invalid_fields':invalid_packets,'A02_malformed_stamp':malformed_timestamp,
 'A02_missing_start':missing_start,'A02_base_loss':platform_only,'A02_both_imu_loss':both_lost,
 'A02_encoder_timeout':encoder_timeout,'A02_recover':recover,'A02_ik_fallback':ik_fallback,
 'A03_audit_static':lambda t:quantization(t,'audit'),'A03_fixed_mixed_axes':lambda t:quantization(t,'distinct'),
 'A03_real_cross_grid':lambda t:quantization(t,'cross_grid'),
 'A04_warmup':warmup_label,'A04_applied_weights':applied_weights,
 'A05_exact_box':exact_box,'A05_degenerate':degenerate_map,
}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--version',type=int,choices=(1,2),default=2)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--only',nargs='+',choices=CASES)
    a=p.parse_args()
    if a.out.exists():
        raise FileExistsError(a.out)
    target=Target(a.version)
    results={}
    for name in a.only or CASES:
        try:
            results[name]=dict(status='PASS',detail=CASES[name](target))
        except (AssertionError,ValueError,TypeError,OverflowError,ArithmeticError,AttributeError) as exc:
            results[name]=dict(status='FAIL',detail=f'{type(exc).__name__}: {exc}')
        print(name,results[name]['status'],results[name]['detail'])
    bad=sorted({m.split('.')[0] for m in sys.modules}&{'rclpy','serial','pus6_motor_driver'})
    assert not bad
    n=sum(x['status']=='PASS' for x in results.values())
    with a.out.open('x') as f:
        json.dump(dict(version=a.version,results=results,passed=n,total=len(results),
                       hardware_write_count=0,imported_hardware_modules=bad),f,ensure_ascii=False,indent=2,allow_nan=False)
    return int(n!=len(results))


if __name__=='__main__':
    raise SystemExit(main())
