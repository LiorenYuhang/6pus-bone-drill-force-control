"""Offline derivative/IMU comparison on preserved collector events.
All interpolation and centered derivatives here are explicitly noncausal.
"""
import argparse,csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE.parent/'offline_kinematic_baseline'))
from offline_kinematics import Analytical6PusKinematicsBaseline
from alignment import SixAxisAsynchronousAligner
from data_io import load_jsonl,ImuTimeline,channel

def derivatives(t,p,R,valid,half_window_s=.075):
    """Local cubic least squares; never differentiate across invalid/gapped runs."""
    n=len(t);v=np.full((n,3),np.nan);a=v.copy();w=v.copy();alpha=v.copy();segments=[];begin=0
    for i in range(n+1):
        cut=i==n or not valid[i] or (i>0 and t[i]-t[i-1]>.03)
        if cut:
            if i>begin:segments.append((begin,i))
            begin=i+1 if i<n and not valid[i] else i
    for lo,hi in segments:
        for i in range(lo+1,hi-1):
            w[i]=Rotation.from_matrix(R[i+1]@R[i-1].T).as_rotvec()/(t[i+1]-t[i-1]) # spatial omega in B
        for i in range(lo,hi):
            left=max(lo,np.searchsorted(t,t[i]-half_window_s));right=min(hi,np.searchsorted(t,t[i]+half_window_s,side='right'))
            if right-left<7 or t[i]-t[left]<half_window_s*.8 or t[right-1]-t[i]<half_window_s*.8:continue
            tau=t[left:right]-t[i];X=np.column_stack([np.ones(len(tau)),tau,tau**2,tau**3]);c=np.linalg.lstsq(X,p[left:right],rcond=None)[0];v[i]=c[1];a[i]=2*c[2]
            ww=w[left:right];ok=np.isfinite(ww).all(1)
            if ok.sum()>=7:alpha[i]=np.linalg.lstsq(X[ok],ww[ok],rcond=None)[0][1]
    return v,a,w,alpha

def analyze(session,out,max_age_ms=50.):
    session=Path(session);out=Path(out);out.mkdir(parents=True,exist_ok=False);base=Analytical6PusKinematicsBaseline()
    import yaml
    metadata=json.loads((session/'metadata.json').read_text());geometry=metadata['geometry']
    b,bi=load_jsonl(session/'base_imu.jsonl');p,pi=load_jsonl(session/'platform_imu.jsonl');j,ji=load_jsonl(session/'joint_feedback.jsonl');align=SixAxisAsynchronousAligner(j,geometry);bt=ImuTimeline(b);pt=ImuTimeline(p)
    p_stamps=np.array([x['monotonic_ns'] for x in p],dtype=np.int64);stamps=np.array([x['monotonic_ns'] for x in b],dtype=np.int64);times=(stamps-stamps[0])*1e-9;n=len(b);xyz=np.full((n,3),np.nan);rot=np.tile(np.eye(3),(n,1,1));valid=np.zeros(n,bool);poses=np.full((n,6),np.nan);aligned=[];guess=None
    for i,t in enumerate(stamps):
        aligned.append(align.align(int(t),max_age_ns=int(max_age_ms*1e6),method='offline_linear'))
        item=aligned[-1]
        if not item.is_valid:continue
        fk=base.kin.forward_kinematics_with_metrics(item.q_meters,initial_guess=guess)
        if fk.converged:guess=fk.pose;poses[i]=fk.pose;xyz[i]=fk.position_m;rot[i]=fk.rotation_matrix;valid[i]=True
    v,a,w,alpha=derivatives(times,xyz,rot,valid);rows=[]
    for i,(stamp,rawbase) in enumerate(zip(stamps,b)):
        k=int(np.searchsorted(p_stamps,stamp,side='right'))-1;rawplatform=p[k] if k>=0 and stamp-p_stamps[k]<=15_000_000 else None
        row=dict(state_stamp_ns=int(stamp),fk_valid=bool(valid[i]),alignment='offline_linear_NONCAUSAL',derivative='centered 150ms local cubic NONCAUSAL',platform_raw_message_sequence=None if rawplatform is None else rawplatform['sequence'],platform_raw_age_ms=None if rawplatform is None else (int(stamp)-rawplatform['monotonic_ns'])/1e6,mechanical_imu_comparison_valid=False)
        for name,array in [('pose',poses[i]),('v_B_m_s',v[i]),('a_B_m_s2',a[i]),('omega_B_rad_s',w[i]),('alpha_B_rad_s2',alpha[i]),('axis_age_ms',aligned[i].data_ages_ms),('axis_scan_span_ms',aligned[i].source_scan_spans_ms),('axis_left_stamp_ns',aligned[i].left_stamps_ns),('axis_right_stamp_ns',aligned[i].right_stamps_ns),('axis_source_available_ns',aligned[i].source_available_ns),('axis_interpolation_weight',aligned[i].interpolation_weights)]:
            for axis,value in enumerate(array):row[f'{name}_{axis+1}']=float(value) if np.isfinite(value) else None
        imuvalues={}
        for name,source in [('base',rawbase),('platform',rawplatform)]:
            for channel_name in ('angular_velocity','linear_acceleration'):
                values,ok=channel(source,channel_name) if source else (np.full(3,np.nan),False);imuvalues[(name,channel_name)]=(values,ok)
                row[name+'_'+channel_name+'_valid']=ok
                for ax,val in zip('xyz',values):row[name+'_'+channel_name+'_'+ax]=float(val) if ok else None
        rb=bt.orientation(int(stamp));rp=pt.orientation(int(stamp));bg,bok=imuvalues['base','angular_velocity'];pg,pok=imuvalues['platform','angular_velocity']
        rel=None if rb is None or rp is None else rb['R'].T@rp['R']
        rv=None if rel is None else Rotation.from_matrix(rel).as_rotvec();wg=None if rel is None or not (bok and pok) else rel@pg-bg
        for ax in range(3):row[f'uncalibrated_sensor_relative_log_{ax}']=None if rv is None else float(rv[ax]);row[f'uncalibrated_sensor_relative_gyro_{ax}']=None if wg is None else float(wg[ax])
        rows.append(row)
    with (out/'dynamic_comparison.csv').open('x',newline='') as f:
        writer=csv.DictWriter(f,rows[0].keys());writer.writeheader();writer.writerows(rows)
    report=dict(input_session=str(session.resolve()),rows=n,fk_valid=int(valid.sum()),derivative_valid=int(np.isfinite(a).all(1).sum()),read_issues=dict(base=bi,platform=pi,joints=ji),mechanical_imu_agreement='UNAVAILABLE: mounting rotations, manufacturer common world/gravity convention and lever arms uncalibrated',gravity_compensation='not applied to uncalibrated accelerometers; no acceleration integration used as position truth',interpolation='noncausal linear with per-axis source provenance preserved by baseline aligner; CSV contains ages/span',derivative_window_s=.15,max_alignment_age_gap_ms=max_age_ms,hardware_write_count=0)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));return report
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('session');p.add_argument('out');p.add_argument('--max-age-ms',type=float,default=50.);a=p.parse_args();analyze(a.session,a.out,a.max_age_ms)
