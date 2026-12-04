"""Split retained M1 events by native executed reference and analyze real data.
No hardware, parameter fitting, or accelerometer position integration.
"""
import argparse,csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from analyze_dynamic import analyze
from timing_evidence import analyze as timing_analyze
sys.path.insert(0,str(HERE.parent/'offline_kinematic_baseline'))
from data_io import load_jsonl,channel,ImuTimeline
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def rate(rows,key='monotonic_ns'):
    t=np.array([x[key] for x in rows],dtype=np.int64)
    if len(t)<2:return None
    dt=np.diff(t);return dict(count=len(t),hz=float((len(t)-1)*1e9/(t[-1]-t[0])),max_gap_ms=float(max(dt)/1e6),p95_gap_ms=float(np.percentile(dt,95)/1e6))
def harmonic(t,y):
    t=np.asarray(t);y=np.asarray(y);valid=np.isfinite(y)
    if valid.sum()<10:return None
    X=np.column_stack((np.ones(len(t)),t,np.sin(np.pi*t),np.cos(np.pi*t)));c=np.linalg.lstsq(X[valid],y[valid],rcond=None)[0];res=y[valid]-X[valid]@c
    return dict(amplitude=float(np.hypot(c[2],c[3])),phase_rad=float(np.arctan2(c[3],c[2])),residual_rms=float(np.sqrt(np.mean(res**2))))
def plot3(out,name,t,values,ylabel,labels=('x','y','z')):
    fig,ax=plt.subplots(figsize=(11,4));ax.plot(t,values,lw=.7);ax.legend(labels);ax.set_xlabel('Host monotonic elapsed s');ax.set_ylabel(ylabel);fig.tight_layout();fig.savefig(out/name);plt.close(fig)
def main(run,suffix=""):
    run=Path(run);out=run/('analysis'+suffix);out.mkdir(exist_ok=False)
    source=next((run/'raw').glob('*/metadata.json')).parent;meta=json.loads((source/'metadata.json').read_text());streams={k:load_jsonl(source/(k+'.jsonl'))[0] for k in ('base_imu','platform_imu','joint_feedback')}
    tracking=[json.loads(x) for x in (run/'control/tracking.jsonl').open()];tracking=[r for r in tracking if r.get('actual_pose_m_rad') is not None]
    overall=dict(run=str(run.resolve()),native_report=json.loads((run/'experiment_report.json').read_text()),rates={k:rate(v) for k,v in streams.items()},timing=timing_analyze(run/'control/tracking.jsonl'),trials={},independent_accuracy='NOT_VALIDATED: no independent external measurement',calibration='CAD nominal geometry; IMU mounting transforms and device sample times unavailable')
    (out/'timing.json').write_text(json.dumps(overall['timing'],indent=2))
    for ident in ['M1-A-X','M1-A-Y','M1-A-Z','M1-B-X','M1-B-Y','M1-B-Z']:
        rows=[r for r in tracking if r.get('attitude',{}).get('m1_trial')==ident]
        if not rows:overall['trials'][ident]=dict(status='NOT_EXECUTED');continue
        trial=run/('trials'+suffix)/ident;trial.mkdir(parents=True,exist_ok=False);results=trial/'analysis';results.mkdir()
        lo=min(r['target_timestamp_ns'] for r in rows);hi=max(r['target_timestamp_ns'] for r in rows);pad=500_000_000
        tm=dict(meta,parent_session=str(source.resolve()),trial_id=ident,interval_monotonic_ns=[lo,hi],padding_ns=pad,source='unmodified event copies from continuous master recording')
        (trial/'metadata.json').write_text(json.dumps(tm,indent=2));(trial/'tracking.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        raw={}
        for stream,data in streams.items():
            raw[stream]=[r for r in data if lo-pad<=r['monotonic_ns']<=hi+pad];(trial/(stream+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in raw[stream]))
        t=(np.array([r['target_timestamp_ns'] for r in rows],dtype=np.int64)-lo)*1e-9;target=np.array([r['target_pose_m_rad'] for r in rows]);actual=np.array([r['actual_pose_m_rad'] for r in rows]);axis='XYZ'.index(ident[-1]);error=actual[:,:3]-target[:,:3];x=actual[:,axis]-actual[0,axis];d=target[:,axis]-target[0,axis];h=harmonic(t,x);hd=harmonic(t,d)
        lag=None if h is None or hd is None else float(np.arctan2(np.sin(hd['phase_rad']-h['phase_rad']),np.cos(hd['phase_rad']-h['phase_rad']))/np.pi)
        diag=dict(status='RECORDED',tracking_samples=len(rows),covered_s=float(t[-1]),expected_duration_s=10 if '-A-' in ident else 60,xyz_peak_to_peak_m=np.ptp(actual[:,:3],axis=0).tolist(),target_axis_peak_to_peak_m=float(np.ptp(target[:,axis])),axis_tracking_rmse_m=float(np.sqrt(np.mean(error[:,axis]**2))),xyz_tracking_rmse_m=np.sqrt(np.mean(error**2,axis=0)).tolist(),max_joint_tracking_error_steps=float(max(max(map(abs,r['position_error_steps'])) for r in rows)),raw_steps_peak_to_peak=np.ptp([r['actual_positions_steps'] for r in rows],axis=0).tolist(),actual_harmonic=h,target_harmonic=hd,closed_loop_phase_lag_s=lag,phase_semantics='0.5Hz target-to-FK phase: controller+mechanics+timing, NOT isolated IMU/device delay',rates={k:rate(v) for k,v in raw.items()},imu={})
        fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True);ax[0].plot(t,(target[:,axis]-target[0,axis])*1000,label='Executed target');ax[0].plot(t,x*1000,label='FK');ax[0].legend();ax[0].set_ylabel(ident[-1]+' delta mm');ax[1].plot(t,error[:,axis]*1000);ax[1].set_ylabel('FK-target mm');ax[1].set_xlabel('Control monotonic elapsed s');fig.tight_layout();fig.savefig(results/'position_tracking.png');plt.close(fig)
        plot3(results,'six_axis_steps.png',t,np.array([r['actual_positions_steps'] for r in rows]),'raw steps',tuple('ID'+str(i) for i in range(1,7)))
        for sensor in ('base_imu','platform_imu'):
            entries=raw[sensor];tt=(np.array([r['monotonic_ns'] for r in entries],dtype=np.int64)-lo)*1e-9
            diag['imu'][sensor]={}
            for chan in ('angular_velocity','linear_acceleration'):
                vals=[]
                for r in entries:
                    val,ok=channel(r,chan);vals.append(val if ok else [np.nan]*3)
                vals=np.array(vals);plot3(results,sensor+'_'+chan+'.png',tt,vals,'rad/s' if chan=='angular_velocity' else 'm/s^2 (raw, uncompensated)')
                diag['imu'][sensor][chan]=dict(valid_samples=int(np.isfinite(vals).all(1).sum()),harmonic_0_5hz_per_sensor_axis=[harmonic(tt,vals[:,i]) for i in range(3)])
        b=ImuTimeline(raw['base_imu']);p=ImuTimeline(raw['platform_imu']);rels=[];ts=[]
        for stamp in b.channels['orientation'][0]:
            br=b.orientation(int(stamp));pr=p.orientation(int(stamp))
            if br is not None and pr is not None:ts.append(int(stamp));rels.append(br['R'].T@pr['R'])
        if rels:
            rels=np.array(rels);dr=Rotation.from_matrix(np.array([rels[0].T@R for R in rels])).as_rotvec();tq=(np.array(ts,dtype=np.int64)-lo)*1e-9;fr=Rotation.from_euler('xyz',actual[:,3:]).as_matrix();df=Rotation.from_matrix(np.array([fr[0].T@R for R in fr])).as_rotvec()
            fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True);ax[0].plot(tq,np.rad2deg(dr));ax[0].set_ylabel('Sensor relative delta deg');ax[1].plot(t,np.rad2deg(df));ax[1].set_ylabel('FK relative delta deg');ax[1].set_xlabel('Host monotonic elapsed s');fig.tight_layout();fig.savefig(results/'relative_attitude.png');plt.close(fig)
            diag['sensor_relative_orientation']=dict(samples=len(ts),initial_R_IB_IP=rels[0].tolist(),fluctuation_peak_to_peak_deg=np.ptp(np.rad2deg(dr),axis=0).tolist(),fk_fluctuation_peak_to_peak_deg=np.ptp(np.rad2deg(df),axis=0).tolist(),mechanical_agreement='UNAVAILABLE: no mounting/world frame calibration; axes not assumed identical')
        deriv=analyze(trial,results/'derivatives');diag['derivatives']=deriv
        data=np.genfromtxt(results/'derivatives/dynamic_comparison.csv',delimiter=',',names=True,dtype=float,encoding='utf-8',invalid_raise=False) if False else None
        # csv reader avoids coercing textual validity/alignment columns.
        csvrows=list(csv.DictReader((results/'derivatives/dynamic_comparison.csv').open()));td=np.array([int(r['state_stamp_ns'])-lo for r in csvrows])*1e-9
        for prefix,file,label in [('v_B_m_s','fk_linear_velocity.png','FK m/s'),('a_B_m_s2','fk_linear_acceleration.png','FK m/s^2'),('omega_B_rad_s','fk_angular_velocity.png','FK rad/s'),('alpha_B_rad_s2','fk_angular_acceleration.png','FK rad/s^2')]:
            v=np.array([[float(r[f'{prefix}_{i}']) if r[f'{prefix}_{i}'] else np.nan for i in range(1,4)] for r in csvrows]);plot3(results,file,td,v,label)
        diag['native_control_hz']=(len(t)-1)/t[-1] if t[-1]>0 else None
        diag['completed_duration']=diag['covered_s']>=diag['expected_duration_s']-.1
        if diag.get('sensor_relative_orientation'):
            diag['initial_sensor_relative_rpy_deg']=Rotation.from_matrix(diag['sensor_relative_orientation']['initial_R_IB_IP']).as_euler('xyz',degrees=True).tolist()
        for kind,imu_col,fk_col,units in [('acceleration','linear_acceleration','a_B_m_s2','m/s^2'),('angular_velocity','angular_velocity','omega_B_rad_s','rad/s')]:
            fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
            for panel,sensor in enumerate(['base','platform']):
                values=np.array([[float(r[f'{sensor}_{imu_col}_{c}']) if r[f'{sensor}_{imu_col}_{c}'] else np.nan for c in 'xyz'] for r in csvrows]);axes[panel].plot(td,values,lw=.7);axes[panel].set_ylabel(sensor+' raw '+units);axes[panel].legend(['x','y','z'])
            values=np.array([[float(r[f'{fk_col}_{i}']) if r[f'{fk_col}_{i}'] else np.nan for i in [1,2,3]] for r in csvrows]);axes[2].plot(td,values,lw=.7);axes[2].set_ylabel('FK Base-frame '+units);axes[2].set_xlabel('Shared host monotonic elapsed s');axes[0].set_title('Timing/response comparison ONLY: mounting/gravity/lever arm uncalibrated');fig.tight_layout();fig.savefig(results/('imu_fk_'+kind+'.png'));plt.close(fig)
            if kind=='acceleration':
                fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
                for panel,sensor in enumerate(['base','platform']):
                    values=np.array([[float(r[f'{sensor}_{imu_col}_{c}']) if r[f'{sensor}_{imu_col}_{c}'] else np.nan for c in 'xyz'] for r in csvrows]);axes[panel].plot(td,values-np.nanmean(values,axis=0),lw=.7);axes[panel].set_ylabel(sensor+' AC m/s^2');axes[panel].legend(['x','y','z'])
                values=np.array([[float(r[f'{fk_col}_{i}']) if r[f'{fk_col}_{i}'] else np.nan for i in [1,2,3]] for r in csvrows]);axes[2].plot(td,values,lw=.7);axes[2].set_ylabel('FK Base-frame m/s^2');axes[2].set_xlabel('Host monotonic elapsed s');axes[0].set_title('AC display: temporal mean removed ONLY for visibility; not calibrated gravity compensation');fig.tight_layout();fig.savefig(results/'imu_fk_acceleration_ac.png');plt.close(fig)
        (results/'metrics.json').write_text(json.dumps(diag,indent=2));overall['trials'][ident]=diag
    (out/'summary.json').write_text(json.dumps(overall,indent=2))
    with (out/'tracking_metrics.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['trial','status','covered_s','axis_rmse_mm','actual_p2p_mm','desired_p2p_mm','closed_loop_phase_lag_s'])
        for name,d in overall['trials'].items():
            axis='XYZ'.index(name[-1]);w.writerow([name,d['status'],d.get('covered_s'),None if 'axis_tracking_rmse_m' not in d else d['axis_tracking_rmse_m']*1000,None if 'xyz_peak_to_peak_m' not in d else d['xyz_peak_to_peak_m'][axis]*1000,None if 'target_axis_peak_to_peak_m' not in d else d['target_axis_peak_to_peak_m']*1000,d.get('closed_loop_phase_lag_s')])
    print(str(out.resolve()));return overall
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run');p.add_argument('--suffix',default='');a=p.parse_args();main(a.run,a.suffix)
