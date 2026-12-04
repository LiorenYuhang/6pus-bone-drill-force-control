"""Summarize causal reference experiments; never invent new actual FK/IMU output."""
import g2_bootstrap
from replay_g2 import ROOT,SESSIONS,METHODS,rows,inputs,csv_save
from reuse_c import *
from scipy.signal import welch,csd,coherence
import argparse
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def causal_grid(t,x,y):
    grid=np.arange(t[0],t[-1],.02);idx=np.searchsorted(t,grid,side='right')-1
    return grid,np.asarray(x)[idx],np.asarray(y)[idx]

def comparison(t,x,y):
    grid,a,b=causal_grid(t,x,y);records=[]
    for k in range(-100,101):
        aa=a[:-k] if k>0 else a[-k:];bb=b[k:] if k>0 else b[:len(b)+k]
        if len(aa)<30 or min(np.std(aa),np.std(bb))<1e-12:continue
        records.append((np.corrcoef(aa,bb)[0,1],k))
    c,k=max(records) if records else (np.nan,0)
    kw=dict(fs=50.,nperseg=min(400,len(a)),detrend='constant');f,pa=welch(a,**kw);_,pb=welch(b,**kw);_,xy=csd(a,b,**kw);_,co=coherence(a,b,**kw)
    select=(f>=.125)&(f<3.);peak=np.flatnonzero(select)[np.argmax(pa[select])]
    return dict(lag_ms=20*k,correlation=c,boundary_hit=abs(k)==100,zero_lag_correlation=np.corrcoef(a,b)[0,1],
       p2p_ratio=np.ptp(b)/max(np.ptp(a),1e-12),RMS_ratio=float(rms(b)/max(rms(a),1e-12)),peak_input_hz=f[peak],
       peak_phase_deg=np.rad2deg(np.angle(xy[peak])),peak_coherence=co[peak],unshifted_RMSE_m=float(rms(b-a))),dict(f=f,input_psd=pa,output_psd=pb)

def inertial_context(name,path,detail):
    stream,_=inputs(name,path);full=[r for r in detail if r['attitude'].get('stage_e_mode')=='six_dof'];lo=full[0]['attitude']['state_stamp_ns'];hi=full[-1]['attitude']['state_stamp_ns']
    stream=[r for r in stream if lo<=r[0]<=hi];st=np.array([r[0] for r in stream],np.int64);data=[]
    for r in stream:data.append(np.r_[r[3] if r[3] is not None else [np.nan]*3,r[4] if r[4] is not None else [np.nan]*3])
    x=np.array(data);grid=np.arange(st[0],st[-1],20_000_000,dtype=np.int64);idx=np.searchsorted(st,grid,side='right')-1;z=x[idx];valid=(grid-st[idx]<=25_000_000)&np.isfinite(z).all(axis=1)
    starts=np.flatnonzero(valid & ~np.r_[False,valid[:-1]]);ends=np.flatnonzero(valid & ~np.r_[valid[1:],False])+1;segments=[z[a:b] for a,b in zip(starts,ends) if b-a>=400];result=[]
    for j,axis in enumerate('XYZ'):
        psds=[];weights=[]
        for segment in segments:
            f,psd=welch(segment[:,[j,j+3]],fs=50.,axis=0,nperseg=400,noverlap=200,detrend='constant');psds.append(psd);weights.append(1+(len(segment)-400)//200)
        if psds:
            psd=np.average(psds,axis=0,weights=weights);sel=(f>=.2)&(f<2);r=np.sqrt(np.sum(psd[sel],axis=0)*(f[1]-f[0]));b,p=map(float,r)
        else:b=p=None
        result.append(dict(dataset=name,axis=axis,Base_band_02_2_m_s2=b,Platform_band_02_2_m_s2=p,observed_ratio=None if b is None or b==0 else p/b,
             valid_8s_segments=len(segments),invalid_grid_samples=int((~valid).sum()),scope='ORIGINAL measured-IMU derived response, unchanged for all counterfactual methods; no new G2 hardware output'))
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();out=a.root/'analysis';out.mkdir(parents=True,exist_ok=False)
    allmetrics=json.loads((a.root/'replay/metrics.json').read_text());metrics=[];inertia=[];pose=[];parameters=[]
    for name in SESSIONS:
        path=ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name];details=rows(path/'control/parent_reference_details.jsonl');detail=[r for r in details if r['target_request']['phase']=='stabilize'];full=[r for r in detail if r['attitude']['stage_e_mode']=='six_dof'];t0=full[0]['target_request']['ns'];report=json.loads((path/'experiment_report.json').read_text());parameters.append(report['plan']['attitude_parameters'])
        recorded=[r for r in rows(path/'control/tracking.jsonl') if r['phase']=='stabilize' and r['phase_elapsed_s']>=report['plan']['baseline_seconds']]
        rr={r['command_seq']:r for r in details};actual_t=[];actual=[]
        for r in recorded:
            d=rr[r['command_seq']]['attitude'];center=np.array(d['base']['R_WB']).T@d['desired_world_p_m'];actual_t.append((r['ns']-t0)*1e-9);actual.append(np.array(r['actual_pose_m_rad'][:3])-center)
        actual=np.array(actual);inertia+=inertial_context(name,path,detail)
        fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True)
        raw0=None
        for method in METHODS:
            z=np.load(a.root/'replay'/name/(method+'.npz'));x=z['values'];start=int(z['active_start_index']);center=z['attitude_position'][start:len(x)];t=(x[start:,0]-t0)*1e-9
            raw=x[start:,1:4]-center;conditioned=x[start:,4:7]-center;accepted=x[start:,7:10]-center
            if method=='G1':raw0=raw
            for i,axis in enumerate('XYZ'):
                rawstats,_=comparison(t,raw[:,i],accepted[:,i]);condstats,sp=comparison(t,conditioned[:,i],accepted[:,i]);baseline_error=np.sqrt(np.mean((accepted[:,i]-raw0[:len(accepted),i])**2))
                metrics.append(dict(dataset=name,method=method,axis=axis,raw_lag_ms=rawstats['lag_ms'],raw_correlation=rawstats['correlation'],raw_lag_boundary_hit=rawstats['boundary_hit'],
                   raw_p2p_retention=rawstats['p2p_ratio'],conditioned_lag_ms=condstats['lag_ms'],conditioned_correlation=condstats['correlation'],conditioned_p2p_retention=condstats['p2p_ratio'],
                   raw_request_RMSE_mm=1000*rawstats['unshifted_RMSE_m'],conditioned_request_RMSE_mm=1000*condstats['unshifted_RMSE_m'],same_G1_unconditioned_goal_RMSE_mm=1000*baseline_error,
                   peak_phase_deg=condstats['peak_phase_deg'],peak_coherence=condstats['peak_coherence'],measured_input_peak_hz=condstats['peak_input_hz'],hardware_output_for_method='UNAVAILABLE; ORIGINAL FK gray line is unchanged'))
                if method in ['G1','G2']:axs[i].plot(t,accepted[:,i]*1000,label=method+' accepted',lw=1.2)
                if method=='G1':axs[i].plot(t,raw[:,i]*1000,color='k',alpha=.4,label='same original raw goal')
                if method=='G2':axs[i].plot(t,conditioned[:,i]*1000,label='G2 conditioned goal',alpha=.7)
            if method=='G2':
                fig2,aa=plt.subplots(2,1,figsize=(12,6),sharex=True)
                aa[0].plot(t,x[start:,13:19]*1000);aa[1].plot(t,x[start:,19:25]*1000)
                for sign in [-1,1]:aa[0].axhline(sign*6.283,color='k',ls='--');aa[1].axhline(sign*19.928,color='k',ls='--')
                aa[0].set_ylabel('six reference velocities mm/s');aa[1].set_ylabel('six reference accelerations mm/s2');aa[1].set_xlabel('original seconds from six-DOF enable')
                for ax in aa:ax.grid(alpha=.3)
                fig2.tight_layout();fig2.savefig(out/(name+'_G2_constraints.png'),dpi=150);plt.close(fig2)
            m=next(v for v in allmetrics if v['dataset']==name and v['method']==method);baseline=next(v for v in allmetrics if v['dataset']==name and v['method']=='G1')
            for i,axis in enumerate(['Roll','Pitch','Yaw']):pose.append(dict(dataset=name,method=method,axis=axis,reference_request_error_RMS_deg=m['attitude_request_error_RMS_deg'][i],G1_reference_error_RMS_deg=baseline['attitude_request_error_RMS_deg'][i],difference_deg=m['attitude_request_error_RMS_deg'][i]-baseline['attitude_request_error_RMS_deg'][i],attitude_gains_changed=False,hardware_attitude_output_changed_by_replay=False))
        for i,axis in enumerate('XYZ'):
            axs[i].plot(actual_t,actual[:,i]*1000,color='gray',ls=':',alpha=.7,label='ORIGINAL actual FK; not G2 response');axs[i].set_ylabel(axis+' compensation mm');axs[i].grid(alpha=.3)
        axs[0].legend(ncol=2,fontsize=8);axs[-1].set_xlabel('original seconds from six-DOF enable; no time shift');fig.suptitle(name+' causal reference replay, recorded plant held fixed');fig.tight_layout();fig.savefig(out/(name+'_XYZ_reference_and_recorded_FK.png'),dpi=150);plt.close(fig)
    csv_save(out/'reference_axis_metrics.csv',metrics);csv_save(out/'attitude_reference_metrics.csv',pose);csv_save(out/'recorded_inertial_context.csv',inertia);csv_save(out/'ablation_summary.csv',allmetrics)
    old=a.root/'stop/metrics.json'
    if not old.exists():old=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G2_offline_20261129_01/stop/metrics.json'
    stop=json.loads(old.read_text())
    save(out/'stop_metrics.json',stop)
    f=np.logspace(-2,.5,300);w=2*np.pi*.08;b=2*np.pi*.03;s=2j*np.pi*f;g1=(s/(s+w))**3;candidate=s**3/((s+b)*(s+w)**2)
    fig,axs=plt.subplots(2,1,figsize=(10,6),sharex=True)
    for H,label,phase in [(g1,'retained G1/G2 filter',3*np.arctan(.08/f)),(candidate,'candidate, NOT selected',np.arctan(.03/f)+2*np.arctan(.08/f))]:axs[0].semilogx(f,abs(H),label=label);axs[1].semilogx(f,np.rad2deg(phase),label=label)
    axs[0].set_ylabel('ideal displacement gain');axs[1].set_ylabel('phase deg');axs[1].set_xlabel('analysis frequency Hz; not manual perturbation target');axs[0].legend()
    for ax in axs:ax.grid(alpha=.3)
    fig.tight_layout();fig.savefig(out/'filter_phase_tradeoff.png',dpi=150);plt.close(fig)
    src=json.loads((ROOT/'results/dual_imu_6pus_state_estimation/Stage_G_offline_20261129_120254/history/sources.json').read_text());history=next(r for r in src if r['run']=='run_20261122_174652_921311')
    native=json.loads((Path(history['path'])/'dual_imu_report.json').read_text())
    save(out/'scope.json',dict(replay_methods=METHODS,replay_cases=len(allmetrics),all_complete=all(m['complete'] for m in allmetrics),all_future_uses=sum(m['future_source_uses'] for m in allmetrics),
       original_Force_source=history['path'],attitude_parameters_equal_to_Force=all(p==native['plan']['attitude_parameters'] for p in parameters),
       calibration_modified=False,PID_UART_protection_modified=False,hardware_write_count=0,original_FK_is_not_new_controller_response=True,
       stopping_metrics_source=str(old),mechanical_inertial_source='same fixed saved mounts/bias/gravity/lever correction for original logged data; not independent position truth'))
    print('ANALYSIS_COMPLETE',out)
if __name__=='__main__':main()
