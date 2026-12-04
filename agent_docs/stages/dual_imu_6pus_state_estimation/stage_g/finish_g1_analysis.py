"""Create additional offline G1 figures/index; preserve Antigravity artifacts."""
import argparse,csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[4]
SESSION=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G1_real_20261129_142011'
PRIOR=SESSION/'analysis_20261129_143000/computed'

def read(p):return [json.loads(l) for l in p.open() if l.strip()]
def csvread(p):return list(csv.DictReader(p.open()))
def load(p):return json.loads(p.read_text())
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False)
def csvsave(p,rows):
    with p.open('x',newline='') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)

def main():
    p=argparse.ArgumentParser();p.add_argument('--analysis',type=Path,required=True);args=p.parse_args();out=args.analysis.resolve()
    timeline=[r for r in csvread(PRIOR/'G1_attitude_timeline.csv') if r['mode']=='six_dof'];chain=csvread(PRIOR/'G1_translation_chain.csv');t=np.array([float(r['stabilize_s']) for r in timeline]);energy=[]
    fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for j,axis in enumerate(['Roll','Pitch','Yaw']):
        x=np.array([float(r['Base_'+axis+'_deg']) for r in timeline]);y=np.array([float(r['Platform_'+axis+'_deg']) for r in timeline]);tail=t>=30;idx=int(np.argmax(abs(y)))
        energy.append(dict(axis=axis,stop_notice_tail_start_stabilize_s=30.,tail_duration_s=t[-1]-30.,
           tail_Platform_squared_error_energy_fraction=float(sum(y[tail]**2)/sum(y**2)),tail_demeaned_squared_energy_fraction=float(sum((y-y.mean())[tail]**2)/sum((y-y.mean())**2)),
           peak_stabilize_s=float(t[idx]),peak_command_seq=int(timeline[idx]['command_seq']),Platform_peak_deg=float(y[idx]),Base_same_time_deg=float(x[idx])))
        axs[j].plot(t,x,label='Base IMU world increment');axs[j].plot(t,y,label='Platform IMU world increment');axs[j].axvspan(30,t[-1],color='r',alpha=.1,label='stop-notice tail; retained')
        axs[j].set_ylabel(axis+' deg');axs[j].grid(alpha=.3)
    axs[0].legend(fontsize=8,ncol=3);axs[-1].set_xlabel('original seconds from stabilize; entire 25 s preserved');fig.tight_layout();fig.savefig(out/'G1_attitude_stop_tail.png',dpi=160);plt.close(fig)
    csvsave(out/'stop_notice_energy.csv',energy)
    details=read(SESSION/'control/parent_reference_details.jsonl');by={r['command_seq']:r for r in details};err={int(r['command_seq']):r for r in csvread(out/'G1_attitude_error_chain.csv')};track=read(SESSION/'control/tracking.jsonl');bytrack={r['command_seq']:r for r in track};peaks=[]
    for row in energy:
        seq=row['peak_command_seq'];d=by[seq]['attitude'];r=bytrack[seq]
        peaks.append(dict(**row,phase=r['phase'],max_joint_error_steps=max(abs(v) for v in r['position_error_steps']),max_current_ma=max(abs(v) for v in r['currents_ma']),
            rotation_progress=d['coordinated_progress']['rotation'],translation_progress=d['coordinated_progress']['translation'],max_reference_accel_mm_s2=max(abs(v) for v in d['reference_acceleration_m_s2'])*1000,
            **{k:float(v) for k,v in err[seq].items() if k.endswith('_deg')}))
    csvsave(out/'peak_event_decomposition.csv',peaks)
    tt=np.array([float(r['six_dof_s']) for r in chain]);fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for j,axis in enumerate('XYZ'):
        for key,label in [('base_B','Base estimate, NOT truth'),('request','XYZ request'),('accepted','accepted'),('actual','encoder FK')]:axs[j].plot(tt,[float(r[f'{key}_{axis}_mm']) for r in chain],label=label,lw=1)
        axs[j].axvspan(22,25,color='r',alpha=.08);axs[j].set_ylabel(axis+' B mm');axs[j].grid(alpha=.3)
    axs[0].legend(ncol=4,fontsize=8);axs[-1].set_xlabel('original seconds from six-DOF enable; attitude-only origin transport removed');fig.tight_layout();fig.savefig(out/'XYZ_request_accept_FK.png',dpi=160);plt.close(fig)
    active=[r for r in details if r['attitude'].get('stage_e_mode')=='six_dof'];epoch=active[0]['target_request']['ns'];dts=(np.array([r['target_request']['ns'] for r in details])-epoch)*1e-9
    vv=np.array([r['attitude'].get('reference_velocity_m_s',[0]*6) for r in details])*1000;aa=np.array([r['attitude'].get('reference_acceleration_m_s2',[0]*6) for r in details])*1000
    parent=csvread(PRIOR/'parent_timing.csv');child=csvread(PRIOR/'child_timing.csv');fig,axs=plt.subplots(4,1,figsize=(12,11),sharex=True)
    for i in range(6):axs[0].plot(dts,vv[:,i],lw=.6,label=f'ID{i+1}');axs[1].plot(dts,aa[:,i],lw=.6)
    for sign in [-1,1]:axs[0].axhline(sign*6.283,color='k',ls='--');axs[1].axhline(sign*19.928,color='k',ls='--')
    pt=(np.array([int(r['cycle_start_ns']) for r in parent])-epoch)*1e-9;ct=(np.array([int(r['cycle_start_ns']) for r in child])-epoch)*1e-9
    axs[2].plot(pt,[float(r['compute_ms']) for r in parent],label='Parent compute');axs[2].plot(pt,[float(r['publish_interval_ms']) if r['publish_interval_ms'] else np.nan for r in parent],label='Parent publish interval',alpha=.6);axs[2].axhline(20,color='r',ls='--')
    for k in ['base','platform']:axs[3].plot(ct,[float(r[k+'_age_ms']) for r in child],label=k+' reference orientation age')
    axs[3].axhline(100,color='r',ls='--');axs[0].legend(ncol=6);axs[2].legend();axs[3].legend()
    for ax,label in zip(axs,['reference mm/s','reference mm/s2','Parent ms','IMU age ms']):ax.set_ylabel(label);ax.axvline(25,color='m',ls=':');ax.grid(alpha=.3)
    axs[-1].set_xlabel('seconds from six-DOF enable; dotted line = scheduled end near runout');fig.tight_layout();fig.savefig(out/'six_dof_execution_timing_constraints.png',dpi=160);plt.close(fig)
    metrics=csvread(out/'historical_core_metrics.csv');exe={r['run']:r for r in csvread(PRIOR/'execution_summary.csv')};comparison=[]
    for frame in ['documented_mechanical','common_C90']:
        for run in ['Force_1122','E1','F3_01','F3_02','G','G1']:
            rows=[r for r in metrics if r['run']==run and r['frame']==frame and r['window']=='full_actual'];row=dict(run=run,frame=frame,duration_s=rows[0]['duration_s'],outcome=exe[run]['outcome'],mode0=exe[run]['all_mode0'],serial_closed=exe[run]['serial_closed'],manual_input_matched=False)
            for r in rows:
                for key in ['Base_rms_deg','Platform_rms_deg','Base_demeaned_rms_deg','Platform_demeaned_rms_deg','raw_attenuation_percent','demeaned_attenuation_percent','Platform_peak_deg']:row[r['axis']+'_'+key]=r[key]
            comparison.append(row)
    csvsave(out/'run_comparison.csv',comparison)
    save(out/'artifact_sources.json',dict(partial_analysis=str(PRIOR),completed_metrics=str(out),human_report=str(ROOT/'docs/dual_imu_6pus_stage_g1_real_results.md'),analysis_hardware_write_count=0,controller_modified=False,raw_data_modified=False))
    print('FIGURES_COMPLETE',out)

if __name__=='__main__':main()
