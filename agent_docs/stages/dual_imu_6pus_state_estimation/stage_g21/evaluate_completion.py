"""Real failure evidence, nonzero software returns, and recorded-state braking."""
import bootstrap21
from bootstrap21 import ROOT,STAGE
import argparse,json,time
from pathlib import Path
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from coordinator import DynamicCoordinator
from g2_stop import CommonPathStop
from return_path import SmoothReturn
from replay21 import A


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    run=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G2_real_20261129_170402';real=A.read(run/'control/tracking.jsonl');hold=[r for r in real if r['phase']=='final_hold'];diagnosis=[]
    for i in range(6):
        invalid=[r for r in hold if not r['experiment_hold_velocity']['axes'][i]['valid']]
        last=hold[-1]
        diagnosis.append(dict(axis=i+1,invalid_velocity_frames=len(invalid),invalid_reasons=dict(Counter(r['experiment_hold_velocity']['axes'][i]['reason'] for r in invalid)),
            invalid_window_min_span_steps=min((r['experiment_hold_velocity']['axes'][i]['span_steps'] for r in invalid),default=None),
            last_error_steps=last['position_error_steps'][i],last_P_N=last['pid']['joint_p_n'][i],last_I_N=last['pid']['joint_i_n'][i],
            last_D_N=last['pid']['joint_d_n'][i],last_current_mA=last['currents_ma'][i],last_command_force_27_g=last['target_force_g'][i],
            physical_root_cause='unidentified: no independent force/friction or sub-encoder motion measurement'))
    A.csvsave(a.out/'ID6_and_hold_diagnosis.csv',diagnosis)
    rates=json.loads((STAGE/'execution_model.json').read_text())['rates_per_s'];report=json.loads((run/'experiment_report.json').read_text());target=np.array(report['plan']['initial_pose_m_rad'])
    records=[];summaries=[];stopbench=[]
    details=A.read(run/'control/parent_reference_details.jsonl');before=next(r for r in reversed(details) if r['target_request']['phase']=='stabilize')
    for periods in [[.02],[.031,.009,.019,.021],[.005,.035]]:
        g=DynamicCoordinator(np.array(before['target_m']),rates=rates);g.p=np.array(before['target_pose_m_rad'][:3]);g.R=Rotation.from_euler('xyz',before['target_pose_m_rad'][3:]).as_matrix();g.v=np.array(before['attitude']['reference_velocity_m_s'])
        stop=CommonPathStop(g);t=0.
        for k in range(100):
            dt=periods[k%len(periods)];tick=time.perf_counter_ns();r=stop.update(dt);work=(time.perf_counter_ns()-tick)*1e-6;t+=dt
            stopbench.append(dict(periods=periods,step=k,compute_ms=work,max_reference_speed_mm_s=max(abs(r['qd']))*1000,max_reference_accel_mm_s2=max(abs(r['qdd']))*1000))
            if max(abs(g.v))<1e-12:break
        else:raise AssertionError('recorded-state braking did not finish')
        path=SmoothReturn(g,target)
        for k in range(5000):
            dt=periods[k%len(periods)];d=path.update(dt);t+=dt
            records.append(dict(periods=periods,t_s=t,q_m=g.q.copy(),reference_velocity_m_s=d['qd'],reference_acceleration_m_s2=d['qdd'],pose_m_rad=d['coordinated_pose']))
            if path.complete:break
        else:raise AssertionError('nonzero recorded-state mechanical return did not finish')
        summaries.append(dict(periods=periods,duration_s=path.elapsed,max_position_error_m=float(max(abs(g.p-target[:3]))),
            rotation_error_rad=float(np.linalg.norm(Rotation.from_matrix(g.R@Rotation.from_euler('xyz',target[3:]).as_matrix().T).as_rotvec())),
            terminal_reference_speed_m_s=max(abs(d['qd'])),terminal_reference_acceleration_m_s2=max(abs(d['qdd'])),scope='software reference only; original hardware FK is NOT replayed as a new plant response'))
    A.csvsave(a.out/'nonzero_return_timeline.csv',records);A.csvsave(a.out/'return_metrics.csv',summaries);A.csvsave(a.out/'common_stop_benchmark.csv',stopbench)
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True);rr=[r for r in records if r['periods']==[.02]];tt=[r['t_s'] for r in rr]
    for j in range(6):
        axs[0].plot(tt,[1000*r['q_m'][j] for r in rr],label=f'ID{j+1}');axs[1].plot(tt,[1000*r['reference_velocity_m_s'][j] for r in rr]);axs[2].plot(tt,[1000*r['reference_acceleration_m_s2'][j] for r in rr])
    axs[0].legend(ncol=6);axs[0].set_ylabel('reference q mm');axs[1].set_ylabel('reference mm/s');axs[2].set_ylabel('reference mm/s2');axs[2].set_xlabel('software seconds from recorded stop entry')
    for ax in axs:ax.grid(alpha=.3)
    fig.tight_layout();fig.savefig(a.out/'mechanical_return.png',dpi=150)
    mocks=[]
    for name in ['Stage_G21_offline_20261129_05/mock_default','Stage_G21_offline_20261129_05/mock_return']:
        directory=ROOT/'results/dual_imu_6pus_state_estimation'/name;r=A.load(directory/'experiment_report.json');track=A.read(directory/'control/tracking.jsonl');hold=[v for v in track if v['phase']=='final_hold'];begin=None;longest=0.
        for row in hold:
            if row['experiment_hold_settled']:
                if begin is None:begin=row['ns']
                longest=max(longest,(row['ns']-begin)*1e-9)
            else:begin=None
        mocks.append(dict(path=str(directory),outcome=r['outcome'],cycles=r['control_cycles'],longest_hold_s=longest,
            mode0=r['all_mode0_exit_confirmed'],anchors=all(x['anchor_confirmed'] and x['observation_confirmed'] for x in r['terminal_recovery']['axes']),
            serial_closed=r['serial_closed'],hardware_write_count=r['hardware_write_count'],input='stationary software IMU and fixed FakeBus, not dynamic hardware'))
    A.csvsave(a.out/'three_process_mock.csv',mocks)
    A.save(a.out/'completion.json',dict(returns=summaries,stop_compute_ms=A.stat([r['compute_ms'] for r in stopbench]),mocks=mocks,
        final_hold_hardware_success_rate='UNAVAILABLE: no new hardware trial',measured_G2_final_hold='failure preserved; 2.439935s < 4s',hardware_write_count=0))

if __name__=='__main__':main()
