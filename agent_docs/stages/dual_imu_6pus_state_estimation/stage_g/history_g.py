"""Read-only historical native Force vs recent stabilization; no matched-input claim."""
from bootstrap import *
from reuse_c import *
from evaluate_references import rows,csv_save
from scipy.signal import welch
from replay_g import SESSIONS
import argparse
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HISTORY=['run_20261107_144031_951372','run_20261107_193942_008431','run_20261122_174652_921311']

def main(out):
    out.mkdir(parents=True,exist_ok=False);metrics=[];sources=[];curves=[]
    for name in HISTORY+['e1','f3_01','f3_02','translation']:
        old=name in HISTORY
        session=Path('/home/lyapunov/6pus_bone_drill_force_control/results/mode3_dual_imu')/name if old else ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name]
        control=session if old else session/'control';report=json.loads((control/'dual_imu_report.json' if old else session/'experiment_report.json').read_text())
        track=rows(control/'tracking.jsonl');detail={r['command_seq']:r for r in rows(control/'parent_reference_details.jsonl')} if not old else {}
        initial=report['plan']['imu_reference']['sample'];R0=Rotation.from_euler('xyz',report['plan']['initial_pose_m_rad'][3:]).as_matrix()
        Q0B=Rotation.from_quat(initial['base_q_xyzw']).as_matrix();Q0P=Rotation.from_quat(initial['platform_q_xyzw']).as_matrix()
        C90=Rotation.from_euler('z',90,degrees=True).as_matrix();cal=bundle()
        for frame in ['recorded_C90']+([] if old else ['measured_mount']):
            CB=CP=C90
            if frame=='measured_mount':CB=np.array(cal['C_B_IB']);CP=np.array(cal['C_P_IP'])
            native=[];angles=[];epoch=None
            for r in track:
                if r['phase']!='stabilize':continue
                a=r['attitude'] if old else detail[r['command_seq']]['attitude']
                if not old and a.get('stage_e_mode')!='six_dof':continue
                if epoch is None:epoch=r['ns']
                sample=a['imu'];rb=CB@Q0B.T@Rotation.from_quat(sample['base_q_xyzw']).as_matrix()@CB.T
                rp=R0@CP@Q0P.T@Rotation.from_quat(sample['platform_q_xyzw']).as_matrix()@CP.T@R0.T
                angles.append([(r['ns']-epoch)*1e-9,*np.rad2deg(log(rb)),*np.rad2deg(log(rp))]);native.append(r)
            x=np.array(angles);curves.append((name,frame,x))
            for window in ['full','first25']:
                sel=np.ones(len(x),bool) if window=='full' else x[:,0]<=25
                X=x[sel];ns=[r for r,b in zip(native,sel) if b];input_rms=rms(X[:,1:4]);output_rms=rms(X[:,4:7]);joint_error=rms([r['position_error_steps'] for r in ns])
                for i,axis in enumerate(['roll','pitch','yaw']):
                    f,psd=welch(X[:,i+1]-np.mean(X[:,i+1]),fs=(len(X)-1)/(X[-1,0]-X[0,0]),nperseg=min(512,len(X)));peak=f[1:][np.argmax(psd[1:])]
                    metrics.append(dict(run=name,frame=frame,window=window,axis=axis,duration_s=float(X[-1,0]-X[0,0]),base_RMS_deg=float(input_rms[i]),platform_RMS_deg=float(output_rms[i]),
                        attenuation_percent=float(100*(1-output_rms[i]/input_rms[i])),base_std_deg=float(np.std(X[:,i+1])),base_p2p_deg=float(np.ptp(X[:,i+1])),input_peak_hz=float(peak),
                        max_current_ma=max(max(abs(v) for v in r['currents_ma']) for r in ns),joint_error_RMS_max_steps=float(max(joint_error)),
                        mode0=report['all_mode0_exit_confirmed'],closed=report['serial_closed'],outcome=report['outcome'],control='native LADRC same gains',matched_excitation=False))
            np.savez_compressed(out/(name+'_'+frame+'.npz'),values=x)
        sources.append(dict(run=name,path=str(session),native_force=old,parameters=report['plan']['attitude_parameters'],pid=report['pid'],reference='direct exact attitude IK, fixed XYZ' if old else 'E1 coordinated pre-IK v/a-limited attitude+XYZ',raw_gyro_accel_in_native_attitude_log=False if old else True))
    csv_save(out/'axis_metrics.csv',metrics);save(out/'sources.json',sources)
    fig,ax=plt.subplots(1,3,figsize=(13,4))
    selected=[r for r in metrics if r['window']=='full' and (r['frame']=='measured_mount' or r['run'] in HISTORY)]
    for i,axis in enumerate(['roll','pitch','yaw']):
        rr=[r for r in selected if r['axis']==axis];ax[i].scatter([r['base_RMS_deg'] for r in rr],[r['platform_RMS_deg'] for r in rr])
        for r in rr:ax[i].annotate(r['run'].replace('run_',''),(r['base_RMS_deg'],r['platform_RMS_deg']),fontsize=6)
        ax[i].set(xlabel='Base measured RMS deg',ylabel='Platform RMS deg',title=axis);ax[i].grid()
    fig.tight_layout();fig.savefig(out/'input_output_comparison.png',dpi=160);plt.close(fig)
    save(out/'scope.json',dict(hardware_write_count=0,manual_inputs_not_matched=True,legacy_mount_calibration_at_history_unavailable=True,old_position_J11_J14='copied Position mode1 provenance, not independent native Force LADRC benchmarks',classical_in_native_runs='shadow diagnostic only; not independently applied P/PD or FF-only force trial',absolute_XYZ_truth=False))
    older_root=Path('/home/lyapunov/6pus_bone_drill_force_control/results')
    older=['j11/j11_2c1/j11_2c1_roll_p05_manual_dist_summary.json','j11/j11_3b3/j11_3b3_feedforward_summary.json','j14/j14_a2_q3_r1b_classical_60s/j14_a2_q3_r1_classical_summary_powered.json','j14/j14_a2_q3_r2_ladrc_60s/j14_a2_q3_r1_ladrc_summary_powered.json']
    save(out/'older_controller_provenance.json',[dict(source=str(older_root/p),provenance='copied Position history; NOT separate Force/Mode3 run',recorded=json.loads((older_root/p).read_text())) for p in older])
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);main(p.parse_args().out)
