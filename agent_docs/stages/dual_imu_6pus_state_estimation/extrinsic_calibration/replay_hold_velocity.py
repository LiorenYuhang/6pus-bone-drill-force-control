"""Replay real PID velocity math and compare independent completion estimates."""
import argparse,csv,json,sys
from pathlib import Path
from collections import deque
import numpy as np
from common import ROOT,save,json_value
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_force_control'))
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_motor_driver'))
from pus6_force_control.quantized_hold_velocity import QuantizedHoldVelocity
from pus6_motor_driver.protocol import unpack_write_response


def rows(path):return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()]


def longest(stamps,mask):
    since=None;answer=0.
    for t,ok in zip(stamps,mask):
        if ok:
            if since is None:since=t
            answer=max(answer,(t-since)*1e-9)
        else:since=None
    return answer


def run(sessions,out):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);reports=[]
    for session in sessions:
        session=Path(session);c=session/'control';records=rows(c/'tracking.jsonl')
        cfg=json.loads((c/'motion_parent_configuration.json').read_text())
        settings=cfg['config']['motion_settings'];pid=cfg['effective_pid']
        if not pid['joint_use_latest_feedback'] or not pid['joint_continuous_velocity']:
            raise ValueError('replay matches the current continuous latest-feedback PID path only')
        estimator=QuantizedHoldVelocity(25e-6);history=[deque() for _ in range(6)]
        filtered=np.zeros(6);previous=[None]*6;data=[];bounds=[];valid=[];old=[];new=[];motion=[];replay_error=[]
        ols_errors=[];alpha_errors=[];dt_axes=[];stamps=[];phase=[]
        for r in records:
            q=r['pid']['joint_measured_m'];rx=r['pid_input_rx_ns'];raw=[];alpha=[]
            for i,(t,x) in enumerate(zip(rx,q)):
                h=history[i]
                if not h or t>h[-1][0]:h.append((t,x))
                while len(h)>2 and t-h[0][0]>round(pid['joint_velocity_window_s']*1e9):h.popleft()
                a=np.array(h,dtype=float);tx=(a[:,0]-a[-1,0])*1e-9;y=a[:,1];v=0.
                if len(a)>2:
                    center=tx-tx.mean();v=float(center@(y-y.mean())/(center@center))
                dt=0. if previous[i] is None else (t-previous[i])*1e-9
                aa=-np.expm1(-dt/pid['joint_derivative_filter_tau_s'])
                filtered[i]+=aa*(v-filtered[i]);previous[i]=t;raw.append(v);alpha.append(aa)
                if dt>0:dt_axes.append(dt)
            replay_error.append(np.abs(filtered-r['pid']['joint_velocity_m_s']))
            ols_errors.append(np.abs(np.array(raw)-r['pid']['joint_velocity_raw_m_s']))
            alpha_errors.append(np.abs(np.array(alpha)-r['pid']['joint_velocity_filter_alpha']))
            estimate=estimator.update(r['actual_positions_steps'],r['feedback_rx_ns'],r['ns'])
            b=np.array(estimate['speed_bound_m_s']) if estimate['valid'] else np.full(6,np.nan)
            common=(max(map(abs,r['position_error_steps']))<=settings['tolerance_steps']+1e-9 and
                r['actual_z_m'] is not None and abs(r['actual_z_m']-r['target_z_m'])<=settings['z_tolerance_m'])
            o=common and max(map(abs,r['pid']['joint_velocity_m_s']))<=settings['velocity_tolerance_m_s']
            n=common and estimate['valid'] and max(b)<=settings['velocity_tolerance_m_s']
            known_moving=any(a.get('span_steps',0)>=3 for a in estimate['axes'])
            data.append([r['ns'],r['phase'],max(map(abs,r['pid']['joint_velocity_m_s'])),
                float(np.nanmax(b)) if estimate['valid'] else None,estimate['valid'],o,n,known_moving])
            bounds.append(b);valid.append(estimate['valid']);old.append(o);new.append(n);motion.append(known_moving)
            stamps.append(r['ns']);phase.append(r['phase'])
        t=np.asarray(stamps,np.int64);final=np.array(phase)=='final_hold';old=np.array(old);new=np.array(new);moving=np.array(motion)
        # First reset's hidden pre-row history is unavailable. Subsequent >1s
        # samples use the exact complete 80ms history, with recorded RX epochs.
        warm=t-t[0]>1_000_000_000
        rep=dict(session=str(session.resolve()),samples=len(t),final_samples=int(sum(final)),
            old_final_failures=int(sum(final&~old)),new_final_failures=int(sum(final&~new)),
            old_longest_final_s=longest(t,old&final),new_longest_final_s=longest(t,new&final),
            old_longest_any_s=longest(t,old),new_longest_any_s=longest(t,new),
            clear_motion_samples=int(sum(moving)),clear_motion_accepted_by_new=int(sum(moving&new)),
            clear_motion_scope='observed >=3 encoder codes within trailing window, not independent velocity truth',
            pid_replay_max_error_after_1s_m_s=np.max(np.array(replay_error)[warm]),
            raw_ols_replay_max_error_after_1s_m_s=np.max(np.array(ols_errors)[warm]),
            filter_alpha_replay_max_error_after_1s=np.max(np.array(alpha_errors)[warm]),
            source_dt_ms=dict(min=1000*min(dt_axes),median=1000*np.median(dt_axes),max=1000*max(dt_axes)),
            hardware_write_count=0)
        # Independently match every actual position in this log against native
        # full-state 0x32 response frames, including feedback source timestamps.
        frames=c/'rx_frames.jsonl'
        if frames.exists():
            by_axis={i:[] for i in range(1,7)}
            for r in rows(frames):
                if r['command']==0x32 and r['register']==0x27:
                    status=unpack_write_response(bytes.fromhex(r['raw_hex']))
                    by_axis[r['motor_id']].append((r['ns'],status.current_position))
            matched=mismatch=missing=0
            for i in range(6):
                frames=by_axis[i+1];ft=np.array([x[0] for x in frames],np.int64)
                for r in records:
                    k=int(np.searchsorted(ft,r['ns'],side='right'))-1
                    if k<0 or frames[k][0]<r['tx_start_ns'][i]:missing+=1;continue
                    matched+=1;mismatch+=frames[k][1]!=r['actual_positions_steps'][i]
            rep['uart_crosscheck']=dict(matched_axis_samples=matched,mismatched_positions=mismatch,missing=missing)
        name=session.name
        with (out/(name+'.csv')).open('x') as f:
            w=csv.writer(f);w.writerow(['monotonic_ns','phase','original_pid_speed_max_m_s','cell_speed_bound_max_m_s','interval_valid','original_settled','new_settled','observed_window_span_ge3steps']);w.writerows(data)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        x=(t-t[0])*1e-9;fig,ax=plt.subplots(2,1,figsize=(12,6),sharex=True)
        ax[0].plot(x,[d[2]*1000 for d in data],label='unchanged PID speed')
        ax[0].plot(x,[float('nan') if d[3] is None else d[3]*1000 for d in data],label='encoder-cell speed bound')
        ax[0].axhline(settings['velocity_tolerance_m_s']*1000,c='k',ls='--');ax[0].set_ylabel('mm/s');ax[0].legend()
        ax[1].plot(x,old.astype(int),label='original completion');ax[1].plot(x,new.astype(int),label='new completion');ax[1].set_xlabel('seconds');ax[1].legend()
        fig.tight_layout();fig.savefig(out/(name+'.png'),dpi=140);plt.close(fig);reports.append(rep)
    save(out/'replay_summary.json',reports);print(json.dumps(json_value(reports),indent=2));return reports


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('sessions',nargs='+',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.sessions,a.out)
