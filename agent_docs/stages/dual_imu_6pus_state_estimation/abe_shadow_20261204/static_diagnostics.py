"""Static drift and real-stream timing from a recorded A/B/E Shadow session."""
from argparse import ArgumentParser
from collections import Counter
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from analyze import percentiles, read_states
from evaluate_formal_disturbance import read_json
from pus6_abe_shadow.core import METHODS
from pus6_abe_shadow.record import rows, write_json


def describe(stamps, epoch):
    return (np.asarray(stamps,dtype=np.int64)-epoch)*1e-9


def frequency(stamps):
    dt=np.diff(np.asarray(stamps,dtype=np.int64))*1e-6
    return dict(samples=len(stamps),average_hz=1000/np.mean(dt) if len(dt) else None,
                arrival_gap_p50_p95_p99_ms=percentiles(dt),
                nonincreasing_gaps=int((dt<=0).sum()))


def imu_summary(records):
    rx=np.asarray([r['receipt_ns'] for r in records],dtype=np.int64)
    delta=np.asarray([r['receiver_ros_ns']-r['header_ns'] for r in records],dtype=np.int64)
    stamps=rx-delta
    def valid_vector(field, size, indicator):
        v=np.asarray([r[field] for r in records],dtype=float).reshape(-1,size)
        ok=np.array([r[indicator][0] is not None and r[indicator][0]>=0 for r in records])
        return v[ok&np.isfinite(v).all(1)]
    gyro=np.rad2deg(valid_vector('gyro_rad_s',3,'angular_velocity_covariance'))
    acc=valid_vector('acceleration_m_s2',3,'linear_acceleration_covariance')
    good=(delta>=0)&(delta<=25_000_000)
    data=frequency(rx)
    data.update(frame_ids=sorted({r.get('frame_id','') for r in records}),
        mapped_publish_age_ms=percentiles(delta*1e-6),
        timestamp_outside_estimator_window=int((~good).sum()),
        mapped_publication_nonincreasing=int((np.diff(stamps)<=0).sum()),
        finite_gyro_samples=len(gyro),finite_accel_samples=len(acc),
        gyro_axis_mean_deg_s=np.mean(gyro,axis=0),gyro_axis_sd_deg_s=np.std(gyro,axis=0),
        gyro_speed_p50_p95_p99_deg_s=percentiles(np.linalg.norm(gyro,axis=1)),
        specific_force_norm_p50_p95_p99_m_s2=percentiles(np.linalg.norm(acc,axis=1)))
    return data, stamps[good]


def closest_signed_time(target, sorted_source):
    ii=np.searchsorted(sorted_source,target)
    lo=sorted_source[np.clip(ii-1,0,len(sorted_source)-1)]
    hi=sorted_source[np.clip(ii,0,len(sorted_source)-1)]
    delta_lo=target-lo
    delta_hi=target-hi
    return np.where(np.abs(delta_lo)<=np.abs(delta_hi),delta_lo,delta_hi)*1e-6


def encoder_summary(joints, mapped):
    rx=np.asarray([r['per_axis_rx_done_monotonic_ns'] for r in joints],dtype=np.int64)
    stamp=np.asarray([r['now_ns'] for r in joints],dtype=np.int64)
    ids=np.asarray([r['uart_cycle_sequence'] for r in joints],dtype=np.int64)
    base=np.asarray([r['snapshot_start_monotonic_ns'] for r in joints],dtype=np.int64)
    end=np.asarray([r['snapshot_end_monotonic_ns'] for r in joints],dtype=np.int64)
    code=np.asarray([r['fault_codes'] for r in joints])
    steps=np.asarray([r['actual_positions_steps'] for r in joints],dtype=float)
    msg_header=np.asarray([r['receiver_ros_ns']-r['header_ros_ns'] for r in joints],dtype=np.int64)
    timestamps_good=(base<=rx.min(1))&(rx.max(1)<=end)&(end<=stamp)&np.all(np.diff(rx,axis=1)>=0,axis=1)
    fields=frequency(stamp)
    fields.update(source_counts=Counter(str(r['source']) for r in joints),faulted_scans=int(np.any(code!=0,axis=1).sum()),
        first_last_cycle=[ids[0],ids[-1]],missing_cycles=int(np.maximum(np.diff(ids)-1,0).sum()),
        first_steps=steps[0],last_steps=steps[-1],step_mean=steps.mean(0),peak_to_peak_steps=np.ptp(steps,axis=0),
        scan_span_ms=percentiles(np.ptp(rx,axis=1)*1e-6),
        scan_duration_ms=percentiles((end-base)*1e-6),message_ros_receive_minus_publish_ms=percentiles(msg_header*1e-6),
        scan_end_to_callback_ms=percentiles((stamp-end)*1e-6),axis_age_at_callback_ms=percentiles((stamp[:,None]-rx)*1e-6),
        snapshots_with_ordered_host_stamps=int(timestamps_good.sum()),
        nearest_mapped_imu_publication=dict())
    for side,s in mapped.items():
        s=np.unique(s)
        inside=(rx>=s[0])&(rx<=s[-1])
        deltas=closest_signed_time(rx,s)
        masked=np.where(inside,deltas,np.nan)
        fields['nearest_mapped_imu_publication'][side]=dict(
            axes_with_imu_coverage=inside.sum(0),
            signed_median_ms=np.nanmedian(masked,axis=0),
            absolute_p95_ms=np.nanpercentile(abs(masked),95,axis=0))
    return fields


def drift(t,y,begin,end):
    block=np.floor(t).astype(int)
    blocks=[k for k in np.unique(block) if (block==k).sum()>=20]
    tc=np.array([np.median(t[block==k]) for k in blocks])
    yc=np.array([np.median(y[block==k],axis=0) for k in blocks])
    slope=np.polyfit(tc,yc,1)[0]*60 if len(tc)>1 else np.full(y.shape[1],np.nan)
    return dict(delta_tail_head=np.mean(y[end],axis=0)-np.mean(y[begin],axis=0), trend_per_min=slope,
        dispersion_sd=np.std(y,axis=0),offset_norm_p50_p95_p99=percentiles(np.linalg.norm(y,axis=1)),
        one_second_blocks=len(blocks))


def extract(name,rows,tt,use):
    r=[s[name] for _,s in rows]
    col=lambda k:np.asarray([x[k] for x in r])[use]
    std=col('state_std')
    p,v=col('p_bp_m'),col('v_bp_m_s')
    rel,world=(Rotation.from_matrix(col(key)) for key in ('r_bp','r_wp'))
    innov={}
    for one,valid in zip(r,use):
        x=one['innovation']
        if valid and x and x['innovation_p_m'] is not None:
            innov[x['anchor_ns']]=np.r_[1000*np.asarray(x['innovation_p_m']),np.rad2deg(x['innovation_theta_rad'])]
    values=np.asarray(list(innov.values()))
    query=tt[use]
    state_age=(query-col('covariance_ns'))*1e-6
    anchor_age=(query-col('anchor_ns'))*1e-6
    rx_age=(query[:,None]-col('encoder_rx_ns'))*1e-6
    gyro_source=np.array([[one['gyro_source_ns'][s] for s in ('B','P')] for one in r],dtype=np.int64)[use]
    imu_age=(query[:,None]-gyro_source)*1e-6
    base_time=describe(query,query[0])
    begin=base_time<5.
    end=base_time>=base_time[-1]-5.
    p0=np.mean(p[begin],axis=0)
    R0=rel[begin].mean()
    w0=world[begin].mean()
    relative=(rel*R0.inv()).as_rotvec(degrees=True)
    worldly=(world*w0.inv()).as_rotvec(degrees=True)
    shifted=1000*(p-p0)
    vmax=1000*np.linalg.norm(v,axis=1)
    pn=rms_vector(1000*v)
    cov=np.column_stack((1000*std[:,:6],np.rad2deg(std[:,6:9])))
    result=dict(
        relative_rotation_deg=drift(base_time,relative,begin,end),
        world_rotation_deg=drift(base_time,worldly,begin,end),
        relative_position_mm=drift(base_time,shifted,begin,end),
        mean_relative_position_m=np.mean(p,axis=0),
        velocity_axis_mean_mm_s=np.mean(1000*v,axis=0),
        velocity_axis_sd_mm_s=np.std(1000*v,axis=0),
        velocity_vector_rms_mm_s=pn,
        speed_p50_p95_p99_mm_s=percentiles(vmax),
        covariance_min_eigenvalue=float(np.min(col('cov_min_eigenvalue'))),
        covariance_std_p_mm_v_mm_s_theta_deg_p50_p95_p99=percentiles(cov),
        covariance_std_end_minus_start=np.mean(cov[end],axis=0)-np.mean(cov[begin],axis=0),
        fixed_q_std_first_last_steps=std[[0,-1],12:18]/.000025,
        position_velocity_cross_covariance_norm_p50_p95_p99=percentiles(col('cross_position_velocity')),
        state_age_ms=percentiles(state_age),fk_anchor_age_ms=percentiles(anchor_age),
        encoder_axis_age_ms=percentiles(rx_age),imu_mapped_publish_age_ms=percentiles(imu_age),
        distinct_anchor_innovations=len(innov),
        innovation_rms_p_mm_theta_deg=np.sqrt(np.mean(values**2,axis=0)) if len(values) else None,
        innovation_mean_p_mm_theta_deg=np.mean(values,axis=0) if len(values) else None,
    )
    return result,dict(time_s=base_time,relative_deg=relative,world_deg=worldly,
                       translation_mm=shifted,velocity_mm_s=1000*v,state_age_ms=state_age,
                       anchor_age_ms=anchor_age,covariance_std=cov,gyro_age_ms=imu_age)


def rms_vector(v):
    return np.sqrt(np.mean(np.sum(v*v,axis=1)))


def plot(out,series):
    fig,axs=plt.subplots(3,1,figsize=(12,8),layout='constrained',sharex=True)
    for name,s in series.items():
        t=s['time_s']
        axs[0].plot(t,np.linalg.norm(s['relative_deg'],axis=1),lw=.8,label=name)
        axs[1].plot(t,np.linalg.norm(s['translation_mm'],axis=1),lw=.8,label=name)
        axs[2].plot(t,np.linalg.norm(s['velocity_mm_s'],axis=1),lw=.8,label=name)
    for ax,y in zip(axs,('Relative rotation deviation (deg)','Relative translation deviation (mm)','Velocity magnitude (mm/s)')):
        ax.set_ylabel(y)
        ax.grid(alpha=.25)
    axs[0].legend(ncols=3)
    axs[-1].set_xlabel('Time in static scoring window (s)')
    fig.savefig(out/'static_drift.png',dpi=155)
    plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(12,8),layout='constrained',sharex=True)
    for name,s in series.items():
        t=s['time_s']
        axs[0].plot(t,np.linalg.norm(s['covariance_std'][:,3:6],axis=1),lw=.8,label=name)
        axs[1].plot(t,s['state_age_ms'],lw=.7,label=name)
        axs[2].plot(t,s['anchor_age_ms'],lw=.7,label=name)
    for ax,y in zip(axs,('Posterior velocity std norm (mm/s)','Inertial state age (ms)','FK anchor age (ms)')):
        ax.set_ylabel(y)
        ax.grid(alpha=.25)
    axs[0].legend(ncols=3)
    axs[-1].set_xlabel('Time in static scoring window (s)')
    fig.savefig(out/'static_covariance_and_age.png',dpi=155)
    plt.close(fig)


def run(root,out,report):
    queries,_,states,shared=read_states(root/'run/states.jsonl')
    if not states:
        raise ValueError('No shared valid states in the recording')
    tt=np.array([s[0] for s in states],dtype=np.int64)
    t=describe(tt,tt[0])
    use=t>=5.
    if (t[use][-1]-t[use][0])<60.:
        raise ValueError('Less than 60 seconds of recorded static window')
    imu={'base':[],'platform':[]}
    joints=[]
    for row in rows(root/'run/events.jsonl'):
        data=row['data']
        if row['kind']=='imu':
            imu[data['sensor']].append(data)
        elif row['kind']=='joint':
            joints.append(data)
    imu_stats,mapped={},{}
    for side,records in imu.items():
        imu_stats[side],mapped[side]=imu_summary(records)
    enc=encoder_summary(joints,mapped)
    summaries,series={},{}
    for name in METHODS:
        summaries[name],series[name]=extract(name,states,tt,use)
    log=read_json(root/'driver/driver_report.json')
    health=read_json(root/'run/health.json')
    allowed=set(log['bus_telemetry']['tx_cmd_counts'])<={'0x30','0x31'}
    no_writes=log['motor_register_write_count']==log['register_write_count_after_close']==0
    summary=dict(queries=queries,common=len(states),static_scored=int(use.sum()),
        static_span_s=t[use][-1]-t[use][0],same_anchor_key=shared,transport=health,
        imu=imu_stats,encoder=enc,branches=summaries,
        bus_audit=dict(register_writes=log['motor_register_write_count'],
            register_writes_after_close=log['register_write_count_after_close'],
            tx_cmd_counts=log['bus_telemetry']['tx_cmd_counts'],read_opcodes_only=allowed,
            retries=log['bus_telemetry']['retry_count'],driver_status=log['status']),
        hardware_write_count=log['register_write_count_after_close'])
    assert allowed and no_writes
    write_json(out/'static_summary.json',summary)
    with (out/'static_metrics.csv').open('w',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(('method','metric','x','y','z'))
        for name,r in summaries.items():
            for field,metric in [
                ('relative_orientation_tail_head_deg',r['relative_rotation_deg']['delta_tail_head']),
                ('relative_orientation_slope_deg_min',r['relative_rotation_deg']['trend_per_min']),
                ('world_orientation_tail_head_deg',r['world_rotation_deg']['delta_tail_head']),
                ('position_tail_head_mm',r['relative_position_mm']['delta_tail_head']),
                ('position_slope_mm_min',r['relative_position_mm']['trend_per_min']),
                ('velocity_mean_mm_s',r['velocity_axis_mean_mm_s']),('velocity_sd_mm_s',r['velocity_axis_sd_mm_s'])]:
                writer.writerow([name,field,*metric])
    np.savez_compressed(out/'static_series.npz',query_ns=tt[use],
                        **{f'{name}_{key}':v for name,s in series.items() for key,v in s.items()})
    plot(out,series)
    if report:
        write_report(report,summary)


def write_report(path, summary):
    """Generate a short numerical report alongside the machine-readable files."""
    x=summary
    body=[
        '# A/B/E 静态 Shadow 自动摘要','',
        f"全程有效配对 {x['common']:,}/{x['queries']:,}，静态统计 {x['static_scored']:,} 帧、{x['static_span_s']:.2f} s。"
        f"电机寄存器写入计数 {x['bus_audit']['register_writes_after_close']}。",'',
        '| 分支 | 相对姿态偏差 P95，° | 平移偏差 P95，mm | 速度 RMS，mm/s | 相对姿态首末变化范数，° | 平移首末变化范数，mm |',
        '| --- | ---: | ---: | ---: | ---: | ---: |',
    ]
    for name,s in x['branches'].items():
        R,P=s['relative_rotation_deg'],s['relative_position_mm']
        body.append(f"| {name} | {R['offset_norm_p50_p95_p99'][1]:.6f} | {P['offset_norm_p50_p95_p99'][1]:.6f} | "
                    f"{s['velocity_vector_rms_mm_s']:.6f} | {np.linalg.norm(R['delta_tail_head']):.6f} | "
                    f"{np.linalg.norm(P['delta_tail_head']):.6f} |")
    body.extend(['','偏差相对每条分支统计窗的首 5 秒均值。首末变化采用静态窗的首尾各 5 秒。'
                 '指标反映估计输出稳定性。H30 和编码器时间字段都是主机时刻，设备采样时间不可用。',''])
    with path.open('x') as stream:
        stream.write('\n'.join(body))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('recording',type=Path)
    cli.add_argument('--out',type=Path,required=True)
    cli.add_argument('--report',type=Path)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.recording,args.out,args.report)
