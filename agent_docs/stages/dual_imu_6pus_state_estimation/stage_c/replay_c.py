"""Replay raw hardware logs causally; all outputs are NEW offline artifacts."""
import argparse,csv,time
from reuse_c import *
from estimation import GeometryStream,MechanicalObserver

SESSIONS=dict(e0='e0_20261126_140308_600495',m1='M1_regression_20261127_123150',stage_a='extrinsic_calibration/A_rx_batch_real_20261127_223300',stage_b='extrinsic_calibration/B_rigid_real_20261128_01')

def run_dataset(name,out,window=.10):
    source=ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name];data=load(source,name);b=bundle();origin=min(data.base[0]['monotonic_ns'],data.platform[0]['monotonic_ns'])
    geo=GeometryStream(data.metadata['geometry'],window);slots=Slots();models={k:MechanicalObserver(b,accel_gain=g) for k,g in [('geometry_gyro',0.),('dual_inertial',1.)]}
    storage={k:[] for k in models};cov={k:[] for k in models};quality={k:[] for k in models};innovations={k:[] for k in models};contracts={k:[] for k in models};time_sources=[];geometry_rows=[];acceleration_diagnostics=[]
    prior=ROOT/'results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_02'/name
    fk={r['stamp']:r for r in [json.loads(l) for l in (prior/'fk_observations.jsonl').read_text().splitlines()]}
    events=sorted([(r['monotonic_ns'],0,r) for r in data.base]+[(r['monotonic_ns'],1,r) for r in data.platform]+[(r['monotonic_ns'],2,r) for r in data.joints],key=lambda r:(r[0],r[1]))
    start=time.perf_counter();future=0
    for stamp,kind,row in events:
        t=(stamp-origin)*1e-9;raw,age,src=slots.sample(stamp)
        future+=int(any(v is not None and v>stamp for v in src.values()))
        relative_sources={k:None if v is None else (int(v)-origin)*1e-9 for k,v in src.items()}
        g=geo.at(t)
        for model in models.values():model.advance(t,raw,relative_sources,g)
        if kind<2:slots.ingest('B' if kind==0 else 'P',row)
        else:
            if stamp in fk:
                obs=fk[stamp];p=np.asarray(obs['p']);R=np.asarray(obs['R'])
                for label,m in models.items():
                    if m.p is not None:innovations[label].append(dict(stamp=stamp,residual_p=p-m.p,residual_R=log(R@m.R.T)))
            item=geo.ingest(row,origin)
            if item is not None:geometry_rows.append(item)
        if kind!=0:continue
        raw,age,src=slots.sample(stamp);valid=all(raw[k] is not None for k in ['gB','gP','aB','aP']);g=geo.at(t)
        if any(m.p is None for m in models.values()):continue
        for label,m in models.items():
            u=m.unified(stamp,g,dict(age,fk_ms=None if geo.latest is None else (t-geo.latest['t'])*1000),valid)
            storage[label].append(np.r_[stamp,m.p,Rotation.from_matrix(m.R).as_quat(),m.v,m.omega]);cov[label].append(np.full((12,12),np.nan) if u.covariance is None else u.covariance);quality[label].append(u.quality.value)
            contracts[label].append((u.publish_stamp,[np.nan if u.data_age[k] is None else u.data_age[k] for k in ['gB','gP','aB','aP','fk_ms']],list(u.measurement_validity.values())))
        acceleration_diagnostics.append(np.r_[stamp,models['dual_inertial'].accel_components.ravel()])
        time_sources.append([-1 if src[k] is None else src[k] for k in ['gB','gP','aB','aP']])
    out.mkdir(parents=True,exist_ok=False);results={}
    np.savez_compressed(out/'acceleration_diagnostics.npz',data=np.asarray(acceleration_diagnostics),columns='stamp,specific_force_difference,rotating_frame_terms,lever_terms,mechanical_acceleration')
    for label,history in storage.items():
        d=out/label;d.mkdir()
        if not history:raise ValueError('no initialized states; inspect per-axis history/time validity')
        h=np.asarray(history);stamps=h[:,0].astype(np.int64);C=np.asarray(cov[label])
        np.savez_compressed(d/'states.npz',stamp_ns=stamps,publish_stamp_ns=np.array([r[0] for r in contracts[label]],np.int64),
            p=h[:,1:4],q_xyzw=h[:,4:8],v=h[:,8:11],omega=h[:,11:14],covariance=C,quality=np.asarray(quality[label]),source_stamp_ns=np.array(time_sources,np.int64),
            data_age_ms=np.array([r[1] for r in contracts[label]]),measurement_validity=np.array([r[2] for r in contracts[label]],bool))
        np.savetxt(d/'states.csv',h,delimiter=',',header='stamp_ns,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz',comments='')
        with (d/'innovations.jsonl').open('x') as f:
            for r in innovations[label]:f.write(json.dumps(serializable(r))+'\n')
        save(d/'metadata.json',dict(method=label,source='offline_hardware_log',future_input_use_count=future,
            output_count=len(h),source_output_hz=(len(h)-1)*1e9/(stamps[-1]-stamps[0]),hardware_write_count=0,
            covariance='conditional geometry fit + observer discrepancy budget; correlated derived rates, NOT independent sensor Kalman covariance',
            state_equations='p_dot=v, v_dot=a_HP+wn²(p_geo-p)+2wn(v_geo-v), R_dot=hat(omega_gyro+kR Log(R_geo R.T)) R',
            window_s=window,translation_pole_hz=5.,gyro_slope_window_s=.06,accel_bias_tau_s=1.,accel_lpf_tau_s=.03,attitude_correction_gain_s_inv=12.,
            accel_gain=0. if label=='geometry_gyro' else 1.,world_translation_observable=False,raw_modified=False))
        results[label]=dict(outputs=len(h),future_uses=future)
    save(out/'geometry_sources.json',dict(observations=geometry_rows,rejections=geo.rejections,source=data.source,issues=data.issues,
        timestamp_basis='actual per-axis host RX plus subscriber availability; local linear causal extrapolation, no invented simultaneous motor sample'))
    print(name,results,'runtime_s',round(time.perf_counter()-start,2),flush=True)
    return results

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--only',nargs='+',choices=list(SESSIONS));a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    for n in a.only or SESSIONS:print('REPLAY',n,flush=True);run_dataset(n,a.out/n)
