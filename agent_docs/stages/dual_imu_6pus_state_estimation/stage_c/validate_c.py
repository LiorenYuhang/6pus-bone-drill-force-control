"""Known-truth estimation, measured M1 phase, saved simulation comparisons.

All outputs go to a new directory. Offline FK is a correlated diagnostic, not truth.
"""
import argparse,csv
from reuse_c import *
from estimation import GeometryStream,MechanicalObserver
from synthetic_sensors import SyntheticPair
from simulation import disturbance

def relative_truth(t):
    frequencies=np.array([.31,.43,.53,.37,.47,.59]);w=2*np.pi*frequencies
    amplitudes=np.r_[[.0008]*3,[np.deg2rad(.3)]*3];phase=np.arange(6)*.37
    s=amplitudes*np.sin(w*t+phase);v=amplitudes[:3]*w[:3]*np.cos(w[:3]*t+phase[:3])
    p=np.array([0.,0.,.13261226796206452])+s[:3];R=exp(s[3:]);h=1e-5
    R0=exp(amplitudes[3:]*np.sin(w[3:]*(t-h)+phase[3:]));R1=exp(amplitudes[3:]*np.sin(w[3:]*(t+h)+phase[3:]))
    return p,R,v,log(R1@R0.T)/(2*h)

def synthetic(out):
    import yaml
    baseline=Analytical6PusKinematicsBaseline();kin=baseline.kin;b=bundle();pair=SyntheticPair(b)
    geometry=GeometryStream(yaml.safe_load(kin.geometry_config.path.read_text()))
    models={label:MechanicalObserver(b,accel_gain=g) for label,g in [('geometry_gyro',0.),('dual_inertial',1.)]}
    epoch=100_000_000_000;rows={k:[] for k in models};conditions=[]
    for k,t in enumerate(np.arange(0.,12.,.005)):
        p,R,v,w=relative_truth(t);pb,Rb,vb,wb,ab=disturbance(t)
        raw=pair.sample(t,pb,Rb,vb,wb,ab,p,R,v,w)
        # Explicit 300 ms encoder loss, retained as propagation, never interpolated.
        if k%4==0 and not 6.<=t<6.3:
            rx=t-np.arange(5,-1,-1)*.0025;qa=[]
            for axis,x in enumerate(rx):
                px,Rx,_,_=relative_truth(x)
                qa.append(kin.inverse_kinematics(np.r_[px,Rotation.from_matrix(Rx).as_euler('xyz')])[axis])
            g=kin.geometry_config;steps=np.rint((np.array(qa)-g.operating_home_stroke_m)/g.meters_per_step+g.operating_home_raw_steps)
            geometry.ingest(dict(monotonic_ns=epoch+round(t*1e9),raw=dict(raw_steps=steps,
                per_axis_rx_done_monotonic_ns=(epoch+np.rint(rx*1e9).astype(np.int64)).tolist(),fault_codes=[0]*6)),epoch)
        geometric=geometry.at(t)
        for label,m in models.items():
            m.advance(t,raw,dict(gB=t,gP=t,aB=t,aP=t),geometric)
            if m.p is None:continue
            u=m.unified(epoch+round(t*1e9),geometric,{},True)
            rows[label].append(np.r_[t,m.p-p,m.v-v,log(m.R@R.T),m.omega-w,geometric is None])
        if geometric is not None:conditions.append(geometric['condition'])
    metrics={}
    for label,history in rows.items():
        h=np.array(history);core=(h[:,0]>=2.)&~((h[:,0]>=5.8)&(h[:,0]<6.8))
        metrics[label]=dict(position_rmse_mm=rms(h[core,1:4])*1000,velocity_rmse_mm_s=rms(h[core,4:7])*1000,
            full_position_rmse_mm=rms(h[:,1:4])*1000,full_velocity_rmse_mm_s=rms(h[:,4:7])*1000,
            attitude_rmse_deg=rms(h[core,7:10])*180/np.pi,omega_rmse_deg_s=rms(h[core,10:13])*180/np.pi,
            missing_geometry_outputs=int(sum(h[:,-1])),max_loss_position_error_mm=float(np.max(np.linalg.norm(h[(h[:,0]>=6.)&(h[:,0]<6.8),1:4],axis=1))*1000),
            evaluation='known synthetic truth; 2s startup and 1s around injected gap excluded ONLY from core RMS; full errors retained',
            source='synthetic',hardware_write_count=0)
        np.savez_compressed(out/(label+'_synthetic.npz'),data=h)
    metrics['configuration']=dict(duration_s=12,imu_hz=200,feedback_hz=50,scan_span_ms=12.5,
        quantization_m=25e-6,gyro_noise_rad_s=.0005,accel_noise_m_s2=.004,encoder_loss_s=[6.,6.3],
        normalized_jacobian_max=max(conditions),rotation_and_levers='fixed known calibration used to generate AND estimate synthetic observations; no real precision claim')
    save(out/'synthetic_metrics.json',metrics)
    return metrics

def harmonic(t,y):
    X=np.column_stack([np.sin(np.pi*t),np.cos(np.pi*t),np.ones(len(t)),t-np.mean(t)])
    c=np.linalg.lstsq(X,y,rcond=None)[0];return np.hypot(c[0],c[1]),np.arctan2(c[1],c[0])

def measured_phase(replay,out):
    prior=ROOT/'results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_02/m1'
    observations=[json.loads(l) for l in (prior/'fk_observations.jsonl').read_text().splitlines()]
    ns=np.array([r['stamp'] for r in observations],np.int64);p=np.array([r['p'] for r in observations]);results=[]
    master=ROOT/'results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150/trials'
    for axis,tag in enumerate(['X','Y','Z']):
        meta=json.loads((master/('M1-B-'+tag)/'metadata.json').read_text());lo,hi=meta['interval_monotonic_ns'];lo+=5_000_000_000;hi-=5_000_000_000
        mask=(ns>=lo)&(ns<=hi);amp,phase=harmonic((ns[mask]-lo)*1e-9,p[mask,axis])
        paths={k:prior/k for k in ['cv_fk','eskf21']};paths.update({k:replay/'m1'/k for k in ['geometry_gyro','dual_inertial']})
        for method,path in paths.items():
            z=np.load(path/'states.npz');st=z['stamp_ns'];m=(st>=lo)&(st<=hi);t=(st[m]-lo)*1e-9
            ap,ph=harmonic(t,z['p'][m,axis]);av,pv=harmonic(t,z['v'][m,axis]);delta=np.angle(np.exp(1j*(phase-ph)));dv=np.angle(np.exp(1j*(phase+np.pi/2-pv)))
            row=dict(axis=tag,method=method,position_gain_to_fk=ap/amp,position_lag_to_fk_ms=delta/np.pi*1000,
                velocity_gain_to_fk_harmonic=av/(np.pi*amp),velocity_lag_to_fk_harmonic_ms=dv/np.pi*1000,
                raw_time_position_discrepancy_mm=float(rms(z['p'][m,axis]-np.interp(st[m],ns,p[:,axis]))*1000),
                scope='5..55s each trial; original timestamps; FK correlated reference, no independent truth; phase diagnostic never shifts RMSE')
            results.append(row)
    save(out/'m1_phase.json',results)
    with (out/'m1_phase.csv').open('x') as f:
        w=csv.DictWriter(f,fieldnames=list(results[0]));w.writeheader();w.writerows(results)
    return results

def simulation_summary(sim,sensor,out):
    results=[]
    for family,root in [('actuator_sweeps',sim),('sensor_in_loop',sensor)]:
        for path in sorted(root.glob('*/metrics.json')):
            r=json.loads(path.read_text());h=np.load(path.parent/'trajectory.npz')['trajectory'];r.update(family=family,case=path.parent.name,
                actual_acceleration_max_m_s2=float(abs(np.diff(h[:,13:19],axis=0)/.005).max()),
                command_acceleration_max_m_s2=float(abs(np.diff(h[::4,25:31],axis=0)/.02).max()))
            results.append(r)
    save(out/'simulation_summary.json',results)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for mode in ['none','feedforward','pd']:
        h=np.load(sensor/mode/'trajectory.npz')['trajectory']
        for i in range(3):axes[i,0].plot(h[:,0],h[:,1+i]*1000,label=mode);axes[i,1].plot(h[:,0],h[:,4+i]*180/np.pi,label=mode)
    for i in range(3):axes[i,0].set_ylabel('XYZ'[i]+' world error mm');axes[i,1].set_ylabel('rotation vector '+'xyz'[i]+' error deg')
    axes[0,0].legend();fig.suptitle('Synthetic six-DOF sensor-in-loop: NOT hardware validation');fig.tight_layout();fig.savefig(out/'simulation_six_dof.png',dpi=150);plt.close(fig)
    return results

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--replay',type=Path,required=True);p.add_argument('--sim',type=Path,required=True);p.add_argument('--sensor-sim',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    synthetic(a.out);measured_phase(a.replay,a.out);simulation_summary(a.sim,a.sensor_sim,a.out)
