"""Common-window comparisons; never call derived FK velocity independent truth."""
import argparse
from reuse_c import *
sys.path.insert(0,str(HERE.parent/'extrinsic_calibration'))
from continuous import PoseSpline

def analyze(root,out):
    out.mkdir(parents=True,exist_ok=False);results={}
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for name in ['e0','m1','stage_a','stage_b']:
        directory=root/name;prior=ROOT/'results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_02'/name
        fk=[json.loads(l) for l in (prior/'fk_observations.jsonl').read_text().splitlines()];fk_ns=np.array([r['stamp'] for r in fk],np.int64);origin=int(fk_ns[0])
        t=(fk_ns-origin)*1e-9;p=np.array([r['p'] for r in fk]);R=np.array([r['R'] for r in fk]);spline=PoseSpline(t,p,R,.20)
        lo=origin+(30_000_000_000 if name=='e0' else 5_000_000_000);hi=int(fk_ns[-1])-100_000_000
        methods={};fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
        paths={m:prior/m for m in ['cv_fk','eskf21','fk_only']};paths.update({m:directory/m for m in ['geometry_gyro','dual_inertial']})
        for method,path in paths.items():
            z=np.load(path/'states.npz');stamp=z['stamp_ns'];mask=(stamp>=lo)&(stamp<=hi)
            pp=z['p'][mask];vv=z['v'][mask];tt=(stamp[mask]-origin)*1e-9;rr=Rotation.from_quat(z['q_xyzw'][mask]).as_matrix();omega=z['omega'][mask]
            dt=np.diff(stamp[mask])*1e-9;pv=np.diff(pp,axis=0)/dt[:,None]-.5*(vv[1:]+vv[:-1]);rw=Rotation.from_matrix(rr[1:]@rr[:-1].transpose(0,2,1)).as_rotvec()/dt[:,None]-.5*(omega[1:]+omega[:-1])
            reference=spline(tt);records=[json.loads(l) for l in (path/'innovations.jsonl').read_text().splitlines()]
            er=[r.get('residual_p',r.get('innovation',[])[:3]) for r in records if lo<=r['stamp']<=hi]
            methods[method]=dict(samples=int(sum(mask)),velocity_rms_mm_s=rms(vv)*1000,position_std_mm=np.std(pp,axis=0)*1000,
                pre_update_position_rms_mm=float(np.sqrt(np.mean(np.sum(np.array(er)**2,axis=1)))*1000),
                kinematic_velocity_discrepancy_mm_s=rms(vv-reference['v'])*1000,
                kinematic_attitude_discrepancy_deg=rms(Rotation.from_matrix(rr@reference['R'].transpose(0,2,1)).as_rotvec())*180/np.pi,
                p_dot_v_consistency_mm_s=rms(pv)*1000,R_dot_omega_consistency_deg_s=rms(rw)*180/np.pi,
                max_position_increment_mm=np.max(np.linalg.norm(np.diff(pp,axis=0),axis=1))*1000,
                velocity_unavailable=int((~np.isfinite(vv).all(axis=1)).sum()),core_window_ns=[lo,hi],
                full_quality_counts=dict(zip(*np.unique(z['quality'],return_counts=True))) if 'quality' in z else {},
                reference_scope='same measured FK noncausal 0.20s spline diagnostic only; not independent accuracy')
            for axis in range(3):
                axes[axis,0].plot(tt,pp[:,axis]*1000,label=method,linewidth=.8);axes[axis,1].plot(tt,vv[:,axis]*1000,label=method,linewidth=.8)
        for i in range(3):axes[i,0].set_ylabel('XYZ'[i]+' mm');axes[i,1].set_ylabel('XYZ'[i]+' mm/s')
        axes[0,0].legend(fontsize=8);fig.suptitle(name+': shared FK-covered window; NOT external truth');fig.tight_layout();fig.savefig(out/(name+'_states.png'),dpi=140);plt.close(fig)
        acceleration=np.load(directory/'acceleration_diagnostics.npz')['data'];am=(acceleration[:,0]>=lo)&(acceleration[:,0]<=hi)
        methods['inertial_diagnostic']=dict(components_rms_m_s2=rms(acceleration[am,1:].reshape(-1,4,3)),
            columns=['specific_force_difference','rotating_frame_terms','lever_terms','resulting_mechanical_acceleration'])
        results[name]=methods
    save(out/'comparison.json',results)
    import csv
    with (out/'comparison.csv').open('x') as f:
        w=csv.writer(f);w.writerow(['dataset','method','samples','prior_position_rms_mm','vx_rms_mm_s','vy_rms_mm_s','vz_rms_mm_s','pv_defect_x_mm_s','pv_defect_y_mm_s','pv_defect_z_mm_s','kinematic_v_error_x_mm_s','kinematic_v_error_y_mm_s','kinematic_v_error_z_mm_s'])
        for dataset,methods in results.items():
            for name,m in methods.items():
                if name=='inertial_diagnostic':continue
                w.writerow([dataset,name,m['samples'],m['pre_update_position_rms_mm'],*m['velocity_rms_mm_s'],*m['p_dot_v_consistency_mm_s'],*m['kinematic_velocity_discrepancy_mm_s']])
    print(out,flush=True)
    return results

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();analyze(a.root,a.out)
