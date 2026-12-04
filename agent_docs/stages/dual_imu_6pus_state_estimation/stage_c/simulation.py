"""Known-truth six-DOF kinematics + coupled second-order actuator Mock plant.

Plant parameters are declared hypotheses, not fitted/qualified hardware bandwidth.
No force driver is imported. Constraint/rejection events are kept, not hidden.
"""
import argparse
from reuse_c import *
from control import *

def disturbance(t,scale=1.):
    f=np.array([.31,.43,.53,.37,.47,.59]);phase=np.array([0.,.7,1.4,.3,.9,1.5]);amp=scale*np.r_[[.0007]*3,[np.deg2rad(.5)]*3]
    # Smooth zero-start envelope; derivatives computed on known analytic signal.
    def pose(u):
        x=np.clip(u/2.,0,1);en=x**3*(10-15*x+6*x*x);z=amp*en*np.sin(2*np.pi*f*u+phase)
        return z[:3],exp(z[3:])
    p,R=pose(t);h=1e-4;p0,R0=pose(t-h);p1,R1=pose(t+h)
    return p,R,(p1-p0)/(2*h),log(R1@R0.T)/(2*h), (p1-2*p+p0)/(h*h)

def simulate(seconds=12.,wn=12.,delay=.02,mode='pd',scale=1.,world_source='external_reference',out=None,estimated_feedback=False):
    baseline=Analytical6PusKinematicsBaseline();kin=baseline.kin;q0=np.array(kin.geometry_config.operating_home_stroke_m)
    home=kin.forward_kinematics_with_metrics(q0);p0=np.array(home.position_m);R0=np.array(home.rotation_matrix)
    q=q0.copy();qd=np.zeros(6);governor=ReferenceGovernor(q0,kin);controller=TaskPD();band=BandLimitedTranslation();history=[];queue=[];qcmd=q0.copy();guess=home.pose
    if estimated_feedback:
        import yaml
        from estimation import GeometryStream,MechanicalObserver
        from synthetic_sensors import SyntheticPair
        b=bundle();pair=SyntheticPair(b);observer=MechanicalObserver(b,accel_gain=0.);proxy=GeometryStream(yaml.safe_load(kin.geometry_config.path.read_text()))
        sampled_q=[]
    C=.96*np.eye(6)+.04*np.ones((6,6));rejects=0;saturations=0;dt=.005;prev_p=p0.copy();prev_R=R0.copy()
    for k,t in enumerate(np.arange(0,seconds,dt)):
        pb,Rb,vb,wb,ab=disturbance(t,scale)
        # Exact FK is the mock sensor; optional world position comes from a declared source.
        f=kin.forward_kinematics_with_metrics(q,initial_guess=guess);guess=f.pose;p=np.array(f.position_m);R=np.array(f.rotation_matrix)
        J,Jn=baseline.compute_constraint_jacobian(q,f.pose);twist=np.linalg.solve(J,qd)
        u=UnifiedState(state_stamp=round(t*1e9),publish_stamp=round(t*1e9),r_BP_m=p,R_BP=R,rdot_BP_m_s=twist[:3],omega_rel_B_rad_s=twist[3:],quality='normal')
        feedback_available=True
        if estimated_feedback:
            raw=pair.sample(t,pb,Rb,vb,wb,ab,p,R,twist[:3],twist[3:]);sampled_q.append((t,q.copy()))
            if k%4==0:
                rx=t-np.arange(5,-1,-1)*.0025;qt=np.array([[np.interp(x,[v[0] for v in sampled_q],[v[1][i] for v in sampled_q]) for i in range(6)] for x in rx])
                qa=qt[np.arange(6),np.arange(6)];g=kin.geometry_config
                steps=np.rint((qa-np.array(g.operating_home_stroke_m))/g.meters_per_step+np.array(g.operating_home_raw_steps))
                epoch=100_000_000_000
                proxy.ingest(dict(monotonic_ns=epoch+round(t*1e9),raw=dict(raw_steps=steps,per_axis_rx_done_monotonic_ns=(epoch+np.rint(rx*1e9).astype(np.int64)).tolist(),fault_codes=[0]*6)),epoch)
            geometry=proxy.at(t);observer.advance(t,raw,dict(gB=t,gP=t,aB=t,aP=t),geometry)
            feedback_available=observer.p is not None
            if feedback_available:u=observer.unified(round(t*1e9),geometry,{},True)
        if world_source=='band_limited':estimate_p,estimate_v=band.update(ab,dt)
        elif world_source=='band_bias':estimate_p,estimate_v=band.update(ab+np.array([.02,0.,0.]),dt)
        else:estimate_p,estimate_v=pb,vb
        base=BaseReference(round(t*1e9),Rb,estimate_p,estimate_v,Rb.T@wb,'external_reference' if world_source=='external_reference' else 'band_limited')
        if k%4==0 and feedback_available:
            if mode=='none':target_p,target_R=p0,R0
            elif mode=='feedforward':target_p,target_R,*_=desired_relative(p0,R0,base)
            else:target_p,target_R=controller.reference(p0,R0,base,u)
            try:
                ref=governor.update(target_p,target_R,.020);saturations+=ref['saturated'];queue.append((t+delay,ref['q']))
            except ValueError:rejects+=1  # explicit rejected command, last valid reference retained
        while queue and queue[0][0]<=t+1e-9:qcmd=queue.pop(0)[1]
        acc=wn**2*C@(qcmd-q)-2*.9*wn*qd
        q+=qd*dt+.5*acc*dt*dt;qd+=acc*dt
        if np.any(q<governor.low) or np.any(q>governor.high):raise RuntimeError('mock actuator crossed working limits')
        pw=pb+Rb@p;Rw=Rb@R
        history.append(np.r_[t,pw-p0,log(Rw@R0.T),q,qd,governor.q,governor.v,np.linalg.cond(Jn)])
    h=np.asarray(history);steady=h[:,0]>=3
    result=dict(mode=mode,estimated_feedback=estimated_feedback,world_source=world_source,actuator_wn_rad_s=wn,command_delay_s=delay,scale=scale,
        world_position_rms_m=rms(h[steady,1:4]),world_rotation_rms_rad=rms(h[steady,4:7]),
        max_command_speed_m_s=np.max(abs(h[:,25:31])) if h.shape[1]>31 else None,
        reference_saturations=saturations,rejected_commands=rejects,q_min=h[:,7:13].min(0),q_max=h[:,7:13].max(0),
        actual_speed_max_m_s=np.max(abs(h[:,13:19])),actual_acceleration_max_m_s2=np.max(abs(np.diff(h[:,13:19],axis=0)/dt)),
        command_acceleration_max_m_s2=np.max(abs(np.diff(h[::4,25:31],axis=0)/.020)),normalized_jacobian_max=h[:,-1].max(),
        hardware_write_count=0,evidence='SIMULATION_ONLY: coupled actuator dynamics hypothesis, exact mock FK; not native force-control performance')
    if out:
        out=Path(out);out.mkdir(parents=True,exist_ok=False);np.savez_compressed(out/'trajectory.npz',trajectory=h);save(out/'metrics.json',result)
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);results=[]
    cases=[(12.,.02,'external_reference',1.),(8.,.04,'external_reference',1.),(20.,0.,'external_reference',1.),(12.,.02,'band_limited',1.),(12.,.02,'band_bias',1.),(12.,.02,'external_reference',20.)]
    for i,(w,d,source,scale) in enumerate(cases):
        for mode in ['none','feedforward','pd']:
            print('SIM',i,mode,flush=True);results.append(simulate(wn=w,delay=d,mode=mode,scale=scale,world_source=source,out=a.out/f'{i}_{mode}'))
    save(a.out/'comparison.json',results)
