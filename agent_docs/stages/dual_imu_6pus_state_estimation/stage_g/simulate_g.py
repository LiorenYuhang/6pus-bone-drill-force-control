"""Coupled six-DOF known-truth simulation; NOT an identified motor/plant model."""
from g_adapter import *
from synthetic_sensors import SyntheticPair
from estimation import CausalLine
from control import TaskPD,BandLimitedTranslation,BaseReference
from control_adapter import IncrementalTranslation
from optimizations import TimedCoordinatedReference
from pus6_force_control.dual_imu_attitude import load_attitude_parameters,PositionLadrcAttitude
from evaluate_references import csv_save
import argparse
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def disturbance(t):
    u=np.clip((t-8)/2,0,1);v=np.clip((33-t)/2,0,1)
    S=lambda z:z**3*(10-15*z+6*z*z)
    envelope=S(u)*S(v);s=max(0,t-8)
    p=envelope*np.array([.005,.004,.002])*np.sin(2*np.pi*np.array([.23,.31,.41])*s)
    R=Rotation.from_rotvec(envelope*np.deg2rad([3.,2.,2.])*np.sin(2*np.pi*np.array([.19,.27,.37])*s)).as_matrix()
    return p,R


def run(method,out):
    b=bundle();e=extrinsics(b);sensors=SyntheticPair(b);kin=Analytical6PusKinematicsBaseline().kin
    gov=TimedCoordinatedReference(np.full(6,.05)) if method=='E1' else AttitudePriorityReference(np.full(6,.05));gov.budget_ns=1_000_000_000
    params=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml')
    attitude=PositionLadrcAttitude(params) if method=='E1' else MeasuredMountAttitude(params,b)
    q=np.full(6,.05);qref=q.copy();guess=None;relative_fit=CausalLine(.10);angular_fit=[CausalLine(.06,.004),CausalLine(.06,.004)]
    pair=DualTranslation(.08);old=BandLimitedTranslation();static=[];origin=None;values=[];dt=.005;lastpB=lastRB=lastvpB=None;lastR=lastr=None;gravity=np.array([0,0,-9.80665]);clock=0.;failure=None
    initial_p=gov.p.copy();initial_R=gov.R.copy();pd=TaskPD();times=[]
    for j in range(8201):
        t=j*dt;ns=1_000_000_000+j*5_000_000
        # A declared illustrative first-order actuator lag, not native PID math.
        q=qref+(q-qref)*np.exp(-dt/.12)
        fk=kin.forward_kinematics_with_metrics(q,initial_guess=guess)
        if not fk.converged:failure='synthetic FK did not converge';break
        guess=fk.pose;r=np.array(fk.position_m);R=np.array(fk.rotation_matrix);pB,RB=disturbance(t)
        if lastpB is None:vB=wB=aB=v=w=np.zeros(3)
        else:
            vB=(pB-lastpB)/dt;wB=log(RB@lastRB.T)/dt;aB=(vB-lastvpB)/dt
            v=(r-lastr)/dt;w=log(R@lastR.T)/dt
        raw=sensors.sample(t,pB,RB,vB,wB,aB,r,R,v,w);lastpB=pB.copy();lastRB=RB.copy();lastvpB=vB.copy();lastR=R.copy();lastr=r.copy()
        a=[];omega=[]
        for i,(key,C,lever,WR) in enumerate([('B',e.C_B_IB,e.l_B_m,RB),('P',e.C_P_IP,e.l_P_m,RB@R)]):
            rate=C@(raw['g'+key]-b['biases']['gyro_bias_'+key]);angular_fit[i].push(t,rate);fit=angular_fit[i].at(t);alpha=np.zeros(3) if fit is None else fit[1]
            f=C@(raw['a'+key]-b['biases']['accel_bias_'+key]);a.append(WR@(f-np.cross(alpha,lever)-np.cross(rate,np.cross(rate,lever)))+gravity);omega.append(rate)
        qmeas=.05+np.round((q-.05)/25e-6)*25e-6
        fm=kin.forward_kinematics_with_metrics(qmeas,initial_guess=guess);rm=np.array(fm.position_m);Rm=np.array(fm.rotation_matrix)
        relative_fit.push(t,rm);fit=relative_fit.at(t);vm=np.zeros(3) if fit is None else fit[1]
        d=RB@rm;d_dot=RB@(vm+np.cross(omega[0],rm));g=pair.step(ns,a[0],a[1],d,d_dot);old.update(a[0],dt);clock+=dt
        packet=dict(stamp_ns=ns,R_WB=RB.tolist(),omega_B=omega[0].tolist(),stage_g_translation=g,filter_clock_s=clock,
            filter_state=np.vstack([old.bias,old.z1,old.p]).tolist(),filter_low_rad_s=old.wl,filter_washout_rad_s=old.wh)
        if t<8:static.append(np.r_[a[0],a[1]])
        if t>=8 and origin is None:
            samples=np.array(static);origin=IncrementalTranslation(packet,samples[:,:3].mean(0)) if method=='E1' else TranslationOrigin(packet,samples[:,:3].mean(0),samples[:,3:].mean(0),samples[:,:3].var(0),samples[:,3:].var(0),len(samples))
        if j%4==0:
            sample=dict(sample_ns=ns,now_ns=ns,base_q_xyzw=Rotation.from_matrix(RB@e.C_B_IB).as_quat().tolist(),platform_q_xyzw=Rotation.from_matrix(RB@R@e.C_P_IP).as_quat().tolist())
            if j==0:attitude.capture(np.r_[initial_p,Rotation.from_matrix(initial_R).as_euler('xyz')],sample)
            target,diagnostic=attitude.update(sample);targetR=Rotation.from_euler('xyz',target[3:]).as_matrix();targetp=initial_p.copy()
            if origin is not None and method!='G_attitude_only':
                base=origin.get(packet)
                state=UnifiedState(ns,ns,rm,Rm,vm,np.zeros(3),np.eye(12).tolist(),{},StateQuality.NORMAL,{},source='synthetic_quantized_FK')
                targetp,_=pd.reference(initial_p,initial_R,base,state)
            try:
                result=gov.update(targetp,targetR,.02);qref=result['q'].copy()
            except Exception as exc:failure=dict(t=t,reason=str(exc));break
            values.append([t,*pB,*log(RB),*(pB+RB@r-initial_p),*log(RB@R@initial_R.T),*q,*qref,*result['qd'],*result['qdd']])
    x=np.array(values);sel=(x[:,0]>=10)&(x[:,0]<=31);write=out/(method+'.npz');np.savez_compressed(write,values=x)
    metrics=dict(method=method,samples=len(x),failure=failure,base_RMS_mm=(rms(x[sel,1:4])*1000).tolist(),world_platform_RMS_mm=(rms(x[sel,7:10])*1000).tolist(),
        base_RMS_deg=np.rad2deg(rms(x[sel,4:7])).tolist(),world_platform_RMS_deg=np.rad2deg(rms(x[sel,10:13])).tolist(),
        reference_max_mm_s=float(1000*max(abs(x[:,25:31]).flat)),reference_max_mm_s2=float(1000*max(abs(x[:,31:37]).flat)),
        actuator_q_min_m=float(np.min(x[:,13:19])),actuator_q_max_m=float(np.max(x[:,13:19])),hardware_write_count=0,
        plant='synthetic exact geometry + quantized encoder + illustrative first-order 120ms actuator, NOT identified hardware or native PID simulation')
    return metrics


def main(out):
    out.mkdir(parents=True,exist_ok=False);metrics=[run(m,out) for m in ['E1','G_attitude_only','G']];save(out/'metrics.json',metrics)
    csv_save(out/'metrics.csv',[{k:json.dumps(v) if isinstance(v,(list,dict)) else v for k,v in r.items()} for r in metrics])
    fig,ax=plt.subplots(2,3,figsize=(13,7))
    for m in metrics:
        x=np.load(out/(m['method']+'.npz'))['values']
        for i in range(3):ax[0,i].plot(x[:,0],1000*x[:,7+i],label=m['method']);ax[1,i].plot(x[:,0],np.rad2deg(x[:,10+i]),label=m['method'])
    for i in range(3):ax[0,i].set_title('XYZ'[i]+' world error mm');ax[1,i].set_title(['Roll','Pitch','Yaw'][i]+' world error deg')
    for a in ax.flat:a.legend();a.grid();a.set_xlabel('s')
    fig.tight_layout();fig.savefig(out/'simulation.png',dpi=140)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);main(p.parse_args().out)
