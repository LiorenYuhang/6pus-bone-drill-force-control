"""Joint dynamic observability of encoder, geometry and both IMU error modes."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation

from benchmark import RawFK, write_json
from evaluate_formal_disturbance import bracket_valid, consecutive, stream
from evaluate_velocity import MotionCase, acquisition
from filter51 import inertial
from historical import ARCHIVE, archive_inputs
from identify import LABELS, SCALE, pose_rows
from real_identify import sampled_positions
from scenarios import CAPTURE, STEP, calibration
from v5_filter import cross_matrix as skew

LABELS = LABELS + ['encoder_t'] + [
    f'{group}_{side}_{axis}' for group in ('gyro_bias','mount','accel_bias','lever')
    for side in ('B','P') for axis in ('x','y','z')
] + ['clock_B','clock_P']
RATE_SCALE=np.deg2rad(2.)
ACCEL_SCALE=.10
GROUPS=dict(zero=range(6), geometry=range(6,11), direction=range(11,17), encoder_time=[17],
            gyro_bias=range(18,24), mount=range(24,30), accel_bias=range(30,36),
            lever=range(36,42), imu_time=range(42,44))
N=len(LABELS)


def sampled_imu(rows, key, cov, t, epoch, cal, side):
    source,x,_=stream(rows,key,cov,epoch)
    value=np.column_stack([np.interp(t,source,v) for v in x.T])
    bias=cal['biases'][('gyro_bias_' if key=='gyro_rad_s' else 'accel_bias_')+side]
    value=(value-bias)@np.asarray(cal[f'C_{side}_I{side}']).T
    value[~bracket_valid(source,t)]=np.nan
    return value


def smooth(y,deriv=0):
    return savgol_filter(y,7,3,deriv=deriv,delta=.02,axis=0)


def setup_block(q,w,f,model,cal):
    q=smooth(q)
    w, f = smooth(w), smooth(f)
    qd=smooth(q,1)
    alpha=smooth(w,1)
    aw=smooth(w,2)
    df=smooth(f,1)
    m=len(q)
    p,J,R,dx=[],[],[],[]
    for pos,vel in zip(q,qd):
        q_m=.05+(pos-1000)*STEP
        solution,j,_,geom = pose_rows(model,q_m)
        # Differentiable branch signature used solely to test dependence.
        direction = np.tanh(vel/35.)
        G=np.column_stack((np.eye(6),geom,-np.diag(direction)))*SCALE
        G=np.column_stack((G,vel*STEP*.005))
        dx.append(np.linalg.solve(j,G))
        p.append(solution.position_m)
        R.append(solution.rotation_matrix)
        J.append(j)
    p,R,J,dx=map(np.asarray,(p,R,J,dx))
    xi=np.linalg.solve(J,(qd*STEP)[...,None])[...,0]
    v,omega=xi[:,:3],xi[:,3:]
    a_fk=smooth(v,1)
    dv=smooth(dx,1)
    da=smooth(dx,2)
    L=np.array([cal['l_B_m'],cal['l_P_m']])
    E, residual=[],[]
    for i in range(5,m-5,2):
        if np.linalg.norm(qd[i])<25.:
            continue
        B,P=w[i]
        ab,ap=alpha[i]
        AB=skew(ab)+skew(B)@skew(B)
        AP=skew(ap)+skew(P)@skew(P)
        W=skew(B)
        u=np.r_[w[i],f[i],alpha[i]].reshape(6,3)
        actual,terms,Au=inertial(p[i],v[i],R[i],u,L,1.,np.zeros(3))
        Ap,Av,Ar=terms
        angle_err=dx[i,3:]
        Wx=np.zeros((3,N))
        Ax=np.zeros((3,N))
        Wx[:,:18]=dv[i,3:] + (skew(R[i]@P)-skew(omega[i]))@angle_err
        Ax[:,:18]=da[i,:3]-Ap@dx[i,:3]-Av@dv[i,:3]-Ar@angle_err
        perturb=np.zeros((18,N))
        sample_noise=np.deg2rad(.1)
        attitude_scale=np.deg2rad(.25)
        for side in (0,1):
            s=slice(3*side,3*(side+1))
            sf=slice(6+3*side,9+3*side)
            sa=slice(12+3*side,15+3*side)
            bias_col=slice(18+3*side,21+3*side)
            mount_col=slice(24+3*side,27+3*side)
            accel_col=slice(30+3*side,33+3*side)
            clock=42+side
            perturb[s,bias_col]=np.eye(3)*sample_noise
            perturb[s,mount_col]=-skew(w[i,side])*attitude_scale
            perturb[sf,mount_col]=-skew(f[i,side])*attitude_scale
            perturb[sa,mount_col]=-skew(alpha[i,side])*attitude_scale
            perturb[sf,accel_col]=np.eye(3)*.05
            perturb[s,clock]=alpha[i,side]*.005
            perturb[sf,clock]=df[i,side]*.005
            perturb[sa,clock]=aw[i,side]*.005
        Wx+=perturb[:3]-R[i]@perturb[3:6]
        Ax-=Au@perturb
        Ax[:,36:39]-=AB*.005
        Ax[:,39:42]+=R[i]@AP*.005
        E.append(np.vstack((Wx/RATE_SCALE,Ax/ACCEL_SCALE)))
        residual.append(np.r_[(omega[i]-(R[i]@P-B))/RATE_SCALE,(a_fk[i]-actual)/ACCEL_SCALE])
    return E,residual


def construct(both,joints,epoch,end,cal,geo):
    t=np.arange(.1,(end-epoch)*1e-9,.02)
    q=sampled_positions(joints,t,epoch)
    arrays={}
    for side,label in [('B','base'),('P','platform')]:
        arrays[side]=[sampled_imu(both[label],key,cov,t,epoch,cal,side)
            for key,cov in [('gyro_rad_s','angular_velocity_covariance'),('acceleration_m_s2','linear_acceleration_covariance')]]
    ws,fs=(np.stack((arrays['B'][i],arrays['P'][i]),axis=1) for i in (0,1))
    valid=np.isfinite(np.column_stack((q,ws.reshape(-1,6),fs.reshape(-1,6)))).all(1)
    model=RawFK(cal,geo).geometry.baseline
    A,b=[],[]
    for i,j in consecutive(valid):
        if j-i<14:
            continue
        e,r=setup_block(q[i:j],ws[i:j],fs[i:j],model,cal)
        A.extend(e)
        b.extend(r)
    return np.asarray(A),np.asarray(b)


def real(folder):
    both,joints,q,cal,geo,*_=archive_inputs(folder)
    return construct(both,joints,q[0],q[-1],cal,geo)


def synthetic(case):
    cal,geo=calibration()
    imu,joints,_,q,*_=acquisition(case,cal)
    both={s:[r for r in imu if r['sensor']==s] for s in ('base','platform')}
    return construct(both,joints,q[0],q[-1],cal,geo)


def spectra(A):
    _,s,Vh=np.linalg.svd(A,full_matrices=False)
    ratio=s/s[0]
    retained=ratio>=.01
    recover=np.sum(Vh[retained]**2,axis=0)
    a=A/np.maximum(np.linalg.norm(A,axis=0),1e-15)
    gram=a.T@a
    # Exclude self and explicitly zero columns, where a cosine has no meaning.
    pairs={}
    for key,I in GROUPS.items():
        for other,J in GROUPS.items():
            if key>=other:
                continue
            block=gram[np.ix_(I,J)]
            i,j=np.unravel_index(np.argmax(abs(block)),block.shape)
            pairs[f'{key} vs {other}']=[LABELS[I[i]],LABELS[J[j]],float(block[i,j])]
    return dict(relative_singular_values=ratio,rank_1e3=int((ratio>=.001).sum()),
        rank_1e2=int(retained.sum()),retained_parameter_fraction=recover,
        strongest_group_cosines=pairs,weak_vectors=dict(zip(LABELS,Vh[-1])))


def report(out,workers):
    sources={
        'A_formal':next(CAPTURE.parent.glob('A_formal_*Z')),
        'A_retry':next(CAPTURE.parent.glob('A_retry_*Z')),
        'B_formal':next(CAPTURE.parent.glob('B_formal_*Z')),
        'B_retry':CAPTURE,
    }
    for key,prefix in [('A085','ccsv_a085_live_20261203_100018_'),
                       ('Shadow_dyn1','ccsv_a087_run2_dyn1b_'),('Shadow_dyn3','ccsv_a087_run4_dyn3_')]:
        sources[key]=next(x for x in ARCHIVE.glob(prefix+'*') if x.is_dir())
    sim={'slow':MotionCase(25013,'single',.31,1.9,play=1.4),
        'broad':MotionCase(25021,'reverse',1.4,2.,play=2.1,skew_ms=9.,scan_ms=7.),
        'sweep':MotionCase(25027,'chirp',1.55,1.9,play=1.7,scan_ms=10.,timestamp_ms=3.)}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={k:pool.submit(real,p) for k,p in sources.items()}
        jobs.update({k:pool.submit(synthetic,p) for k,p in sim.items()})
        data={k:x.result() for k,x in jobs.items()}
    summaries={}
    for key,(A,b) in data.items():
        print(key,len(A),flush=True)
        summaries[key]=dict(samples=len(A),gyro=spectra(A[:,:3,:].reshape(-1,N)),
                           combined=spectra(A.reshape(-1,N)))
    learn=('A_formal','A_retry','A085')
    A=np.concatenate([data[k][0] for k in learn]).reshape(-1,N)
    y=np.concatenate([data[k][1] for k in learn]).reshape(-1)
    modes={
        'direction_and_times':[*GROUPS['direction'],17,*GROUPS['imu_time']],
        'fixed_and_dynamic':list(range(N))
    }
    transfer={}
    for key,idx in modes.items():
        beta=np.zeros(N)
        beta[idx]=np.linalg.lstsq(A[:,idx],-y,rcond=.035)[0]
        transfer[key]=dict(parameters_scaled=beta,by_session={
            k:dict(rate_rms_standardized=np.sqrt(np.mean(z[:,:3]**2)),
                accel_rms_standardized=np.sqrt(np.mean(z[:,3:]**2)),
                after_rate_rms_standardized=np.sqrt(np.mean((z+X@beta)[:,:3]**2)),
                after_accel_rms_standardized=np.sqrt(np.mean((z+X@beta)[:,3:]**2)))
            for k,(X,z) in data.items() if k in sources})
    combined=spectra(A)
    # Gauge example: shift all encoder zero corrections and adjust the B z
    # lever by the identical metric amount. Analyze the resulting direction.
    gauge=np.zeros(N)
    gauge[:6]=1.
    gauge[38]=STEP/.005
    gauge_norm=np.linalg.norm(A@gauge)/(np.linalg.norm(A,ord=2)*np.linalg.norm(gauge))
    write_json(out/'observability.json',dict(hardware_write_count=0,labels=LABELS,
        development_sessions=list(learn),sessions=summaries,development_spectrum=combined,
        unobservable_common_z_plus_lever_norm=gauge_norm,transfer=transfer,
        assumptions='Local sensitivity given nominal FK, centered offline difference and physical parameter scaling'))
    fig,ax=plt.subplots(figsize=(9,5),layout='constrained')
    for key in ('slow','broad','sweep','A_formal','B_retry','Shadow_dyn3'):
        ax.semilogy(np.maximum(summaries[key]['combined']['relative_singular_values'],1e-15),label=key)
    ax.axhline(.01,color='grey',ls='--')
    ax.set(xlabel='Singular-value index',ylabel='Relative singular value')
    ax.legend(ncols=2)
    fig.savefig(out/'joint_singular_spectra.png',dpi=155)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--workers',type=int,default=3)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    report(args.out,args.workers)
