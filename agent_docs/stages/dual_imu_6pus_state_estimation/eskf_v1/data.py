"""Immutable input loading, existing per-axis aligner/FK, causal availability."""
from dataclasses import dataclass
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
from reuse import load_jsonl,channel,SixAxisAsynchronousAligner,Analytical6PusKinematicsBaseline


def clean(rows):
    result=[];last=-1;rejected=0
    for row in rows:
        if row['monotonic_ns']<=last:rejected+=1;continue
        result.append(row);last=row['monotonic_ns']
    return result,rejected


@dataclass
class Dataset:
    name: str
    base: list
    platform: list
    joints: list
    metadata: dict
    source: str
    issues: dict


def load(session,name=None):
    session=Path(session)
    if not (session/'base_imu.jsonl').exists():session=next((session/'raw').glob('*/metadata.json')).parent
    records={};issues={}
    for key in ['base_imu','platform_imu','joint_feedback']:
        rows,bad=load_jsonl(session/(key+'.jsonl'));records[key],reject=clean(rows)
        issues[key]=dict(read=bad,nonincreasing_rejected=reject)
    return Dataset(name or session.name,records['base_imu'],records['platform_imu'],records['joint_feedback'],
        json.loads((session/'metadata.json').read_text()),str(session.resolve()),issues)


def prepare_fk(data,static,mode='causal',max_age_ms=150.):
    """One update per arriving six-axis record, not repeated independent 200Hz FK.

    Observation epoch = subscriber availability. Per-axis age error is explicitly
    modeled in Sigma_q. This is not hardware-sample synchronization or delay replay.
    """
    align=SixAxisAsynchronousAligner(data.joints,data.metadata['geometry'])
    baseline=Analytical6PusKinematicsBaseline();guess=None;observations=[];invalid=[]
    a=data.metadata['geometry']['actuator'];step=float(a['meters_per_step'])
    train=[r['raw']['raw_steps'] for r in static.joints if r['monotonic_ns']<=static.joints[0]['monotonic_ns']+30_000_000_000]
    sample_cov=np.cov(np.asarray(train)*step,rowvar=False)
    # Uniform one-LSB quantization is a model; static zeros do not mean certainty.
    sigma_q=sample_cov+np.eye(6)*(step**2/12)
    previous=None
    for number,row in enumerate(data.joints):
        t=row['monotonic_ns'];item=align.align(t,method='causal_zoh' if mode=='causal' else 'offline_linear',max_age_ns=int(max_age_ms*1e6))
        if not item.is_valid:invalid.append(dict(index=number,stamp=t,reason='invalid_or_stale_axis'));continue
        try:
            fk=baseline.kin.forward_kinematics_with_metrics(item.q_meters,initial_guess=guess)
            if not fk.converged:raise ValueError('FK did not converge')
            guess=fk.pose;p=np.asarray(fk.position_m);R=np.asarray(fk.rotation_matrix)
            J,_=baseline.compute_constraint_jacobian(item.q_meters,fk.pose);S=np.linalg.solve(J,np.eye(6))
            qdot=np.zeros(6)
            if previous is not None:
                dt=(item.left_stamps_ns-previous.left_stamps_ns)*1e-9
                ok=dt>0;qdot[ok]=(item.q_meters[ok]-previous.q_meters[ok])/dt[ok]
            previous=item
            age=np.maximum(item.data_ages_ms,0)*1e-3
            R0=S@sigma_q@S.T+np.diag([.00010**2]*3+[np.deg2rad(.10)**2]*3)
            Rc=R0+S@np.diag((qdot*age)**2)@S.T
            observations.append(dict(stamp=t,index=number,p=p,R=R,covariance=(Rc+Rc.T)/2,
                covariance_uninflated=(R0+R0.T)/2,raw_steps=item.raw_steps_interp,
                q=item.q_meters,axis_age_ms=item.data_ages_ms,axis_left_stamp=item.left_stamps_ns,
                axis_right_stamp=item.right_stamps_ns,source_available=item.source_available_ns,
                scan_span_ms=item.source_scan_spans_ms,noncausal=item.noncausal,
                fk_residual_m=float(fk.max_residual_m) if hasattr(fk,'max_residual_m') else None,
                jacobian_condition=float(np.linalg.cond(J))))
        except (ValueError,np.linalg.LinAlgError) as exc:invalid.append(dict(index=number,stamp=t,reason=str(exc)))
    return observations,dict(rejected=invalid,aligner_rejected=align.rejected,
        q_covariance_model_m2=sigma_q.tolist(),geometry_status=data.metadata['geometry'].get('status'),
        pose_covariance_floor='engineering prior: 0.10mm, 0.10deg; not calibrated absolute accuracy',
        age_model='diag((causal qdot * each axis age)^2); conservative error scale, not known independent Gaussian latency',
        epoch='subscriber arrival; individual host RX ages retained, no invented device sample time')


class Slots:
    def __init__(self):self.data={};self.invalid=0
    def ingest(self,sensor,row):
        for name,code in [('angular_velocity','g'),('linear_acceleration','a')]:
            v,ok=channel(row,name);self.invalid+=not ok
            # An explicit invalid/partial current observation invalidates its slot.
            self.data[code+sensor]=dict(value=v if ok else None,stamp=row['monotonic_ns'],sequence=row['sequence'])
    def sample(self,now,max_age_ns=25_000_000):
        out={};age={};provenance={}
        for key in ['gB','gP','aB','aP']:
            r=self.data.get(key);a=None if r is None else now-r['stamp']
            out[key]=None if r is None or a<0 or a>max_age_ns else r['value']
            age[key]=None if a is None else a/1e6;provenance[key]=None if r is None else r['stamp']
        return out,age,provenance


class OfflineInterpolator:
    """Explicit noncausal per-channel linear interpolation; no extrapolation."""
    def __init__(self,data):
        self.arrays={}
        for sensor,rows in [('B',data.base),('P',data.platform)]:
            for code,name in [('g','angular_velocity'),('a','linear_acceleration')]:
                times=[];values=[]
                for r in rows:
                    v,ok=channel(r,name)
                    if ok:times.append(r['monotonic_ns']);values.append(v)
                self.arrays[code+sensor]=(np.asarray(times,np.int64),np.asarray(values))
    def sample(self,now):
        result={};age={};source={}
        for key,(times,values) in self.arrays.items():
            k=int(np.searchsorted(times,now,side='right'))-1
            if k>=0 and times[k]==now:
                result[key]=values[k].copy();age[key]=0.;source[key]=int(times[k]);continue
            if k<0 or k+1>=len(times) or times[k+1]-times[k]>25_000_000:
                result[key]=None;age[key]=None;source[key]=None;continue
            alpha=(now-int(times[k]))/int(times[k+1]-times[k]);result[key]=values[k]*(1-alpha)+values[k+1]*alpha
            age[key]=(now-int(times[k]))/1e6;source[key]=int(times[k+1])
        return result,age,source
