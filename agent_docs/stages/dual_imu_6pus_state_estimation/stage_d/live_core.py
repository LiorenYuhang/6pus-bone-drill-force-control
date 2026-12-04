"""Stage C geometry_gyro in a host-time live adapter; no hardware transport."""
import sys,time
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'stage_c'))
from reuse_c import *
from estimation import GeometryStream,MechanicalObserver
from base_disturbance import BaseDisturbance
from control import BandLimitedTranslation
HERE=Path(__file__).resolve().parent

class RecordedBandFilter(BandLimitedTranslation):
    """Same Stage C dynamics; expose actual internal state for a continuous origin change."""
    def __init__(self):super().__init__();self.elapsed=0.;self.last_input=np.zeros(3)
    def update(self,a,dt):
        self.last_input=np.asarray(a).copy();self.elapsed+=dt
        return super().update(a,dt)

class LiveCore:
    def __init__(self,calibration,geometry):
        self.b=calibration;self.e=extrinsics(calibration);self.slots=Slots()
        self.geometry=GeometryStream(geometry);self.observer=MechanicalObserver(calibration,accel_gain=0.)
        self.origin=None;self.quaternions={};self.q0={};self.gravity_samples=[];self.base_filter=None
        self.latest_joint=None;self.last_joint=None;self.latest_base=None;self.base_input_stamp=None
        self.sequence=0;self.last_state=None
    def imu(self,sensor,row):
        if self.origin is None:self.origin=row['monotonic_ns']
        self.slots.ingest(sensor,row)
        q=row['raw'];values=np.array([q['orientation'][k] for k in 'xyzw'])
        if q['orientation_covariance'][0]>=0 and np.isfinite(values).all() and np.linalg.norm(values)>1e-9:
            R=Rotation.from_quat(values).as_matrix();self.quaternions[sensor]=(row['monotonic_ns'],R)
            self.q0.setdefault(sensor,R)
    def joint(self,row):self.latest_joint=row
    def step(self,now):
        start=time.monotonic_ns()
        if self.origin is None:return None
        t=(now-self.origin)*1e-9
        if self.latest_joint is not None and self.latest_joint['monotonic_ns']!=self.last_joint:
            self.geometry.ingest(self.latest_joint,self.origin);self.last_joint=self.latest_joint['monotonic_ns']
        raw,age,sources=self.slots.sample(now)
        relative_sources={k:None if v is None else (v-self.origin)*1e-9 for k,v in sources.items()}
        g=self.geometry.at(t);self.observer.advance(t,raw,relative_sources,g)
        if 'B' not in self.quaternions:return None
        qb_stamp,qb=self.quaternions['B'];C=self.e.C_B_IB
        RWB=C@self.q0['B'].T@qb@C.T
        if raw['aB'] is not None and sources['aB']!=getattr(self,'last_gravity_stamp',None) and self.base_filter is None:
            f=C@(raw['aB']-np.array(self.b['biases']['accel_bias_B']))
            self.gravity_samples.append(RWB@f);self.last_gravity_stamp=sources['aB']
            if len(self.gravity_samples)>=40:
                direction=np.mean(self.gravity_samples,axis=0)
                # Initialize a LOCAL static specific-force reference, retaining
                # its measured magnitude and residual bias. Normalizing to an
                # assumed g would turn the observed ~0.09m/s² residual in prior
                # logs into an unsolicited centimetre-scale startup command.
                # No calibration/bias file is changed; this is not a new gravity
                # or accelerometer calibration or an absolute acceleration claim.
                self.gravity_W=-direction
                self.base_filter=BaseDisturbance(self.b,gravity_W_m_s2=self.gravity_W)
                self.base_filter.filter=RecordedBandFilter()
        if self.base_filter is not None and raw['gB'] is not None and raw['aB'] is not None and sources['gB']!=self.base_input_stamp:
            base=self.base_filter.update(sources['gB'],RWB,raw['gB'],raw['aB']);self.base_input_stamp=sources['gB']
            if base is not None:self.latest_base=base
        if self.observer.p is None or self.latest_base is None:return None
        imu_valid=all(raw[k] is not None for k in ['gB','gP','aB','aP'])
        u=self.observer.unified(now,g,dict(age,fk_ms=None if self.geometry.latest is None else (t-self.geometry.latest['t'])*1000),imu_valid)
        base=self.latest_base;band=self.base_filter.filter
        result=dict(sequence=self.sequence,state_stamp_ns=now,publish_stamp_ns=time.monotonic_ns(),
            p=u.r_BP_m,R=u.R_BP,v=u.rdot_BP_m_s,omega=u.omega_rel_B_rad_s,quality=u.quality.value,
            covariance=u.covariance,data_age_ms=u.data_age,measurement_validity=u.measurement_validity,
            imu_source_ns=sources,base_quaternion_stamp_ns=qb_stamp,
            base=dict(stamp_ns=base.stamp_ns,R_WB=RWB,p_WB=base.p_WB,v_WB=base.v_WB,omega_B=base.omega_B,
                translation_status='band_limited',gravity_W_m_s2=self.gravity_W,a_W=band.last_input,
                filter_state=np.vstack([band.bias,band.z1,band.p]),filter_clock_s=band.elapsed,
                filter_low_rad_s=band.wl,filter_washout_rad_s=band.wh),
            platform_rotation_increment=None if 'P' not in self.quaternions else self.e.C_P_IP@self.q0['P'].T@self.quaternions['P'][1]@self.e.C_P_IP.T,
            joint=None if g is None else dict(stamp_ns=g['stamp'],axis_rx_ns=g['axis_rx_ns'],axis_age_ms=g['axis_age_ms'],scan_span_ms=g['scan_span_ms'],condition=g['condition']),
            compute_duration_ns=time.monotonic_ns()-start,method='geometry_gyro',world_translation_valid=False)
        self.sequence+=1;self.last_state=serializable(result);return self.last_state

def relative_from_packet(packet):
    return UnifiedState(int(packet['state_stamp_ns']),int(packet['publish_stamp_ns']),packet['p'],packet['R'],packet['v'],packet['omega'],
        packet['covariance'],packet['data_age_ms'],packet['quality'],packet['measurement_validity'],source='Stage_D_live_geometry_gyro')
