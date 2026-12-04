"""Stage G additive research adapter; native Parent/Child/PID/UART unchanged."""
from bootstrap import *
from adapter import StageE1Core,StageE1Plan
from reuse_c import *
from g_translation import DualTranslation,TranslationOrigin
from g_attitude import MeasuredMountAttitude
from g_reference import AttitudePriorityReference,CommonPathStop
from collections import deque


class StageGCore(StageE1Core):
    def __init__(self,*args,translation_corner_hz=.08,**kwargs):
        super().__init__(*args,**kwargs);self.translation=DualTranslation(translation_corner_hz)
    def step(self,now):
        packet=super().step(now)
        if packet is None:return None
        packet['base']['stage_g_translation']=None
        raw,age,sources=self.slots.sample(now);t=(now-self.origin)*1e-9
        RWB=np.array(packet['base']['R_WB']);aB=aP=None
        if raw['gB'] is not None and raw['aB'] is not None:aB=np.array(packet['base']['a_W'])
        alpha=self.observer.gyros[1].at(t)
        if alpha is not None and raw['gP'] is not None and raw['aP'] is not None and 'P' in self.quaternions and 0<=now-self.quaternions['P'][0]<=25_000_000:
            increment=np.array(packet['platform_rotation_increment'])
            if not hasattr(self,'platform_world_origin'):self.platform_world_origin=RWB@np.array(packet['R'])@increment.T
            # Platform gravity uses its own fused orientation; FK tilt error
            # must not be interpreted as platform translational acceleration.
            RP=self.platform_world_origin@increment
            wP=self.e.C_P_IP@(raw['gP']-np.asarray(self.b['biases']['gyro_bias_P']))
            fP=self.e.C_P_IP@(raw['aP']-np.asarray(self.b['biases']['accel_bias_P']))
            mechanical=fP-np.cross(alpha[1],self.e.l_P_m)-np.cross(wP,np.cross(wP,self.e.l_P_m))
            aP=RP@mechanical+self.gravity_W
        d=RWB@np.array(packet['p']);d_dot=RWB@(np.array(packet['v'])+np.cross(packet['base']['omega_B'],packet['p']))
        g=self.translation.step(now,aB,aP,d,d_dot);g['input_source_ns']=dict(sources,orientation_P=None if 'P' not in self.quaternions else self.quaternions['P'][0]);g['platform_gravity_orientation']='own fused quaternion increment anchored once to initial mechanical FK'
        packet['base']['stage_g_translation']=g;packet['measurement_validity']['translation_acceleration_current_valid']=g['current_acceleration_valid'];packet['method']='geometry_gyro + dual_inertial_FK_increment'
        return packet


class StageGPlan(StageE1Plan):
    def __init__(self,*args,calibration=None,**kwargs):
        super().__init__(*args,**kwargs)
        self.calibration=bundle() if calibration is None else calibration;params=self.controller.parameters;axes=self.controller.axes
        self.controller=MeasuredMountAttitude(params,self.calibration,axes);self.controller.capture(self.initial_pose,self.source.snapshot(self.clock()))
        old=self.governor;self.governor=AttitudePriorityReference(self.initial_q,self.kinematics,old.vmax,old.amax)
        self.governor.low=old.low.copy();self.governor.high=old.high.copy()
        self.static_samples=deque(maxlen=512);self.last_static_stamp=None;self.g_stop=None
        self.translation_origin_factory=self.make_origin
    def make_origin(self,base,unused_legacy_reference):
        if len(self.static_samples)<20:raise RuntimeError('declared static baseline has insufficient dual mechanical samples')
        values=np.array([r[1:] for r in self.static_samples]);B=values[:,:3];P=values[:,3:]
        return TranslationOrigin(base,B.mean(axis=0),P.mean(axis=0),B.var(axis=0,ddof=1),P.var(axis=0,ddof=1),len(B))
    def target(self,phase,elapsed_s):
        packet=getattr(self.source,'latest',None) or getattr(self.source,'packet',None)
        if packet is not None:
            g=packet['base'].get('stage_g_translation')
            if g is not None and all(g['current_acceleration_valid']) and (phase=='initial_hold' or phase=='stabilize' and elapsed_s<self.baseline_s):
                if g['stamp_ns']!=self.last_static_stamp:
                    self.static_samples.append([g['stamp_ns'],*g['a_B_W'],*g['a_P_W']]);self.last_static_stamp=g['stamp_ns']
        if phase=='runout':return self.runout_target(phase,elapsed_s,packet)
        pose,q=super().target(phase,elapsed_s)
        if self.translation_origin is not None:self.control_diagnostics['stage_g_translation']=self.translation_origin.last_diagnostics
        self.control_diagnostics['stage_g_mode']=self.control_diagnostics.get('stage_e_mode')
        return pose,q
    def runout_target(self,phase,elapsed_s,packet):
        sample=self.source.snapshot(self.clock())
        if self.g_stop is None:
            self.g_stop=CommonPathStop(self.governor)
            self.runout_metadata=serializable(dict(incoming_pose=self.last_pose,incoming_reference_velocity_m_s=self.governor.v,
                endpoint_semantics='one incoming task-twist path; endpoint reached by causal common braking, no HOME'))
        if packet is not None and packet.get('actuation') is not None:self.governor.observe(dict(packet['actuation'],live_clock=self.source.kind.startswith('ROS_')))
        now=self.clock();dt=(now-self.last_target_clock)*1e-9;d=self.g_stop.update(dt)
        self.runout_complete=max(abs(d['qd']))<=self.settings.velocity_tolerance_m_s
        pose=d['coordinated_pose'];q=d['q'];self.last_target_clock=now;self.last_pose=pose.copy();self.last_q=q.copy();self.target_checks+=1
        self.target_request=dict(ns=now,phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=pose.tolist(),target_reachable=True)
        self.control_diagnostics=serializable(dict(status=phase,stage_d_mode=phase,stage_e_mode=phase,stage_g_mode=phase,stage_d_elapsed_s=elapsed_s,
            imu=sample,latest_imu=sample,reference_velocity_m_s=d['qd'],reference_acceleration_m_s2=d['qdd'],reference_governor=d['policy'],runout_complete=self.runout_complete,runout=self.runout_metadata))
        return pose,q
    def summary(self):
        d=super().summary();d.update(trajectory='stage_g_attitude_priority_dual_inertial',
            attitude='native LADRC+Base SO3 feedforward and measured B/P mount interface; original gains',
            XYZ='dual mechanical acceleration increments + matched-filter relative FK, baseline initialization, no runtime ZUPT',
            reference='full attitude target first; common XYZ/coast before IK, existing v/a/stroke constraints',
            runout='common incoming-twist path braking with actual dt; original 4s/20s final_hold',
            world_position_observable=False,calibration_file_modified=False)
        return d
    def console_plan(self):return super().console_plan().replace('STAGE_E','STAGE_G')+'\nStage G: same native attitude gains/PID; measured mounts; dual-inertial XYZ; no HOME'
