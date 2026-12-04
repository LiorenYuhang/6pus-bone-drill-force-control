"""Outer adapter only; reuse native three-process PID/UART/protection runtime."""
import bootstrap21
from bootstrap21 import STAGE
from g2_adapter import StageG2Plan
from g2_stop import CommonPathStop
from coordinator import DynamicCoordinator
from execution_model import load as load_execution_model
from return_path import SmoothReturn
from phase_match import PhaseMatchedOrigin
from reuse_c import *
from pus6_force_control.z_position_motion import slider_to_steps


class StageG21Plan(StageG2Plan):
    def __init__(self,*args,model_path=STAGE/'execution_model.json',return_to_start=False,phase_match=False,**kwargs):
        super().__init__(*args,**kwargs);old=self.governor;self.execution_model=load_execution_model(model_path)
        self.governor=DynamicCoordinator(self.initial_q,self.kinematics,old.vmax,old.amax,rates=self.execution_model['rates_per_s'])
        self.governor.low=old.low.copy();self.governor.high=old.high.copy()
        self.return_to_start=bool(return_to_start);self.phase_match=bool(phase_match);self.finish_subphase='braking';self.return_path=None
        if self.return_to_start:self.runout_timeout_s=66.

    def make_origin(self,base,unused):
        original=super().make_origin(base,unused)
        tau=1/min(self.execution_model['rates_per_s'])
        return PhaseMatchedOrigin(original,[tau,tau,0.]) if self.phase_match else original

    def target(self,phase,elapsed_s):
        pose,q=super().target(phase,elapsed_s)
        self.control_diagnostics['stage_g21']=self.governor.diagnostics
        self.control_diagnostics['stage_g21_finish_subphase']=self.finish_subphase if phase=='runout' else phase
        return pose,q

    def runout_target(self,phase,elapsed_s,packet):
        if not self.return_to_start:return super().runout_target(phase,elapsed_s,packet)
        sample=self.source.snapshot(self.clock());now=self.clock();dt=(now-self.last_target_clock)*1e-9
        if packet is not None and packet.get('actuation') is not None:self.governor.observe(dict(packet['actuation'],live_clock=self.source.kind.startswith('ROS_')))
        if self.g_stop is None:
            self.g_stop=CommonPathStop(self.governor)
            self.runout_metadata=dict(endpoint_semantics='common brake, then optional independent mechanical return; no HOME',return_target_pose_m_rad=self.initial_pose.tolist())
        if self.finish_subphase=='braking':
            d=self.g_stop.update(dt)
            if max(abs(d['qd']))<1e-12:
                self.return_path=SmoothReturn(self.governor,self.initial_pose);self.finish_subphase='return_to_start'
                print('G2.1共同制动完成；开始平滑返回起始机械相对位姿，请保持基座静止。',flush=True)
        else:
            d=self.return_path.update(dt);self.runout_complete=self.return_path.complete
        self.last_target_clock=now;self.last_pose=d['coordinated_pose'].copy();self.last_q=d['q'].copy();self.target_checks+=1
        self.target_request=dict(ns=now,phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=self.last_pose.tolist(),target_reachable=True)
        self.control_diagnostics=serializable(dict(status=phase,imu=sample,latest_imu=sample,stage_d_mode='runout',stage_e_mode='runout',stage_g_mode='runout',
            stage_d_elapsed_s=elapsed_s,stage_g21_finish_subphase=self.finish_subphase,reference_velocity_m_s=d['qd'],reference_acceleration_m_s2=d['qdd'],
            reference_governor=d['policy'],runout_complete=self.runout_complete,runout=self.runout_metadata))
        return self.last_pose,self.last_q

    def summary(self):
        d=super().summary();d.update(trajectory='stage_g21_complete_origin_dynamic_coordination',stage_g21_model=self.execution_model,
            optional_return_to_start=self.return_to_start,optional_phase_match=self.phase_match,return_target='captured initial mechanical relative pose, NOT HOME or world zero',
            return_implementation='independent outer subphase inside retained native runout; native final_hold timer unchanged',
            original_hold='2 steps, .05mm/s, continuous 4s, 20s timeout')
        return d
    def console_plan(self):return 'STAGE_G21 source='+self.source.kind+' full-origin dynamic allocation; original LADRC/PID/UART/limits; no HOME\nINITIAL_POSITIONS_STEPS: '+str(slider_to_steps(self.initial_q,self.geometry).tolist())+'\nOptional mechanical return='+str(self.return_to_start)+'; XY phase matching='+str(self.phase_match)

