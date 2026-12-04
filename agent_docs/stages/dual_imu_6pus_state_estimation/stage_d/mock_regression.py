"""Run the corrected Stage D adapter through the native three-process MOCK.

No hardware option, device path, IMU driver or real UART is created. FakeBus
does not model the mechanism; this verifies integration and native safe exit.
"""
import argparse,threading,time
from functools import partial
from live_core import *
from run_real import StageDPlan,DualImuMotionConfig,load_attitude_parameters,run,BaseReference
from native_mock import FeedbackView

class MockSource:
    kind='STAGE_D_MOCK_INPUT_ONLY'
    def __init__(self,feedback):
        self.feedback=feedback;self.band=RecordedBandFilter();self.start=None;self.previous=None
        self.latest=None;self.samples=0
        kin=Analytical6PusKinematicsBaseline().kin
        self.pose=np.asarray(kin.forward_kinematics_with_metrics(np.full(6,.05)).pose)
    def snapshot(self,now):
        if self.start is None:self.start=now
        t=(now-self.start)*1e-9;dt=.02 if self.previous is None else (now-self.previous)*1e-9;self.previous=now
        # Deliberately small dynamic input: FakeBus has no physical plant model.
        a=.0003*np.sin(np.array([2.,2.4,2.8])*t) if t>2 else np.zeros(3)
        if dt>0:self.band.update(a,min(dt,.025))
        b=dict(stamp_ns=now,R_WB=np.eye(3),p_WB=self.band.p,v_WB=self.band.z1-self.band.wl*self.band.p,
            omega_B=np.zeros(3),a_W=a,filter_state=np.vstack([self.band.bias,self.band.z1,self.band.p]),
            filter_clock_s=self.band.elapsed,filter_low_rad_s=self.band.wl,filter_washout_rad_s=self.band.wh)
        self.u=self.feedback.latest or UnifiedState(now,now,self.pose[:3],Rotation.from_euler('xyz',self.pose[3:]).as_matrix(),
            np.zeros(3),np.zeros(3),quality='normal',source='Mock home, not measured hardware')
        self.latest=serializable(dict(sequence=self.samples,state_stamp_ns=now,base=b));self.samples+=1
        return dict(sample_ns=int(now),now_ns=int(now),base_q_xyzw=[0,0,0,1],platform_q_xyzw=[0,0,0,1],time_basis='synthetic_host_monotonic')
    def task(self):
        if self.feedback.error:raise RuntimeError(self.feedback.error)
        b=self.latest['base'];return self.latest,self.u,BaseReference(b['stamp_ns'],np.array(b['R_WB']),np.array(b['p_WB']),np.array(b['v_WB']),np.array(b['omega_B']),'band_limited')

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    view=FeedbackView(a.out/'tracking.jsonl')
    try:
        config=dict(epoch=int(time.time()),hardware_mode='mock',output_dir=str(a.out.resolve()),execute=True,dry_run=False,hardware_write_enabled=True,
            is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,
            mock_initial_positions=[1000]*6,experiment_hold_velocity='encoder_cell_velocity_interval_v1',realtime_diagnostics=True)
        report=run(config,DualImuMotionConfig(hold_seconds=.1,settle_seconds=.1,settle_timeout_s=10.),source=MockSource(view),
            parameters=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),
            axes=('roll','pitch','yaw'),duration=4.,plan_factory=partial(StageDPlan,baseline_s=1.))
        save(a.out/'stage_d_mock_report.json',report)
        assert report['hardware_write_count']==0 and report['all_mode0_exit_confirmed'] and report['outcome']=='motion_complete'
        assert report['plan']['full_reference_cycles']>0 and report['serial_closed']
        print('STAGE_D_MOCK_OK',a.out,flush=True)
    finally:view.close()

if __name__=='__main__':main()
