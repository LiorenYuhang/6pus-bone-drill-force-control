"""Existing three-process MOCK with unchanged 4s/20s final hold, no devices."""
import argparse,time
from functools import partial
from plan import *
from run_real import DualImuMotionConfig,load_attitude_parameters,run,BaseReference
from native_mock import FeedbackView

class Source:
    kind='STAGE_E_MOCK_ONLY'
    def __init__(self,view):
        self.view=view;self.band=RecordedBandFilter();self.start=None;self.previous=None;self.latest=None;self.sequence=0
        self.pose=np.asarray(Analytical6PusKinematicsBaseline().kin.forward_kinematics_with_metrics(np.full(6,.05)).pose)
    def snapshot(self,now):
        if self.start is None:self.start=now
        t=(now-self.start)*1e-9;dt=.02 if self.previous is None else (now-self.previous)*1e-9;self.previous=now
        a=.00003*np.sin(np.array([2.,2.4,2.8])*t) if t>2 else np.zeros(3)
        if dt>0:self.band.update(a,dt)
        b=dict(stamp_ns=now,R_WB=np.eye(3),p_WB=self.band.p,v_WB=self.band.z1-self.band.wl*self.band.p,omega_B=np.zeros(3),a_W=a,
            filter_state=np.vstack([self.band.bias,self.band.z1,self.band.p]),filter_clock_s=self.band.elapsed,filter_low_rad_s=self.band.wl,filter_washout_rad_s=self.band.wh)
        self.u=self.view.latest or UnifiedState(now,now,self.pose[:3],Rotation.from_euler('xyz',self.pose[3:]).as_matrix(),np.zeros(3),np.zeros(3),quality='normal',source='MOCK fixed FakeBus')
        self.latest=serializable(dict(sequence=self.sequence,state_stamp_ns=now,base=b,actuation=dict(q_m=[.05]*6,qd_m_s=[0.]*6,qdd_m_s2=[0.]*6,axis_rx_ns=[now]*6,age_s=[0.]*6,source='MOCK fixed FakeBus, not hardware')));self.sequence+=1
        return dict(sample_ns=now,now_ns=now,base_q_xyzw=[0,0,0,1],platform_q_xyzw=[0,0,0,1])
    def task(self):
        if self.view.error:raise RuntimeError(self.view.error)
        b=self.latest['base'];return self.latest,self.u,BaseReference(b['stamp_ns'],np.array(b['R_WB']),np.array(b['p_WB']),np.array(b['v_WB']),np.array(b['omega_B']),'band_limited')

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);view=FeedbackView(a.out/'tracking.jsonl')
    try:
        config=dict(epoch=int(time.time()),hardware_mode='mock',output_dir=str(a.out.resolve()),execute=True,dry_run=False,hardware_write_enabled=True,
            is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,
            mock_initial_positions=[1000]*6,experiment_hold_velocity='encoder_cell_velocity_interval_v1',realtime_diagnostics=True)
        report=run(config,DualImuMotionConfig(),source=Source(view),parameters=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),
            axes=('roll','pitch','yaw'),duration=4.,plan_factory=partial(StageEPlan,baseline_s=1.));save(a.out/'experiment_report.json',report)
        assert report['hardware_write_count']==0 and report['all_mode0_exit_confirmed'] and report['serial_closed'] and report['outcome']=='motion_complete'
        assert any(r['phase']=='runout' for r in report['stages'])
        assert report['plan']['settings']['hold_seconds']+report['plan']['settings']['settle_seconds']==4.
        print('STAGE_E_MOCK_COMPLETE hardware_write_count=0',flush=True)
    finally:view.close()

if __name__=='__main__':main()
