"""Targeted adapter tests: no ROS nodes or serial ports are created."""
import sys,json,copy
from pathlib import Path
import numpy as np
import pytest,yaml
sys.path.insert(0,str(Path(__file__).resolve().parent))
from live_core import *
from run_real import StageDPlan,LiveSource,DualImuMotionConfig,load_attitude_parameters,BaseReference
from pus6_force_control.z_position_motion import pid_config
from pus6_motor_driver.j14_process_uart import PACKET_MAX

def test_runtime_paths_target_stage_d_not_reused_stage_c_directory():
    import run_real
    assert run_real.HERE.name=='stage_d' and (run_real.HERE/'live_estimator.py').is_file()

def imu_row(b,sensor,stamp,orientation_valid=True):
    C=np.asarray(b['C_B_IB' if sensor=='B' else 'C_P_IP'])
    gyro=np.asarray(b['biases']['gyro_bias_'+sensor]);accel=C.T@np.array([0.,0.,9.80665])+np.asarray(b['biases']['accel_bias_'+sensor])
    raw=dict(orientation=dict(zip('xyzw',[0.,0.,0.,1.])),orientation_covariance=[0. if orientation_valid else -1.]+[0.]*8,
        angular_velocity=dict(zip('xyz',gyro)),angular_velocity_covariance=[0.]*9,linear_acceleration=dict(zip('xyz',accel)),linear_acceleration_covariance=[0.]*9)
    return dict(monotonic_ns=stamp,sequence=0,raw=raw,derived=dict(channels={name:dict(valid=True) for name in ['orientation','angular_velocity','linear_acceleration']}))

def prepared_core():
    b=bundle();kin=Analytical6PusKinematicsBaseline().kin;geometry=yaml.safe_load(kin.geometry_config.path.read_text());core=LiveCore(b,geometry);epoch=100_000_000_000
    for k in range(100):
        stamp=epoch+k*5_000_000
        for sensor in ['B','P']:core.imu(sensor,imu_row(b,sensor,stamp))
        if k%4==0:core.joint(dict(monotonic_ns=stamp,raw=dict(raw_steps=[1000]*6,per_axis_rx_done_monotonic_ns=[stamp-i*500000 for i in range(6)],fault_codes=[0]*6)))
        core.step(stamp)
    return core

def test_live_geometry_and_gravity_have_no_artificial_motion():
    core=prepared_core();packet=core.last_state;assert packet is not None and packet['method']=='geometry_gyro'
    assert packet['quality']=='normal' and not packet['world_translation_valid']
    np.testing.assert_allclose(packet['v'],0,atol=1e-10);np.testing.assert_allclose(packet['base']['p_WB'],0,atol=1e-10)
    np.testing.assert_allclose(packet['base']['R_WB'],np.eye(3),atol=1e-12)
    assert packet['joint']['scan_span_ms']==2.5

def test_partial_quaternion_does_not_replace_raw_gyro_observation():
    core=prepared_core();old=core.quaternions['B'][0];stamp=old+5_000_000
    core.imu('B',imu_row(core.b,'B',stamp,False));assert core.quaternions['B'][0]==old
    assert core.slots.sample(stamp)[2]['gB']==stamp

def test_mount_maps_manufacturer_rotation_increment_to_mechanical_base():
    core=prepared_core();old=core.quaternions['B'][0];row=imu_row(core.b,'B',old+5_000_000)
    C=core.e.C_B_IB;expected=exp([.02,-.01,.03]);q=Rotation.from_matrix(C.T@expected@C).as_quat()
    row['raw']['orientation']=dict(zip('xyzw',q));core.imu('B',row);packet=core.step(old+5_000_000)
    np.testing.assert_allclose(packet['base']['R_WB'],expected,atol=1e-12)

def test_measured_static_reference_does_not_turn_sensor_offset_into_motion():
    b=bundle();kin=Analytical6PusKinematicsBaseline().kin;core=LiveCore(b,yaml.safe_load(kin.geometry_config.path.read_text()));epoch=100_000_000_000
    for k in range(100):
        stamp=epoch+k*5_000_000
        for sensor in ['B','P']:
            row=imu_row(b,sensor,stamp);C=core.e.C_B_IB if sensor=='B' else core.e.C_P_IP
            a=C.T@np.array([0.,0.,9.7155])+b['biases']['accel_bias_'+sensor]
            row['raw']['linear_acceleration']=dict(zip('xyz',a));core.imu(sensor,row)
        core.step(stamp)
    np.testing.assert_allclose(core.latest_base.p_WB,0,atol=1e-10)
    assert abs(np.linalg.norm(core.gravity_W)-9.7155)<1e-10

class Source:
    kind='TEST_ONLY';now=100_000_000_000
    def snapshot(self,now):return dict(sample_ns=int(now),now_ns=int(now),base_q_xyzw=getattr(self,'base_q',[0,0,0,1]),platform_q_xyzw=[0,0,0,1])
    def task(self):return self.packet,self.u,self.base

def make_plan():
    source=Source();packet=prepared_core().last_state;packet['state_stamp_ns']=source.now;source.packet=packet;source.u=relative_from_packet(packet)
    source.base=BaseReference(source.now,exp([.005,-.004,.006]),np.array([.0005,-.0004,.0003]),np.array([.0002,-.0001,.0002]),np.array([.01,-.02,.01]),'band_limited')
    p=StageDPlan([1000]*6,DualImuMotionConfig(),source=source,parameters=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),baseline_s=8.,clock=lambda:source.now)
    return p,source

def test_task_reference_moves_xyz_and_rotation_and_keeps_final_pose():
    p,s=make_plan();pose,q=p.target('initial_hold',0.);np.testing.assert_array_equal(q,p.initial_q)
    band=RecordedBandFilter();band.elapsed=s.packet['base']['filter_clock_s']
    for k in range(100):
        s.now+=20_000_000;s.base_q=Rotation.from_rotvec([.003,-.002,.004]).as_quat().tolist()
        band.update([.01*np.sin(k*.04),-.008*np.sin(k*.03),.005*np.sin(k*.05)],.02)
        s.packet['base'].update(stamp_ns=s.now,filter_state=np.vstack([band.bias,band.z1,band.p]).tolist(),filter_clock_s=band.elapsed)
        pose,q=p.target('stabilize',8.+k*.02)
    assert np.linalg.norm(pose[:3]-p.initial_pose[:3])>1e-5
    assert np.linalg.norm(pose[3:]-p.initial_pose[3:])>1e-4
    assert p.full_cycles==100 and np.max(abs(p.governor.v))<=.006283+1e-12
    previous=pose.copy(),q.copy();s.now+=20_000_000;end,eq=p.target('final_hold',0.)
    np.testing.assert_array_equal(end,previous[0]);np.testing.assert_array_equal(eq,previous[1])

def test_legacy_controller_and_six_axis_ipc_payload_fit_native_limit():
    from dataclasses import asdict
    p,s=make_plan();p.target('initial_hold',0.);s.now+=20_000_000;pose,q=p.target('stabilize',0.)
    assert p.control_diagnostics['stage_d_mode']=='legacy_attitude' and 'ladrc_residual_rad' in p.control_diagnostics['legacy']
    cmd=dict(target_m=q.tolist(),target_steps=[1000]*6,target_pose_m_rad=pose.tolist(),attitude=p.control_diagnostics,target_request=p.target_request,pid_config=asdict(pid_config(p)))
    assert len(json.dumps(cmd).encode())<PACKET_MAX-1000

def test_old_or_missing_estimate_rejected_without_motor_access():
    live=LiveSource.__new__(LiveSource);live.error=None;live.timeout_ns=100_000_000;live.latest=None
    with pytest.raises(RuntimeError,match='not initialized'):live.task()
    live.latest=prepared_core().last_state
    with pytest.raises(RuntimeError,match='freshness'):live.task()
