"""Rigid-body trajectories, actual dual IMU channels, and asynchronous six-axis feedback."""
from dataclasses import dataclass
from pathlib import Path
import json

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from pus6_kinematics.analytical_6pus import Analytical6PusKinematics

EPOCH = 10_000_000_000
START, STOP, END = 5., 19., 50.
STEP = .000025
ROOT = Path(__file__).resolve().parents[4]
GEOMETRY_PATH = ROOT/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml'
CALIBRATION_PATH = ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json'
CAPTURE = ROOT/'results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/B_retry_20261203T134353Z'


@dataclass(frozen=True)
class Case:
    seed: int
    kind: str = 'coupled'
    amplitude: float = 1.
    posture: float = 1.
    zero: float = 0.
    geometry: float = 0.
    play: float = 0.
    mount_deg: float = 0.
    gyro_deg_s: float = 0.
    heading_deg: float = 0.
    skew_ms: float = 0.
    noise: float = 1.


def calibration():
    return json.loads(CALIBRATION_PATH.read_text()), yaml.safe_load(GEOMETRY_PATH.read_text())


def parameters(case):
    rng = np.random.default_rng(case.seed)
    return dict(initial_deg=case.posture*rng.uniform(-4,4,3), xy=case.posture*rng.uniform(-.0015,.0015,3),
                freq=rng.uniform(.55,1.55,3), phase=rng.uniform(-np.pi,np.pi,3),
                sign=rng.choice([-1.,1.],3), zero=case.zero*rng.choice([-1.,1.],6)*rng.uniform(.5,1.,6),
                base_anchors=rng.normal(0,.00014*case.geometry,(6,2)),
                plat_anchors=rng.normal(0,.00021*case.geometry,(6,2)),
                rod=.0003*case.geometry*rng.choice([-1.,1.]),
                mount=case.mount_deg*rng.normal(0,.45,(2,3)), gyro=case.gyro_deg_s*rng.normal(0,.65,(2,3)),
                bias_a=rng.normal(0,.022*case.noise,(2,3)))


def trajectory(t,case,c):
    t = np.atleast_1d(t)
    x = np.clip((t-START)/(STOP-START),0,1)
    env = np.sin(np.pi*x)**2
    clock = np.maximum(t-START,0.)
    phase = 2*np.pi*clock[:,None]*c['freq'] + c['phase']
    if case.kind == 'chirp':
        phase = phase*.48 + 2*np.pi*.06*clock[:,None]**2
    elif case.kind == 'single':
        phase[:,0:2] = phase[:,2,None]
    signal = np.sin(phase)*env[:,None]*c['sign']*case.amplitude
    if case.kind == 'single':
        signal[:,:2] *= .08
    elif case.kind == 'reverse':
        signal *= np.tanh(30*(x-.5))[:,None]
    base = Rotation.from_rotvec(np.deg2rad(signal*[5.,4.,9.]))
    plat = Rotation.from_rotvec(np.deg2rad(c['initial_deg'] + signal*[1.5,1.2,2.4]))
    p = c['xy']+np.array([0.,0.,.13261226796206452])+signal*[.0014,.0012,.0015]
    return base, plat, p


def sensor_packets(case, params, cal):
    rng = np.random.default_rng(case.seed+93)
    rows = []
    for index,(side,label,delay) in enumerate((('B','base',0.),('P','platform',.0017))):
        t = np.arange(delay,END,.005)
        physical = t-(case.skew_ms*.001 if side=='P' else 0.)
        mount = Rotation.from_rotvec(np.deg2rad(params['mount'][index])) * Rotation.from_matrix(cal[f'C_{side}_I{side}'])
        lever = np.asarray(cal[f'l_{side}_m'])
        def sample(ts):
            base, plat, p = trajectory(ts,case,params)
            rotation = base if side=='B' else plat
            center = np.zeros_like(p) if side=='B' else base.apply(p)
            return rotation*mount, center+rotation.apply(lever)
        r,x = sample(physical)
        h = .0005
        rl,xl = sample(physical-h)
        rr,xr = sample(physical+h)
        gyro = (rl.inv()*rr).as_rotvec()/(2*h) + np.asarray(cal['biases']['gyro_bias_'+side])
        gyro += np.deg2rad(params['gyro'][index] + rng.normal(0,.025*case.noise,gyro.shape))
        acc = r.inv().apply((xl-2*x+xr)/h**2 + np.array([0.,0.,9.80665]))
        acc += cal['biases']['accel_bias_'+side] + params['bias_a'][index] + rng.normal(0,.025*case.noise,acc.shape)
        if side=='B':
            # The tilt/heading service and raw gyros are separate measurements.
            ramp = np.clip((t-START)/10,0,1.)*case.heading_deg
            r=Rotation.from_euler('z',ramp,degrees=True)*r
        stamp = EPOCH+np.rint(t*1e9).astype(np.int64)
        for when,q,w,a in zip(stamp,r.as_quat(),gyro,acc):
            rows.append(dict(sensor=label,receipt_ns=int(when+800_000),receiver_ros_ns=int(when+800_000),
                             header_ns=int(when),orientation_xyzw=q,gyro_rad_s=w,acceleration_m_s2=a,
                             orientation_covariance=[0.],angular_velocity_covariance=[0.],linear_acceleration_covariance=[0.]))
    return rows


def actual_kinematics(c):
    kin = Analytical6PusKinematics(config_path=GEOMETRY_PATH)
    kin.strut_length += c['rod']
    ba = np.asarray(kin.base_anchors)
    pa = np.asarray(kin.platform_anchors_body)
    ba[:,:2] += c['base_anchors']
    pa[:,:2] += c['plat_anchors']
    kin.base_anchors = ba
    kin.platform_anchors_body = pa
    return kin


def joint_samples(case, c):
    kin = actual_kinematics(c)
    t = np.arange(.02,END,.02)
    offsets = np.arange(6,0,-1)*.00055
    rx = t[:,None]-offsets
    inputs = []
    for leg in range(6):
        b,p,x = trajectory(rx[:,leg],case,c)
        pivot = x + (b.inv()*p).apply(kin.platform_anchors_body[leg])
        span = pivot[:,:2]-kin.base_anchors[leg,:2]
        slider = pivot[:,2]-np.sqrt(kin.strut_length**2-np.sum(span**2,axis=1))
        inputs.append(slider)
    values = np.column_stack(inputs)
    b,p,x = trajectory(rx[0,2],case,c)
    validation = kin.inverse_kinematics([*x[0],*(b.inv()*p).as_euler('xyz')[0]])
    assert abs(validation[2]-values[0,2])<1e-12
    values = 1000+(values-.05)/STEP+c['zero']
    if case.play:
        for i in range(1,len(t)):
            values[i] = np.clip(values[i-1],values[i]-case.play,values[i]+case.play)
    return [dict(now_ns=int(EPOCH+round(time*1e9)),uart_cycle_sequence=i,
                 actual_positions_steps=q,per_axis_rx_done_monotonic_ns=EPOCH+np.rint(r*1e9).astype(np.int64),
                 fault_codes=[0]*6)
            for i,(time,q,r) in enumerate(zip(t,np.rint(values),rx))]


def dataset(case, cal):
    c = parameters(case)
    t = np.arange(.141,END,.02)
    b,p,x = trajectory(t,case,c)
    imu = sensor_packets(case,c,cal)
    b0 = next(r['orientation_xyzw'] for r in imu if r['sensor']=='base')
    return imu,joint_samples(case,c),t,p.as_matrix(),b.apply(x),b0
