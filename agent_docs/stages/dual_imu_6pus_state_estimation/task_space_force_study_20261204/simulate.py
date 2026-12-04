"""In-memory plant and feedback substitution through the retained Force code."""
import json

import numpy as np
from scipy.spatial.transform import Rotation

from closed_loop import C, Plant
from profiles import END, START, STOP, base_motion
from pus6_force_control.dual_imu_attitude import DualQuaternionBuffer, PositionLadrcAttitude
from pus6_force_control.joint_position_force_pid import JointPositionForcePID, JointForcePIDConfig
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
from pus6_kinematics.kinematics_interface import KinematicsError
from pus6_motor_driver.force_units import clamp_force_n, g_to_n, n_to_g, quantize_force_g_with_n_limits
from refined import QUALIFIED, model_for
from scenarios import CAPTURE, EPOCH, GEOMETRY_PATH, STEP, Case, actual_kinematics, calibration, parameters
from task_control import TaskReference, project_to_stroke
from v5_replay import feed_imu, observe_joint

DT = .0025
TS = .02
CONTROL = round(TS/DT)
METHODS = ('Native', 'M_attitude', 'M_pose', 'M_pose_rate', 'GT_pose_rate')
ORACLE = 'GT_pose_rate'


class MovingBasePlant(Plant):
    """Existing nonlinear leg map and force/delay model with translating Base and load."""

    def advance_state(self, rb, wb, ab, base_acc_w, wrench, J):
        m = self.model
        w = self.vel[3:]
        a_b = rb.inv().apply(base_acc_w)
        apparent = np.r_[a_b + np.cross(ab,self.pos) + np.cross(wb,np.cross(wb,self.pos))
                         + 2*np.cross(wb,self.vel[:3]), ab + np.cross(wb, w)]
        g = np.array([0.,0.,-9.80665])
        gravity = np.r_[m.mass_platform_kg*(rb.inv().apply(g)-g), np.zeros(3)]
        self.applied += -np.expm1(-DT/m.force_tau_s)*(self.delay[0]-self.applied)
        qd = J@self.vel
        drive = self.applied-self.hold-m.damping_n_s_m*qd-m.friction_n*np.tanh(qd/.00025)
        self.acc = np.linalg.solve(self.body+m.reflected_kg_per_slider*(J.T@J),
                                   J.T@drive - self.body@apparent + gravity + wrench)
        self.vel += self.acc*DT
        self.pos += self.vel[:3]*DT
        self.rot = Rotation.from_rotvec(self.vel[3:]*DT)*self.rot


def load_config():
    captured = json.loads((CAPTURE/'motion_parent_configuration.json').read_text())
    hold = json.loads((CAPTURE/'motion_child_report.json').read_text())['hold_forces_g']
    return captured, np.asarray(g_to_n(hold))


def latent_case(profile):
    case = Case(profile.seed, posture=1.05, zero=profile.zero, geometry=profile.geometry,
                play=profile.play, mount_deg=profile.mount_deg, gyro_deg_s=profile.bias_deg_s,
                heading_deg=profile.heading_deg, skew_ms=profile.imu_skew_ms, noise=profile.noise)
    return parameters(case)


def pose_to_sample(sample, ladrc, base, platform, stamp):
    return dict(sample, sample_ns=stamp,
        platform_q_xyzw=(Rotation.from_quat(ladrc.qp0)*C.inv()*Rotation.from_matrix(ladrc.r0).inv()*platform*C).as_quat(),
        base_q_xyzw=(Rotation.from_quat(ladrc.qb0)*C.inv()*base*C).as_quat())


def simulate(profile, method, gains=None, *, end=END):
    c = latent_case(profile)
    model = profile.model()
    cal, geometry = calibration()
    captured, hold = load_config()
    joint_config = captured['effective_pid']
    low, high = (np.asarray(joint_config[k]) for k in ('joint_min_position_m','joint_max_position_m'))
    cap = captured['output_policy']['absolute_target_force_limit_n']
    kin = Analytical6PusKinematics(config_path=GEOMETRY_PATH)
    pid = JointPositionForcePID(JointForcePIDConfig(**joint_config),clock=lambda:EPOCH,force_slew_compensation=False)
    ladrc = PositionLadrcAttitude(captured['plan']['attitude_parameters'])
    buffer = DualQuaternionBuffer()
    est = model_for('M', cal, geometry, QUALIFIED) if method.startswith('M_') else None
    p0 = c['xy'] + [0.,0.,.13261226796206452]
    P0 = Rotation.from_rotvec(np.deg2rad(c['initial_deg']))
    plant = MovingBasePlant(actual_kinematics(c),model,p0,P0,hold)
    t_all = np.arange(0., end, DT)
    base, base_displacement, env = base_motion(t_all, profile)
    rate = (base[:-1].inv()*base[1:]).as_rotvec()/DT
    rate = np.vstack((rate, rate[-1]))
    angular_accel = np.gradient(rate,DT,axis=0)
    base_vel = np.gradient(base_displacement,DT,axis=0)
    base_acc = np.gradient(base_vel,DT,axis=0)
    load_force = .17*np.column_stack((np.sin(6*t_all),1.2*np.sin(8*t_all),2*np.sin(5*t_all+.4)))
    load_torque = .008*np.column_stack((np.sin(7*t_all),np.sin(9*t_all+.6),np.sin(5*t_all)))
    load_torque += np.cross([.032,-.027,.01],load_force)
    wrench = profile.load * env[:,None]*np.column_stack((load_force,load_torque))
    random = np.random.default_rng(profile.seed+209)
    mounts = [Rotation.from_rotvec(np.deg2rad(c['mount'][i]))*Rotation.from_matrix(cal[f'C_{s}_I{s}'])
              for i,s in enumerate(('B','P'))]
    levers = [np.asarray(cal[f'l_{s}_m'])+random.normal(0.,profile.mount_deg*.0025,3) for s in ('B','P')]
    known_bias_a = np.asarray([cal[f'biases'][f'accel_bias_{s}'] for s in ('B','P')])
    known_bias_w = np.asarray([cal[f'biases'][f'gyro_bias_{s}'] for s in ('B','P')])
    nominal_steps=round(END/DT)
    gyro_std=np.deg2rad(.025*profile.noise)
    accel_std=.027*profile.noise
    gyro_noise=random.normal(0.,gyro_std,(nominal_steps,2,3))
    acc_noise=random.normal(0.,accel_std,(nominal_steps,2,3))
    if len(t_all)>nominal_steps:
        extension=(len(t_all)-nominal_steps,2,3)
        gyro_noise=np.concatenate((gyro_noise,random.normal(0.,gyro_std,extension)))
        acc_noise=np.concatenate((acc_noise,random.normal(0.,accel_std,extension)))
    side_delay = np.rint(np.maximum([0.,profile.imu_skew_ms],[-profile.imu_skew_ms,0.])*.001/DT).astype(int)
    history = []
    last_encoder = None
    quiet = [[],[]]
    output = []
    task = None
    failures = None
    states = None
    for k,t in enumerate(t_all):
        rb, wb, ab = base[k], rate[k], angular_accel[k]
        q,J = plant.geometry()
        if not np.isfinite(q).all():
            failures=f'plant closure invalid at {t:.3f}s'
            break
        rel_v, rel_w = plant.vel[:3].copy(),plant.vel[3:].copy()
        rp = rb*plant.rot
        wp = plant.rot.inv().apply(wb+rel_w)
        ap = plant.rot.inv().apply(ab+plant.acc[3:]+np.cross(wb,rel_w))
        relative_acc = plant.acc[:3]+np.cross(ab,plant.pos)+np.cross(wb,np.cross(wb,plant.pos))+2*np.cross(wb,rel_v)
        acceleration_world = (base_acc[k],base_acc[k]+rb.apply(relative_acc))
        history.append(((rb,rp),(wb,wp),(ab,ap),acceleration_world,q))
        stamp=EPOCH+round(t*1e9)
        side=k%2
        label, name=(('base','B'),('platform','P'))[side]
        ro, g, a, linear, _ = history[max(0,k-side_delay[side])]
        R,omega,angular=ro[side],g[side],a[side]
        arm=levers[side]
        specific=R.inv().apply(linear[side]+[0.,0.,9.80665])+np.cross(angular,arm)+np.cross(omega,np.cross(omega,arm))
        w_raw=mounts[side].inv().apply(omega)+known_bias_w[side]+np.deg2rad(c['gyro'][side])+gyro_noise[k,side]
        a_raw=mounts[side].inv().apply(specific)+known_bias_a[side]+c['bias_a'][side]+acc_noise[k,side]
        native=R*mounts[side]
        if not side:
            heading_error_deg=np.clip((t-START)/6.,0.,1.)*profile.heading_deg
            native=Rotation.from_euler('z',heading_error_deg,degrees=True)*native
        native_q=native.as_quat()
        buffer.push(label,native_q,stamp,stamp-400_000)
        if est:
            feed_imu(est,dict(sensor=label,receipt_ns=stamp,receiver_ros_ns=stamp,header_ns=stamp-400_000,
                orientation_xyzw=native_q,gyro_rad_s=w_raw,acceleration_m_s2=a_raw,
                orientation_covariance=[0.],angular_velocity_covariance=[0.],linear_acceleration_covariance=[0.]))
            if .35<=t<1.45:
                quiet[side].append(w_raw)
            if k==round(1.45/DT):
                est.set_quiet_gyro_bias({s:np.median(quiet[i],axis=0) for i,s in enumerate(('B','P'))})
        if k and k%CONTROL == 0:
            lag=np.arange(6,0,-1)
            stamps=[stamp-round(n*DT*1e9) for n in lag]
            raw=1000+(np.array([history[k-n][4][i] for i,n in enumerate(lag)])-.05)/STEP+c['zero']
            if last_encoder is not None:
                raw=np.clip(last_encoder,raw-profile.play,raw+profile.play)
            last_encoder=raw
            steps=np.rint(raw)
            measured=.05+(steps-1000)*STEP
            try:
                if est:
                    observe_joint(est,dict(now_ns=stamp,uart_cycle_sequence=k//CONTROL,actual_positions_steps=steps,
                                           per_axis_rx_done_monotonic_ns=stamps,fault_codes=[0]*6))
                if t>=.2:
                    sample = buffer.snapshot(stamp)
                    if ladrc.reference is None:
                        f = kin.forward_kinematics_with_metrics(measured)
                        if not f.converged:
                            raise ValueError('startup FK did not converge')
                        offset = measured-np.asarray(kin.inverse_kinematics(f.pose))
                        ladrc.capture(f.pose,sample)
                        pid.reset(measured,sample_ns=max(stamps),now_ns=stamp,position_stamps_ns=stamps)
                        true_ref, lever_ref, absolute_ref = rp, rb.apply(plant.pos), base_displacement[k]+rb.apply(plant.pos)
                    else:
                        states = est.estimate(stamp,ladrc.qb0) if est else None
                        if est and not states['valid']:
                            raise ValueError('M '+states['reason'])
                        if states:
                            ref_base,ref_platform=(Rotation.from_matrix(states[key]) for key in ('r_wb','r_wp'))
                            feedback=(states['p_bp_m'],states['v_bp_m_s'],est.gyros['B'][1],states['omega_world_rad_s'])
                            sample=pose_to_sample(sample,ladrc,ref_base,ref_platform,stamp)
                        elif method==ORACLE:
                            ref_base,ref_platform=rb,rp*true_ref.inv()*Rotation.from_matrix(ladrc.r0)
                            feedback=(plant.pos,rel_v,wb,rp.apply(wp))
                            sample=pose_to_sample(sample,ladrc,ref_base,ref_platform,stamp)
                        baseline, diag = ladrc.update(sample)
                        scale=1.
                        task_err, task_rate=np.zeros(6),np.zeros(6)
                        command=baseline
                        if gains:
                            if task is None:
                                task=TaskReference(gains,ref_base.apply(feedback[0]),ref_platform,TS)
                            command, task_err, task_rate=task.propose(baseline,ref_base,ref_platform,*feedback)
                            command, target, scale=project_to_stroke(kin,baseline,command,offset,low,high)
                        else:
                            target=np.asarray(kin.inverse_kinematics(command))+offset
                        if np.any((q<low)|(q>high)):
                            raise ValueError('true mechanical stroke exceeded')
                        delta, joint = pid.update(target,measured,sample_ns=max(stamps),now_ns=stamp,position_stamps_ns=stamps)
                        requested=hold+delta
                        bounded=clamp_force_n(requested,-cap,cap)
                        encoded=quantize_force_g_with_n_limits(n_to_g(bounded),-cap,cap)
                        force=np.asarray(g_to_n(encoded))
                        pid.track_applied(force-hold)
                        plant.command(force)
                        rel_xyz=rb.apply(plant.pos)
                        linear_world=rb.apply(rel_v+np.cross(wb,plant.pos))
                        world_omega=rp.apply(wp)
                        task_position_error=rel_xyz-lever_ref
                        sense_pose=np.full(6,np.nan)
                        sense_rate=np.full(6,np.nan)
                        if states:
                            sense_pose=np.r_[np.asarray(feedback[0])-plant.pos,
                                             (Rotation.from_matrix(states['r_bp'])*plant.rot.inv()).as_rotvec()]
                            sense_rate=np.r_[np.asarray(feedback[1])-rel_v,np.asarray(feedback[3])-world_omega]
                        output.append(dict(t=t, r_error=(rp*true_ref.inv()).as_rotvec(), p_error=task_position_error,
                            p_absolute_error=base_displacement[k]+rel_xyz-absolute_ref,
                            task_velocity=linear_world, absolute_velocity=base_vel[k]+linear_world, world_omega=world_omega,
                            base_omega=rb.apply(wb),base_velocity=base_vel[k],base_acc=base_acc[k],
                            base_R=rb.as_matrix(),base_xyz=base_displacement[k],
                            platform_R=rp.as_matrix(),platform_xyz=base_displacement[k]+rel_xyz,
                            relative_pos=plant.pos.copy(),relative_v=rel_v,relative_omega=rel_w,slider=q,
                            target_slider=target,pose_cmd=command,force=force,force_request=requested,
                            force_on_plant=plant.applied.copy(),force_clipped=np.abs(requested)>cap,
                            ladrc_clipped=np.asarray(diag['ladrc_saturated_axes']), stroke_scale=scale,
                            task_error=task_err,task_rate=task_rate,sense_pose=sense_pose,sense_rate=sense_rate,
                            feedback_age=(stamp-(states['state_ns'] if states else sample['sample_ns']))*1.e-9,
                            min_stroke=min(np.min(q-low),np.min(high-q))))
            except (ValueError, RuntimeError, ArithmeticError, np.linalg.LinAlgError, KinematicsError) as exc:
                failures=f'{type(exc).__name__} at {t:.3f}s: {exc}'
                break
        plant.advance_state(rb,wb,ab,base_acc[k],wrench[k],J)
    trace = {key:np.asarray([row[key] for row in output]) for key in output[0]} if output else {}
    return trace, failures
