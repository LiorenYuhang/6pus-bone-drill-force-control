"""Closed-loop comparison using the preserved Force controllers and a simulated 6PUS plant."""
from argparse import ArgumentParser
from dataclasses import asdict, dataclass
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
from pus6_force_control.dual_imu_attitude import DualQuaternionBuffer, PositionLadrcAttitude
from pus6_force_control.joint_position_force_pid import JointForcePIDConfig, JointPositionForcePID
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
from pus6_motor_driver.force_units import g_to_n, n_to_g, clamp_force_n, quantize_force_g_with_n_limits
from scenarios import (Case, CAPTURE, EPOCH, START, STOP, GEOMETRY_PATH, STEP, actual_kinematics,
                       calibration, parameters, trajectory)
from v5_filter import Settings
from v5_replay import feed_imu, make_estimator, observe_joint

DT = .002
C = Rotation.from_euler('z',90,degrees=True)
CONTROL = round(.02/DT)
METHODS = ('native','V3','V4','V5')


@dataclass(frozen=True)
class Model:
    mass_platform_kg: float = 1.5
    inertia_kg_m2: tuple = (.006,.006,.009)
    reflected_kg_per_slider: float = 22.
    damping_n_s_m: float = 1050.
    force_tau_s: float = .018
    command_delay_cycles: int = 1
    friction_n: float = .27
    load_scale: float = 1.


LOOPS = {
    'nominal': (Case(901,'coupled',.65,.4,noise=.45),Model()),
    'reversal_and_play': (Case(933,'reverse',.95,.8,.70,.65,1.7,.3,.10,.2,6.,.55),
                          Model(reflected_kg_per_slider=18.,damping_n_s_m=1200.,
                                force_tau_s=.014,command_delay_cycles=0)),
    'chirp_slow_actuator': (Case(961,'chirp',.95,.85,1.1,.55,1.25,.50,.16,.45,10.,.70),
                            Model(reflected_kg_per_slider=35.,damping_n_s_m=1100.,force_tau_s=.026)),
    'yaw_bias_and_load': (Case(986,'single',1.,1.1,1.3,.8,1.4,.75,.20,-.8,11.,.70),
                         Model(reflected_kg_per_slider=25.,damping_n_s_m=1450.,
                               force_tau_s=.031,command_delay_cycles=2,load_scale=1.5)),
    'light_low_damping_stress': (Case(901,'coupled',.65,.4,noise=.45),
                         Model(reflected_kg_per_slider=18.,damping_n_s_m=115.,force_tau_s=.024)),
}


class Plant:
    """Reduced rigid platform and six force lags with actual nonlinear closure."""

    def __init__(self, physical, model, p, R, hold):
        self.physical, self.model = physical,model
        self.pos, self.rot = p.copy(),R
        self.vel, self.acc = np.zeros(6),np.zeros(6)
        self.hold = hold.copy()
        self.applied = hold.copy()
        self.body = np.diag([model.mass_platform_kg]*3+list(model.inertia_kg_m2))
        self.delay = [hold.copy() for _ in range(model.command_delay_cycles+1)]

    def geometry(self):
        s = self.rot.apply(self.physical.platform_anchors_body)
        e = self.pos+s-self.physical.base_anchors
        vertical = np.sqrt(self.physical.strut_length**2-np.sum(e[:,:2]**2,axis=1))
        e[:,2] = vertical
        g = e/vertical[:,None]
        return self.pos[2]+s[:,2]-vertical,np.column_stack((g,np.cross(s,g)))

    def advance(self, b, alpha, rb, t):
        m = self.model
        q,J = self.geometry()
        w = self.vel[3:]
        geom = J.T @ J
        # M(q) uses simple reflected slider inertia. M-dot and link inertial
        # couplings are omitted, so this is a reduced model of hardware.
        apparent = np.r_[np.cross(alpha,self.pos)+np.cross(b,np.cross(b,self.pos))+2*np.cross(b,self.vel[:3]),
                         alpha+np.cross(b,w)]
        g = np.array([0.,0.,-9.80665])
        gravity = np.r_[m.mass_platform_kg*(rb.inv().apply(g)-g),[0.,0.,0.]]
        gate = float(START <= t <= STOP)*np.sin(np.pi*np.clip((t-START)/(STOP-START),0,1))**2
        load = m.load_scale*gate*np.array([.06*np.sin(7*t),.07*np.sin(6*t),.2*np.sin(5*t),
                                          .006*np.sin(9*t),.007*np.sin(7*t),.004*np.sin(5*t)])
        a = -np.expm1(-DT/m.force_tau_s)
        self.applied += a*(self.delay[0]-self.applied)
        qd = J @ self.vel
        drive = self.applied-self.hold-m.damping_n_s_m*qd-m.friction_n*np.tanh(qd/.00025)
        self.acc = np.linalg.solve(self.body+m.reflected_kg_per_slider*geom,
                                   J.T@drive - self.body@apparent + gravity + load)
        self.vel += self.acc*DT
        self.pos += self.vel[:3]*DT
        self.rot = Rotation.from_rotvec(self.vel[3:]*DT)*self.rot
        return q

    def command(self, force):
        self.delay = self.delay[1:]+[force.copy()]


def rms(x):
    return np.sqrt(np.mean(x**2,axis=0))


def metrics(run):
    t, err = run['t'],run['error']
    active = (t>=START)&(t<=STOP)
    tail = (t>=STOP)&(t<=STOP+30.)
    within = np.linalg.norm(err[tail],axis=1)<=.5
    recovered = next((float(t[tail][i]-STOP) for i,j in v1.consecutive(within) if j-i>=51),None)
    return dict(samples=len(t), true_active_so3_rmse_deg=float(rms(np.linalg.norm(err[active],axis=1))),
                true_active_axes_rmse_deg=rms(err[active]),true_active_peak_deg=np.max(abs(err[active]),axis=0),
                true_30s_axes_rmse_deg=rms(err[tail]),true_30s_bias_deg=err[tail].mean(0),
                true_recovery_s=recovered,
                true_so3_recovery_integral_deg_s=np.trapz(np.linalg.norm(err[tail],axis=1),t[tail]),
                estimator_so3_rmse_deg=float(rms(np.linalg.norm(run['estimate_error'],axis=1))),
                actuator_limit_cycles=int(np.sum(np.any(run['force_clipped'],axis=1))),
                actuator_limit_axes=np.sum(run['force_clipped'],axis=0),
                max_abs_force_n=np.max(abs(run['target_force']),axis=0),
                ladrc_limit_cycles=int(np.sum(np.any(run['ladrc_clipped'],axis=1))))


def frf(runs):
    data = {}
    for name, run in runs.items():
        seq = np.column_stack((run['base_rate'],run['platform_rate']))
        t = run['t']; motion = (t>=START)&(t<=STOP)
        estimate = v1.welch_matrix(seq[motion])[0]
        quiet = v1.welch_matrix(seq[(t>=1.)&(t<4.)])[0]
        Sxx,Syx,Syy = estimate[:,:3,:3],estimate[:,3:,:3],estimate[:,3:,3:]
        xx = np.diagonal(Sxx.real,axis1=1,axis2=2)
        yy = np.diagonal(Syy.real,axis1=1,axis2=2)
        cyx = np.diagonal(Syx,axis1=1,axis2=2)
        noise = np.diagonal(quiet[:,:3,:3].real,axis1=1,axis2=2)
        ok = (xx > np.maximum(10*noise,.01*xx[v1.IN_BAND].max(0))) & (xx>0)
        with np.errstate(invalid='ignore',divide='ignore'):
            h = cyx/xx
            coh = abs(cyx)**2/(xx*yy)
        data[name] = dict(h=h,coh=coh,identifiable=(ok & (coh>=.6) & v1.IN_BAND[:,None]),
                          Sxx=Sxx,Syx=Syx,xx=xx,yy=yy,noise=noise)
    common = np.logical_and.reduce([r['identifiable'] for r in data.values()])
    result = {}
    for name,d in data.items():
        out = dict(shared_h1_bins_hz=[v1.FREQUENCIES[common[:,axis]] for axis in range(3)],
                   standardized_h1=[np.sqrt(np.sum(abs(d['h'][use,axis])**2*d['xx'][use,axis])/np.sum(d['xx'][use,axis]))
                                    if use.sum()>=2 else None for axis,use in enumerate(common.T)],
                   h1_gain=np.where(common,abs(d['h']),np.nan), coherence=d['coh'])
        mimo,condition = {},{}
        for i in np.flatnonzero(v1.IN_BAND):
            Sxx = d['Sxx'][i]
            eig = np.linalg.eigvalsh(Sxx)
            cond = eig[-1]/eig[0] if eig[0]>0 else np.inf
            condition[str(v1.FREQUENCIES[i])] = cond
            floor = max(10*d['noise'][i].max(),.01*eig[-1])
            if cond<=100 and eig[0]>floor:
                H=np.linalg.solve(Sxx,d['Syx'][i].conj().T).conj().T
                multiple=np.diag(H @ d['Syx'][i].conj().T).real/np.maximum(d['yy'][i],1e-15)
                if (multiple>=.6).all():
                    mimo[str(v1.FREQUENCIES[i])] = (i,H)
        d['mimo'] = mimo
        out['input_spectrum_condition'] = condition
        result[name] = out
    keys = set.intersection(*(set(d['mimo']) for d in data.values()))
    for name,d in data.items():
        result[name]['joint_mimo']={key:dict(gain=abs(d['mimo'][key][1]),
                                            phase_deg=np.angle(d['mimo'][key][1],deg=True))
                                    for key in sorted(keys,key=float)}
    return result


def run(case, model, method, settings, cal, geometry, captured, duration=50.):
    c = parameters(case)
    time = np.arange(0.,duration,DT)
    b, _, _ = trajectory(time,case,c)
    rates = (b[:-1].inv()*b[1:]).as_rotvec()/DT
    rates = np.vstack((rates,rates[-1]))
    alpha = np.gradient(rates,DT,axis=0)
    config = captured['effective_pid']
    plan_data = captured['plan']
    cap = captured['output_policy']['absolute_target_force_limit_n']
    hold = np.asarray(g_to_n(v1.read_json(CAPTURE/'motion_child_report.json')['hold_forces_g']))
    p0 = c['xy']+np.array([0.,0.,.13261226796206452])
    P = Rotation.from_rotvec(np.deg2rad(c['initial_deg']))
    physical = actual_kinematics(c)
    plant = Plant(physical,model,p0,P,hold)
    kin = Analytical6PusKinematics(config_path=GEOMETRY_PATH)
    low,high=np.array(config['joint_min_position_m']),np.array(config['joint_max_position_m'])
    pid = JointPositionForcePID(JointForcePIDConfig(**config),clock=lambda:EPOCH,force_slew_compensation=False)
    controller = PositionLadrcAttitude(plan_data['attitude_parameters'])
    buffer = DualQuaternionBuffer()
    est = None if method=='native' else make_estimator(method,cal,geometry,settings)
    mounts = [Rotation.from_rotvec(np.deg2rad(c['mount'][i]))*Rotation.from_matrix(cal['C_'+side+'_I'+side])
              for i,side in enumerate(('B','P'))]
    levers = [np.asarray(cal['l_'+side+'_m']) for side in ('B','P')]
    rng = np.random.default_rng(case.seed+209)
    gyro_noise = rng.normal(0,np.deg2rad(.02*case.noise),(len(time),2,3))
    acc_noise = rng.normal(0,.025*case.noise,(len(time),2,3))
    quiet = [[],[]]
    phys = []
    last_play = None
    samples = {key:[] for key in ('t','error','estimate_error','base_rate','platform_rate','target_force','force_clipped',
                                  'ladrc_clipped','slider_m','r_world','control_reference_position_m')}
    for k,t in enumerate(time):
        rb = b[k]
        wb, ab = rates[k],alpha[k]
        wp = plant.rot.inv().apply(wb+plant.vel[3:])
        true_p = rb*plant.rot
        app = plant.acc[:3]+np.cross(ab,plant.pos)+np.cross(wb,np.cross(wb,plant.pos))+2*np.cross(wb,plant.vel[:3])
        ap = plant.rot.inv().apply(ab+plant.acc[3:]+np.cross(wb,plant.vel[3:]))
        q_true,_ = plant.geometry()
        phys.append((rb,true_p,wb.copy(),wp,ab.copy(),ap,rb.apply(app),q_true))
        stamp = EPOCH+round(t*1e9)
        for index,side in enumerate(('B','P')):
            # 250 Hz per sensor with 2 ms phase difference at the integrator grid.
            if k%2!=index:
                continue
            lag = round(case.skew_ms*.001/DT) if side=='P' else 0
            state = phys[max(0,k-max(0,lag))]
            rotation = state[index]
            gyro = state[2+index]
            angular_acc = state[4+index]
            inertial = np.array([0.,0.,9.80665]) + (state[6] if index else 0.)
            a = rotation.inv().apply(inertial)+np.cross(angular_acc,levers[index])+np.cross(gyro,np.cross(gyro,levers[index]))
            wraw = mounts[index].inv().apply(gyro)+np.asarray(cal['biases']['gyro_bias_'+side])+np.deg2rad(c['gyro'][index])+gyro_noise[k,index]
            araw = mounts[index].inv().apply(a)+np.asarray(cal['biases']['accel_bias_'+side])+c['bias_a'][index]+acc_noise[k,index]
            native = rotation*mounts[index]
            if not index:
                native = Rotation.from_euler('z',np.clip((t-START)/10.,0.,1.)*case.heading_deg,degrees=True)*native
            label = ('base','platform')[index]
            buffer.push(label,native.as_quat(),stamp,stamp-400_000)
            if est:
                feed_imu(est,dict(sensor=label,receipt_ns=stamp,receiver_ros_ns=stamp,header_ns=stamp-400_000,
                                  orientation_xyzw=native.as_quat(),gyro_rad_s=wraw,
                                  acceleration_m_s2=araw,orientation_covariance=[0.],
                                  angular_velocity_covariance=[0.],linear_acceleration_covariance=[0.]))
            if 2.<=t<4.:
                quiet[index].append(wraw)
        if k==round(4./DT) and method in ('V4','V5'):
            est.set_quiet_gyro_bias({s:np.median(quiet[i],axis=0) for i,s in enumerate(('B','P'))})
        if k and k%CONTROL==0:
            # Actual six asynchronous samples came from separate integration states.
            lag = np.array([3,3,2,2,1,1])
            stamps = [stamp-int(DT*1e9*x) for x in lag]
            reading = np.array([phys[k-offset][7][axis] for axis,offset in enumerate(lag)])
            enc = 1000+(reading-.05)/STEP+c['zero']
            if last_play is not None:
                enc = np.clip(last_play,enc-case.play,enc+case.play)
            last_play = enc
            steps = np.rint(enc)
            measured = .05+(steps-1000)*STEP
            if est:
                observe_joint(est,dict(now_ns=stamp,uart_cycle_sequence=k//CONTROL,actual_positions_steps=steps,
                                       per_axis_rx_done_monotonic_ns=stamps,fault_codes=[0]*6))
            if t>=.2:
                if controller.reference is None:
                    # Shared actual startup FK and same native reference capture.
                    f = kin.forward_kinematics_with_metrics(measured)
                    assert f.converged
                    initial_q = measured.copy()
                    ik_start = np.asarray(kin.inverse_kinematics(f.pose))
                    controller.capture(f.pose,buffer.snapshot(stamp))
                    pid.reset(measured,sample_ns=max(stamps),now_ns=stamp,position_stamps_ns=stamps)
                    true_ref = true_p
                    plant.advance(wb,ab,rb,t)
                    continue
                sample = buffer.snapshot(stamp)
                if est:
                    result = est.estimate(stamp,controller.qb0)
                    if not result['valid']:
                        raise RuntimeError(f'{method}: invalid at {t:.3f}, {result["reason"]}')
                    world = Rotation.from_matrix(result['r_wp'])
                    base = Rotation.from_matrix(result['r_wb'])
                    r0 = Rotation.from_matrix(controller.r0)
                    sample.update(sample_ns=stamp,
                        platform_q_xyzw=(Rotation.from_quat(controller.qp0)*C.inv()*r0.inv()*world*C).as_quat(),
                        base_q_xyzw=(Rotation.from_quat(controller.qb0)*C.inv()*base*C).as_quat())
                else:
                    world = Rotation.from_matrix(controller.r0)*C*Rotation.from_quat(controller.qp0).inv()*Rotation.from_quat(sample['platform_q_xyzw'])*C.inv()
                target,details = controller.update(sample)
                target_q = initial_q+np.asarray(kin.inverse_kinematics(target))-ik_start
                if (target_q<low).any() or (target_q>high).any() or (measured<low).any() or (measured>high).any():
                    raise RuntimeError(f'{method}: outside actual Force stroke limits at {t:.3f}')
                force,_ = pid.update(target_q,measured,sample_ns=max(stamps),now_ns=stamp,position_stamps_ns=stamps)
                request = hold+force
                limited = clamp_force_n(request,-cap,cap)
                encoded = quantize_force_g_with_n_limits(n_to_g(limited),-cap,cap)
                final = np.asarray(g_to_n(encoded))
                pid.track_applied(final-hold)
                plant.command(final)
                output = (t,(true_p*true_ref.inv()).as_rotvec(degrees=True),
                          (world*true_p.inv()).as_rotvec(degrees=True),np.rad2deg(rb.apply(wb)),
                          np.rad2deg(true_p.apply(wp)),final,abs(request)>cap,details['ladrc_saturated_axes'],
                          q_true,true_p.as_matrix(),target[:3])
                for channel,value in zip(samples,output):
                    samples[channel].append(value)
        plant.advance(wb,ab,rb,t)
    return {k:np.asarray(v) for k,v in samples.items()}


def plot_cases(out, results):
    fig, axs = plt.subplots(len(results),2,figsize=(12,3*len(results)),layout='constrained',squeeze=False)
    for index,(key,case) in enumerate(results.items()):
        x = axs[index]
        for method in case['metrics']:
            with np.load(out/f'{key}_{method}.npz') as data:
                x[0].plot(data['t'],np.linalg.norm(data['error'],axis=1),label=method,lw=.8)
                x[1].plot(data['t'],data['error'][:,2],label=method,lw=.8)
        for ax,label in zip(x,('True SO(3) error (deg)','True Yaw error (deg)')):
            ax.axvspan(START,STOP,color='.85',alpha=.4)
            ax.set(title=key,xlabel='Time (s)',ylabel=label)
            if case['metrics']:
                ax.legend()
                ax.grid(alpha=.25)
            else:
                ax.text(.08,.85,'Stroke-bound termination (s)',transform=ax.transAxes,va='top')
                for i,(method,failure) in enumerate(case['failures'].items()):
                    ax.text(.08,.67-i*.13,f'{method}  {failure.rsplit(" ",1)[-1]}',transform=ax.transAxes)
                ax.set_axis_off()
    fig.savefig(out/'closed_loop.png',dpi=150)
    plt.close(fig)


def main(out, settings, keys):
    cal,geo = calibration()
    captured = v1.read_json(CAPTURE/'motion_parent_configuration.json')
    results = {}
    for key in keys:
        case,model=LOOPS[key]
        outputs = {}
        failures = {}
        for method in METHODS:
            try:
                result = run(case,model,method,settings,cal,geo,captured)
            except (ValueError,RuntimeError,np.linalg.LinAlgError) as exc:
                failures[method] = str(exc)
                print(key,method,'failed',exc,flush=True)
                continue
            outputs[method] = result
            np.savez_compressed(out/f'{key}_{method}.npz',**result)
            print(key,method,metrics(result)['true_active_so3_rmse_deg'],flush=True)
        results[key] = dict(case=asdict(case),plant=asdict(model),
                            metrics={k:metrics(x) for k,x in outputs.items()},failures=failures,
                            frequency=frf(outputs) if len(outputs)==len(METHODS) else None)
    plot_cases(out,results)
    (out/'closed_loop.json').write_text(json.dumps(v1.clean(dict(hardware_write_count=0,
        scope='Reduced rigid dynamics, exogenous Base. Real Force control code and common measured-run parameters; no hardware model fit.',
        force_config=captured['effective_pid'],actuator_policy=captured['output_policy'],
        attitude_config=captured['plan']['attitude_parameters'],cases=results)),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--selection',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--cases',nargs='+',choices=list(LOOPS),default=list(LOOPS))
    a=parser.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    main(a.out,Settings(**v1.read_json(a.selection)['selected']),a.cases)
