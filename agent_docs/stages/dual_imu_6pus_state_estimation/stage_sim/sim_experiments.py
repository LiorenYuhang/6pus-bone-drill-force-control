"""Stage Sim: Simulation Experiment Suite & Benchmark Engine."""
import bootstrap_sim
import numpy as np
from pathlib import Path
from sim_dynamics import SixPusDynamics
from sim_sensors import SensorSuite
from sim_controllers import (
    ForceAttitudeController,
    G21ReproductionController,
    DecoupledVibrationController
)

class ExperimentRunner:
    """Executes a single simulation run under specified controller and disturbance."""
    def __init__(self, duration_s=10.0, dt_sim=0.001, controller_rate_hz=50.0):
        self.duration_s = float(duration_s)
        self.dt_sim = float(dt_sim)
        self.ctrl_dt = 1.0 / float(controller_rate_hz)
        self.steps = int(self.duration_s / self.dt_sim)

    def run(self, controller_type="force_baseline", disturbance_func=None, dyn_kwargs=None, sensor_kwargs=None, ctrl_kwargs=None):
        dyn_args = dyn_kwargs or {}
        sen_args = sensor_kwargs or {}
        c_kwargs = ctrl_kwargs or {}
        
        dyn = SixPusDynamics(dt=self.dt_sim, **dyn_args)
        sensors = SensorSuite(dt_sim=self.dt_sim, **sen_args)
        
        # Instantiate controller
        if controller_type == "force_baseline":
            ctrl = ForceAttitudeController(kin=dyn.kin)
            ctrl_mode = "attitude_only"
        elif controller_type == "g21_reproduction":
            ctrl = G21ReproductionController(kin=dyn.kin, **c_kwargs)
            ctrl_mode = "g21"
        elif controller_type == "decoupled_single_axis_x":
            params = dict(active_axes=(0,), k_ff=1.0, kd_skyhook=0.030, p_limit=0.015)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "ff_only_single_axis_x":
            params = dict(active_axes=(0,), k_ff=1.0, kd_skyhook=0.0, p_limit=0.015)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "fb_only_single_axis_x":
            params = dict(active_axes=(0,), k_ff=0.0, kd_skyhook=0.030, p_limit=0.015)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "decoupled_single_axis_y":
            params = dict(active_axes=(1,), k_ff=1.0, kd_skyhook=0.030, p_limit=0.015)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "ff_only_single_axis_y":
            params = dict(active_axes=(1,), k_ff=1.0, kd_skyhook=0.0, p_limit=0.015)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "fb_only_single_axis_y":
            params = dict(active_axes=(1,), k_ff=0.0, kd_skyhook=0.030, p_limit=0.015)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "decoupled_single_axis_z":
            params = dict(active_axes=(2,), k_ff=0.5, kd_skyhook=0.015, p_limit=0.010)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "ff_only_single_axis_z":
            params = dict(active_axes=(2,), k_ff=0.5, kd_skyhook=0.0, p_limit=0.010)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type == "fb_only_single_axis_z":
            params = dict(active_axes=(2,), k_ff=0.0, kd_skyhook=0.015, p_limit=0.010)
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        elif controller_type in ("decoupled_xyz", "full_6dof"):
            params = dict(
                active_axes=(0, 1, 2),
                k_ff=[1.0, 1.0, 0.5],
                kd_skyhook=[0.030, 0.030, 0.015],
                p_limit=[0.015, 0.015, 0.010]
            )
            params.update(c_kwargs)
            ctrl = DecoupledVibrationController(kin=dyn.kin, **params)
            ctrl_mode = "vibration_decoupled"
        else:
            raise ValueError(f"Unknown controller_type: {controller_type}")
            
        # Logging arrays
        times = []
        base_acc_W = []
        plat_acc_W = []
        base_pos_W = []
        plat_pos_W = []
        base_rpy = []
        plat_rpy = []
        q_actual = []
        q_target = []
        cmd_offsets = []
        
        t_last_ctrl = -1.0
        current_q_cmd = dyn.nominal_q.copy()
        current_offset = np.zeros(3)
        
        # Calibration / static capture
        dyn.reset()
        
        for k in range(self.steps):
            t = k * self.dt_sim
            
            # External disturbance force and torque on base
            f_ext, tau_ext = (np.zeros(3), np.zeros(3))
            if disturbance_func is not None:
                f_ext, tau_ext = disturbance_func(t)
                
            # Physics step
            state = dyn.step(current_q_cmd, f_ext_base=f_ext, torque_ext_base=tau_ext)
            
            # Sensor step
            sens = sensors.sample(t, state)
            
            # Controller step (50Hz)
            if t - t_last_ctrl >= self.ctrl_dt - 1e-6:
                t_last_ctrl = t
                if sens["has_new_imu"] or sens["imu"] is not None:
                    # Controller only sees sensor packets!
                    imu_p = sens["imu"]
                    enc_p = sens["latest_encoder"]
                    
                    q_b = imu_p["base"]["q_xyzw"]
                    q_p = imu_p["platform"]["q_xyzw"]
                    a_b_raw = imu_p["base"]["acc"]
                    a_p_raw = imu_p["platform"]["acc"]
                    steps = enc_p["steps"]
                    
                    if ctrl_mode == "attitude_only":
                        current_q_cmd = ctrl.update(q_b, q_p, dt=self.ctrl_dt)
                        current_offset = np.zeros(3)
                    elif ctrl_mode == "g21":
                        current_q_cmd, current_offset = ctrl.update_with_translation(
                            q_b, q_p, a_b_raw, a_p_raw, steps, dt=self.ctrl_dt
                        )
                    elif ctrl_mode == "vibration_decoupled":
                        # Compute mechanical origin acceleration from sensor packet
                        # C_B and C_P are Rz(90)
                        C = ctrl.C
                        a_b_orig = C @ a_b_raw
                        a_p_orig = C @ a_p_raw
                        current_q_cmd, current_offset, _ = ctrl.update_vibration(
                            q_b, q_p, a_b_orig, a_p_orig, steps, dt=self.ctrl_dt
                        )
                        
            # Record log every 5ms (200Hz logging)
            if k % 5 == 0:
                times.append(t)
                base_acc_W.append(state["a_B"])
                plat_acc_W.append(state["a_P"])
                base_pos_W.append(state["p_B"])
                plat_pos_W.append(state["p_P"])
                base_rpy.append(dyn.R_B.copy())
                plat_rpy.append(dyn.R_P.copy())
                q_actual.append(state["q"])
                q_target.append(current_q_cmd.copy())
                cmd_offsets.append(current_offset.copy())
                
        times = np.array(times)
        base_acc_W = np.array(base_acc_W)
        plat_acc_W = np.array(plat_acc_W)
        base_pos_W = np.array(base_pos_W)
        plat_pos_W = np.array(plat_pos_W)
        base_rpy = np.array(base_rpy)
        plat_rpy = np.array(plat_rpy)
        q_actual = np.array(q_actual)
        cmd_offsets = np.array(cmd_offsets)
        
        # Calculate evaluation metrics
        # Band-limited acceleration RMS (0.5 to 3.0 Hz)
        dt_log = times[1] - times[0]
        fs_log = 1.0 / dt_log
        
        # Steady state window: exclude initial transient (first 1.5 seconds)
        mask_steady = times >= 1.5
        
        b_rms = np.sqrt(np.mean(base_acc_W[mask_steady] ** 2, axis=0))
        p_rms = np.sqrt(np.mean(plat_acc_W[mask_steady] ** 2, axis=0))
        
        ratio = p_rms / np.maximum(b_rms, 1e-6)
        
        return {
            "times": times,
            "base_acc": base_acc_W,
            "plat_acc": plat_acc_W,
            "base_pos": base_pos_W,
            "plat_pos": plat_pos_W,
            "base_rpy": base_rpy,
            "plat_rpy": plat_rpy,
            "q_actual": q_actual,
            "cmd_offsets": cmd_offsets,
            "b_rms": b_rms,
            "p_rms": p_rms,
            "ratio": ratio,
            "max_stroke_ptp_steps": np.max(np.ptp(q_actual[mask_steady], axis=0)) / 25e-6
        }
