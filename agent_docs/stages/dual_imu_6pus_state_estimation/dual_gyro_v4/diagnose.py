"""Local encoder-to-FK sensitivity and history associations on the recorded B trajectory."""
import numpy as np
from scipy.spatial.transform import Rotation
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics


def jacobian(kin, steps, config):
    nominal = np.asarray(config.operating_home_stroke_m)
    home = np.asarray(config.operating_home_raw_steps)
    q = nominal + (steps-home)*config.meters_per_step
    fk = kin.forward_kinematics_with_metrics(q)
    if not fk.converged:
        raise ValueError('recorded pose is outside converged local FK diagnostic')
    basis = np.eye(6)*config.meters_per_step
    derivative = []
    for dq in basis:
        plus = kin.forward_kinematics_with_metrics(q+dq,initial_guess=fk.pose)
        minus = kin.forward_kinematics_with_metrics(q-dq,initial_guess=fk.pose)
        if not plus.converged or not minus.converged:
            raise ValueError('FK derivative could not be evaluated at recorded pose')
        delta = Rotation.from_matrix(np.asarray(plus.rotation_matrix)@np.asarray(minus.rotation_matrix).T).as_rotvec(degrees=True)/2.
        derivative.append(delta)
    return np.asarray(derivative).T


def run(ablation, geometry_config):
    kin=Analytical6PusKinematics(config_path=geometry_config)
    g=kin.geometry_config
    output={}
    windows=ablation['b_diagnostic']['diagnostics']
    for label,row in windows.items():
        steps=np.array(row['encoder_steps_median'])
        j=jacobian(kin,steps,g)
        target=row['telescope']['fk_anchor']['mean_deg'][2]
        variance_lim=0.5*np.sum(abs(j[2]))
        scale=np.dot(j[2],j[2])
        output[label]=dict(steps=steps, fk_drot_deg_per_step=j, yaw_linear_half_step_bound_deg=variance_lim,
            observed_yaw_disagreement_deg=target,
            equivalent_minimum_norm_step_vector_for_yaw_only=(j[2]*target/scale if scale>0 else None))
    return dict(model_id=g.model_id, operating_home_steps=g.operating_home_raw_steps,
        operating_home_stroke_m=g.operating_home_stroke_m, meters_per_step=g.meters_per_step,
        firmware_mechanical_backlash_known=False, windows=output,
        scope='Local linearized quantization bound at median static steps. Equivalent step vectors demonstrate nonuniqueness; they are not identified encoder offsets.')
