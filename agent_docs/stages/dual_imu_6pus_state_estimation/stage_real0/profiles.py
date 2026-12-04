"""Stage Real-0: Conservative, Step-Gated Real-Hardware Deployment Profiles.

Explicitly separates conservative first-hardware parameters from SIL benchmark gains.
Hard software ceilings prevent operator typos from injecting runaway gains or stroke limits.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import bootstrap_real0
from deploy_core import VibrationControlConfig

# Hard upper safety ceilings for first real-hardware deployment (never exceeded)
MAX_REAL_K_FF = (0.60, 0.60, 0.40)
MAX_REAL_TAU_LEAD_S = (0.10, 0.10, 0.08)
MAX_REAL_KD_SKYHOOK = (0.020, 0.020, 0.015)
MAX_REAL_P_LIMIT_M = (0.010, 0.010, 0.006)
MAX_REAL_VMAX_M_S = 0.025
MAX_REAL_AMAX_M_S2 = 0.250
MIN_REAL_ACC_DEADBAND_M_S2 = 0.025


@dataclass(frozen=True)
class RealHardwareProfile:
    name: str
    step_label: str
    description: str
    controller_mode: str  # "deploy_xyz_off" or "deploy_xyz_on"
    duration_s: float
    baseline_s: float
    vmax_m_s: float
    amax_m_s2: float
    return_to_start: bool
    vibration: VibrationControlConfig
    entry_criteria: str
    exit_criteria: str
    rollback_action: str

    def to_dict(self) -> dict:
        d = asdict(self)
        return d


REAL_PROFILES: dict[str, RealHardwareProfile] = {
    "step1_shadow": RealHardwareProfile(
        name="step1_shadow",
        step_label="Step 1",
        description="Original Force LADRC Attitude + XYZ Shadow Mode (compute & log only, zero translation dispatched)",
        controller_mode="deploy_xyz_off",
        duration_s=20.0,
        baseline_s=5.0,
        vmax_m_s=0.015,
        amax_m_s2=0.120,
        return_to_start=False,
        vibration=VibrationControlConfig(
            active_axes=(0, 1, 2),
            f_hp_hz=0.35,
            f_n_hz=(0.65, 0.65, 0.65),
            zeta=0.70,
            k_ff=(0.35, 0.35, 0.20),
            tau_lead_s=(0.06, 0.06, 0.05),
            kd_skyhook=(0.008, 0.008, 0.005),
            skyhook_hp_hz=0.50,
            p_limit_m=(0.006, 0.006, 0.004),
            acc_deadband_m_s2=0.030,
            shadow_mode=True,
        ),
        entry_criteria="preflight_check PASS; operator verified mechanical clearance & E-stop reachable; 6 axes in Mode 0 within [400, 1600] steps.",
        exit_criteria="20s run completes motion_complete + Mode 0 anchored; Child max_imu_age < 60 ms; 0 faults; shadow p_offset finite and zero at rest; attitude identical to Force baseline.",
        rollback_action="Write stop_request.json or Ctrl+C; verify all_mode0_exit_confirmed=true; inspect estimator/parent/child logs before retry.",
    ),
    "step2_zero_conservative": RealHardwareProfile(
        name="step2_zero_conservative",
        step_label="Step 2",
        description="Active XYZ enabled with conservative gains under zero disturbance (20s stillness check for autonomous drift)",
        controller_mode="deploy_xyz_on",
        duration_s=20.0,
        baseline_s=5.0,
        vmax_m_s=0.015,
        amax_m_s2=0.120,
        return_to_start=False,
        vibration=VibrationControlConfig(
            active_axes=(0, 1, 2),
            f_hp_hz=0.35,
            f_n_hz=(0.65, 0.65, 0.65),
            zeta=0.70,
            k_ff=(0.35, 0.35, 0.20),
            tau_lead_s=(0.06, 0.06, 0.05),
            kd_skyhook=(0.008, 0.008, 0.005),
            skyhook_hp_hz=0.50,
            p_limit_m=(0.006, 0.006, 0.004),
            acc_deadband_m_s2=0.030,
            shadow_mode=False,
        ),
        entry_criteria="Step 1 PASSED with 0 faults and shadow p_offset RMS < 0.1 mm at rest; base firmly stationary on bench.",
        exit_criteria="20s stationary run completes motion_complete + Mode 0 anchored; actual slider PTP < 5 steps (0.125 mm); zero 0.20 Hz oscillation; Imax < 300 mA.",
        rollback_action="Immediate stop_request.json / Ctrl+C; fall back to Step 1 Shadow Mode; inspect static acceleration residual and deadband margin.",
    ),
    "step3_single_y": RealHardwareProfile(
        name="step3_single_y",
        step_label="Step 3",
        description="Single-axis Y active suppression only (k_ff=0.35, p_limit=6 mm, conservative vmax/amax) under gentle handheld Y motion",
        controller_mode="deploy_xyz_on",
        duration_s=20.0,
        baseline_s=5.0,
        vmax_m_s=0.015,
        amax_m_s2=0.120,
        return_to_start=False,
        vibration=VibrationControlConfig(
            active_axes=(1,),
            f_hp_hz=0.35,
            f_n_hz=(0.65, 0.65, 0.65),
            zeta=0.70,
            k_ff=(0.0, 0.35, 0.0),
            tau_lead_s=(0.0, 0.06, 0.0),
            kd_skyhook=(0.0, 0.008, 0.0),
            skyhook_hp_hz=0.50,
            p_limit_m=(0.006, 0.006, 0.004),
            acc_deadband_m_s2=0.030,
            shadow_mode=False,
        ),
        entry_criteria="Step 2 PASSED with stationary PTP < 5 steps and zero self-oscillation.",
        exit_criteria="motion_complete + Mode 0 anchored; Y-axis in-band (0.8-2.5 Hz) Platform/Base acc RMS ratio < 1.0; attitude RMS Roll/Pitch < 0.3 deg, Yaw < 0.8 deg; Imax < 600 mA; no rebound after stopping.",
        rollback_action="Stop handheld motion -> hold still for runout/final_hold or trigger stop_request.json; if oscillation or >0.5 deg attitude degradation occurs, revert to Step 1 Shadow Mode.",
    ),
    "step4a_single_x": RealHardwareProfile(
        name="step4a_single_x",
        step_label="Step 4a",
        description="Single-axis X active suppression only (k_ff=0.35, p_limit=6 mm) under gentle handheld X motion",
        controller_mode="deploy_xyz_on",
        duration_s=20.0,
        baseline_s=5.0,
        vmax_m_s=0.015,
        amax_m_s2=0.120,
        return_to_start=False,
        vibration=VibrationControlConfig(
            active_axes=(0,),
            f_hp_hz=0.35,
            f_n_hz=(0.65, 0.65, 0.65),
            zeta=0.70,
            k_ff=(0.35, 0.0, 0.0),
            tau_lead_s=(0.06, 0.0, 0.0),
            kd_skyhook=(0.008, 0.0, 0.0),
            skyhook_hp_hz=0.50,
            p_limit_m=(0.006, 0.006, 0.004),
            acc_deadband_m_s2=0.030,
            shadow_mode=False,
        ),
        entry_criteria="Step 3 (Y-axis) PASSED with positive suppression and clean Mode 0 exit.",
        exit_criteria="motion_complete + Mode 0 anchored; X-axis in-band acc RMS ratio < 1.0; Roll/Pitch < 0.3 deg; Imax < 600 mA.",
        rollback_action="Revert to Step 3 (Y-only) or Step 1 Shadow Mode; inspect X-axis IMU sign/extrinsic consistency.",
    ),
    "step4b_single_z": RealHardwareProfile(
        name="step4b_single_z",
        step_label="Step 4b",
        description="Single-axis Z active suppression only (k_ff=0.20, p_limit=4 mm) under gentle handheld Z motion",
        controller_mode="deploy_xyz_on",
        duration_s=20.0,
        baseline_s=5.0,
        vmax_m_s=0.015,
        amax_m_s2=0.120,
        return_to_start=False,
        vibration=VibrationControlConfig(
            active_axes=(2,),
            f_hp_hz=0.35,
            f_n_hz=(0.65, 0.65, 0.65),
            zeta=0.70,
            k_ff=(0.0, 0.0, 0.20),
            tau_lead_s=(0.0, 0.0, 0.05),
            kd_skyhook=(0.0, 0.0, 0.005),
            skyhook_hp_hz=0.50,
            p_limit_m=(0.006, 0.006, 0.004),
            acc_deadband_m_s2=0.030,
            shadow_mode=False,
        ),
        entry_criteria="Step 4a (X-axis) PASSED; verify gravity baseline static residual < 0.05 m/s^2.",
        exit_criteria="motion_complete + Mode 0 anchored; Z-axis in-band acc RMS ratio < 1.0; Axis-2 lag Yaw coupling < 0.8 deg; Imax < 700 mA.",
        rollback_action="Revert to XY-only (exclude Z) or Step 1 Shadow Mode if Z excites Axis-2 Yaw lag or high current.",
    ),
    "step4c_xyz_conservative": RealHardwareProfile(
        name="step4c_xyz_conservative",
        step_label="Step 4c",
        description="3-axis XYZ combined active suppression with conservative hardware gains (k_ff=0.35/0.35/0.20, p_limit=6/6/4 mm)",
        controller_mode="deploy_xyz_on",
        duration_s=20.0,
        baseline_s=5.0,
        vmax_m_s=0.015,
        amax_m_s2=0.120,
        return_to_start=False,
        vibration=VibrationControlConfig(
            active_axes=(0, 1, 2),
            f_hp_hz=0.35,
            f_n_hz=(0.65, 0.65, 0.65),
            zeta=0.70,
            k_ff=(0.35, 0.35, 0.20),
            tau_lead_s=(0.06, 0.06, 0.05),
            kd_skyhook=(0.008, 0.008, 0.005),
            skyhook_hp_hz=0.50,
            p_limit_m=(0.006, 0.006, 0.004),
            acc_deadband_m_s2=0.030,
            shadow_mode=False,
        ),
        entry_criteria="Steps 3, 4a, and 4b ALL PASSED individually with clean Mode 0 exits and zero faults.",
        exit_criteria="motion_complete + Mode 0 anchored; X/Y/Z all show in-band acc RMS ratio < 1.0; attitude preserved within baseline margin; Imax < 800 mA; zero mechanical bound violations.",
        rollback_action="Stop handheld motion -> Mode 0 exit; fall back to Step 3 (Y-only) or XY-only (k_ff_z=0) if combined saturation occurs.",
    ),
}


def validate_profile_safety(prof: RealHardwareProfile) -> None:
    """Enforce hard real-hardware safety ceilings on any profile before execution."""
    v = prof.vibration
    for ax in range(3):
        if not (0.0 <= v.k_ff[ax] <= MAX_REAL_K_FF[ax]):
            raise ValueError(f"Unsafe k_ff[{ax}]={v.k_ff[ax]} exceeds real ceiling {MAX_REAL_K_FF[ax]}")
        if not (0.0 <= v.tau_lead_s[ax] <= MAX_REAL_TAU_LEAD_S[ax]):
            raise ValueError(f"Unsafe tau_lead_s[{ax}]={v.tau_lead_s[ax]} exceeds real ceiling {MAX_REAL_TAU_LEAD_S[ax]}")
        if not (0.0 <= v.kd_skyhook[ax] <= MAX_REAL_KD_SKYHOOK[ax]):
            raise ValueError(f"Unsafe kd_skyhook[{ax}]={v.kd_skyhook[ax]} exceeds real ceiling {MAX_REAL_KD_SKYHOOK[ax]}")
        if not (0.0 < v.p_limit_m[ax] <= MAX_REAL_P_LIMIT_M[ax]):
            raise ValueError(f"Unsafe p_limit_m[{ax}]={v.p_limit_m[ax]} exceeds real ceiling {MAX_REAL_P_LIMIT_M[ax]}")
    if v.acc_deadband_m_s2 < MIN_REAL_ACC_DEADBAND_M_S2:
        raise ValueError(f"Unsafe acc_deadband={v.acc_deadband_m_s2} below minimum {MIN_REAL_ACC_DEADBAND_M_S2}")
    if not (0.0 < prof.vmax_m_s <= MAX_REAL_VMAX_M_S):
        raise ValueError(f"Unsafe vmax={prof.vmax_m_s} exceeds real ceiling {MAX_REAL_VMAX_M_S}")
    if not (0.0 < prof.amax_m_s2 <= MAX_REAL_AMAX_M_S2):
        raise ValueError(f"Unsafe amax={prof.amax_m_s2} exceeds real ceiling {MAX_REAL_AMAX_M_S2}")
    if prof.controller_mode == "deploy_xyz_off" and not v.shadow_mode:
        raise ValueError("deploy_xyz_off profile must enforce shadow_mode=True")
