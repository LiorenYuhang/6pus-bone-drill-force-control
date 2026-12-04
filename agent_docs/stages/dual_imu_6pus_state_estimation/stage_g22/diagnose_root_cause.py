"""Generate comprehensive root cause diagnosis figures and CSV tables."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy import signal

run_dir = Path("results/dual_imu_6pus_state_estimation/Stage_G21_real_20261129_190615")
out_dir = Path("results/dual_imu_6pus_state_estimation/Stage_G22_offline_20261129")
plot_dir = out_dir / "plots"
plot_dir.mkdir(parents=True, exist_ok=True)

# 1. Load data
print("Loading tracking and reference details...")
tr_records = []
with open(run_dir / "control/tracking.jsonl") as f:
    for line in f:
        tr_records.append(json.loads(line))

det_records = []
with open(run_dir / "control/parent_reference_details.jsonl") as f:
    for line in f:
        det_records.append(json.loads(line))

est_records = []
with open(run_dir / "estimator/estimator_state.jsonl") as f:
    for line in f:
        est_records.append(json.loads(line))

stab_tr = [r for r in tr_records if r["phase"] == "stabilize"]
det_by_seq = {d["command_seq"]: d for d in det_records}

times = np.array([r["phase_elapsed_s"] for r in stab_tr])
act_steps = np.array([r["actual_positions_steps"] for r in stab_tr])
tgt_steps = np.array([r["target_positions_steps"] for r in stab_tr])
fk_pose = np.array([r["actual_pose_m_rad"] for r in stab_tr])

pos_W = []
task_p = []
req_xyz = []
tgt_xyz = []
for r in stab_tr:
    seq = r["command_seq"]
    d = det_by_seq.get(seq, {})
    att = d.get("attitude", {})
    g = att.get("stage_g_translation", {})
    pos_W.append(g.get("position_W_m", [0,0,0]))
    task_p.append(att.get("task_pd_p_m", [0,0,0]))
    req_xyz.append(d.get("target_request", {}).get("requested_pose_m_rad", [0,0,0,0,0,0])[:3])
    tgt_xyz.append(d.get("target_pose_m_rad", [0,0,0,0,0,0])[:3])

pos_W = np.array(pos_W) * 1000 # mm
task_p = np.array(task_p) * 1000 # mm
req_xyz = np.array(req_xyz) * 1000 # mm
tgt_xyz = np.array(tgt_xyz) * 1000 # mm
fk_xyz = fk_pose[:, :3] * 1000 # mm
fk_rpy = np.rad2deg(fk_pose[:, 3:]) # deg

# Plot 1: 10-node timeline comparison
print("Generating root_cause_10_nodes_timeline.png...")
fig, axs = plt.subplots(5, 1, figsize=(14, 16), sharex=True)

# Panel 1: Estimator Base Position p_WB
axs[0].plot(times, pos_W[:, 0], label="Est p_WB X (mm)", color="tab:blue")
axs[0].plot(times, pos_W[:, 1], label="Est p_WB Y (mm)", color="tab:orange")
axs[0].plot(times, pos_W[:, 2], label="Est p_WB Z (mm)", color="tab:green")
axs[0].axvline(8.0, color="red", linestyle="--", label="Handover (8.0s)")
axs[0].set_ylabel("Est p_WB [mm]")
axs[0].set_title("Node 7: Estimated Base Translation in World (g_translation)")
axs[0].grid(True, alpha=0.3)
axs[0].legend(loc="upper left")

# Panel 2: TaskPD and Requested XYZ
axs[1].plot(times, task_p[:, 0], label="TaskPD X (mm)", linestyle=":", color="tab:blue")
axs[1].plot(times, task_p[:, 1], label="TaskPD Y (mm)", linestyle=":", color="tab:orange")
axs[1].plot(times, req_xyz[:, 0] - req_xyz[0, 0], label="Req delta X (mm)", color="tab:blue")
axs[1].plot(times, req_xyz[:, 1] - req_xyz[0, 1], label="Req delta Y (mm)", color="tab:orange")
axs[1].axvline(8.0, color="red", linestyle="--")
axs[1].set_ylabel("Translation Req [mm]")
axs[1].set_title("Node 9 & 10a: TaskPD Output and Requested Pose")
axs[1].grid(True, alpha=0.3)
axs[1].legend(loc="upper left")

# Panel 3: Dispatched Target Steps vs Actual Steps (Axis 1 & 2)
axs[2].plot(times, tgt_steps[:, 0] - 1000, label="Target Motor 1 (steps)", color="tab:blue")
axs[2].plot(times, act_steps[:, 0] - 1000, label="Actual Motor 1 (steps)", linestyle="--", color="tab:blue", alpha=0.7)
axs[2].plot(times, tgt_steps[:, 1] - 1000, label="Target Motor 2 (steps)", color="tab:orange")
axs[2].plot(times, act_steps[:, 1] - 1000, label="Actual Motor 2 (steps)", linestyle="--", color="tab:orange", alpha=0.7)
axs[2].axvline(8.0, color="red", linestyle="--")
axs[2].set_ylabel("Motor Steps - 1000")
axs[2].set_title("Node 10c & 10d: Actuator Steps (Command vs Encoder Actual)")
axs[2].grid(True, alpha=0.3)
axs[2].legend(loc="upper left")

# Panel 4: Actual FK XYZ
axs[3].plot(times, fk_xyz[:, 0] - fk_xyz[0, 0], label="FK delta X (mm)", color="tab:blue")
axs[3].plot(times, fk_xyz[:, 1] - fk_xyz[0, 1], label="FK delta Y (mm)", color="tab:orange")
axs[3].plot(times, fk_xyz[:, 2] - fk_xyz[0, 2], label="FK delta Z (mm)", color="tab:green")
axs[3].axvline(8.0, color="red", linestyle="--")
axs[3].set_ylabel("FK delta [mm]")
axs[3].set_title("Node 6: Actual Moving Platform FK Translation")
axs[3].grid(True, alpha=0.3)
axs[3].legend(loc="upper left")

# Panel 5: Actual FK RPY
axs[4].plot(times, fk_rpy[:, 0], label="FK Roll (deg)", color="tab:red")
axs[4].plot(times, fk_rpy[:, 1], label="FK Pitch (deg)", color="tab:purple")
axs[4].plot(times, fk_rpy[:, 2], label="FK Yaw (deg)", color="tab:brown")
axs[4].axvline(8.0, color="red", linestyle="--")
axs[4].set_ylabel("FK RPY [deg]")
axs[4].set_xlabel("Time [s]")
axs[4].set_title("Coupled Platform Orientation (Attitude Degradation Under Translation Shaking)")
axs[4].grid(True, alpha=0.3)
axs[4].legend(loc="upper left")

plt.tight_layout()
plt.savefig(plot_dir / "root_cause_10_nodes_timeline.png", dpi=150)
plt.close()

# Plot 2: PSD comparing Pre-8s vs Post-8s
print("Generating spectral_comparison_pre_post_handover.png...")
fig, axs = plt.subplots(2, 2, figsize=(14, 10))

pre_mask = times < 8.0
post_mask = times >= 10.0
fs = 50.0

# FK X PSD
f_pre, pxx_x_pre = signal.welch(fk_xyz[pre_mask, 0] - np.mean(fk_xyz[pre_mask, 0]), fs=fs, nperseg=256)
f_post, pxx_x_post = signal.welch(fk_xyz[post_mask, 0] - np.mean(fk_xyz[post_mask, 0]), fs=fs, nperseg=512)
axs[0, 0].semilogy(f_pre, pxx_x_pre, label="Pre-8s (Attitude Only)", color="tab:green")
axs[0, 0].semilogy(f_post, pxx_x_post, label="Post-8s (6-DOF Active)", color="tab:red")
axs[0, 0].axvline(0.20, color="black", linestyle="--", label="0.20 Hz Resonance")
axs[0, 0].set_xlim(0, 2.0)
axs[0, 0].set_title("FK X Power Spectral Density")
axs[0, 0].set_ylabel("PSD [mm^2 / Hz]")
axs[0, 0].grid(True, alpha=0.3)
axs[0, 0].legend()

# FK Y PSD
f_pre, pxx_y_pre = signal.welch(fk_xyz[pre_mask, 1] - np.mean(fk_xyz[pre_mask, 1]), fs=fs, nperseg=256)
f_post, pxx_y_post = signal.welch(fk_xyz[post_mask, 1] - np.mean(fk_xyz[post_mask, 1]), fs=fs, nperseg=512)
axs[0, 1].semilogy(f_pre, pxx_y_pre, label="Pre-8s", color="tab:green")
axs[0, 1].semilogy(f_post, pxx_y_post, label="Post-8s", color="tab:red")
axs[0, 1].axvline(0.20, color="black", linestyle="--", label="0.20 Hz")
axs[0, 1].set_xlim(0, 2.0)
axs[0, 1].set_title("FK Y Power Spectral Density")
axs[0, 1].set_ylabel("PSD [mm^2 / Hz]")
axs[0, 1].grid(True, alpha=0.3)
axs[0, 1].legend()

# Motor 1 Steps PSD
f_pre, pxx_m_pre = signal.welch(act_steps[pre_mask, 0] - np.mean(act_steps[pre_mask, 0]), fs=fs, nperseg=256)
f_post, pxx_m_post = signal.welch(act_steps[post_mask, 0] - np.mean(act_steps[post_mask, 0]), fs=fs, nperseg=512)
axs[1, 0].semilogy(f_pre, pxx_m_pre, label="Pre-8s", color="tab:green")
axs[1, 0].semilogy(f_post, pxx_m_post, label="Post-8s", color="tab:red")
axs[1, 0].axvline(0.20, color="black", linestyle="--", label="0.20 Hz")
axs[1, 0].set_xlim(0, 2.0)
axs[1, 0].set_title("Motor 1 Steps Power Spectral Density")
axs[1, 0].set_ylabel("PSD [steps^2 / Hz]")
axs[1, 0].set_xlabel("Frequency [Hz]")
axs[1, 0].grid(True, alpha=0.3)
axs[1, 0].legend()

# Roll PSD
f_pre, pxx_r_pre = signal.welch(fk_rpy[pre_mask, 0] - np.mean(fk_rpy[pre_mask, 0]), fs=fs, nperseg=256)
f_post, pxx_r_post = signal.welch(fk_rpy[post_mask, 0] - np.mean(fk_rpy[post_mask, 0]), fs=fs, nperseg=512)
axs[1, 1].semilogy(f_pre, pxx_r_pre, label="Pre-8s", color="tab:green")
axs[1, 1].semilogy(f_post, pxx_r_post, label="Post-8s", color="tab:red")
axs[1, 1].axvline(0.20, color="black", linestyle="--", label="0.20 Hz")
axs[1, 1].set_xlim(0, 2.0)
axs[1, 1].set_title("Platform Roll Power Spectral Density")
axs[1, 1].set_ylabel("PSD [deg^2 / Hz]")
axs[1, 1].set_xlabel("Frequency [Hz]")
axs[1, 1].grid(True, alpha=0.3)
axs[1, 1].legend()

plt.tight_layout()
plt.savefig(plot_dir / "spectral_comparison_pre_post_handover.png", dpi=150)
plt.close()

print("All diagnostic figures successfully created!")

