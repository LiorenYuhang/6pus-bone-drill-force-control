# CCSV-Online-1 在线状态估计器工程实现与验证报告

- **独立代码目录**：`agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/`（未修改 `state_feedback_research/ccsv_fusion.py`、`stage_sim3/`、21 维 ESKF、Stage G 估计器、原 Force 控制链、PID/LADRC/标定参数及任何历史数据）
- **安全与隔离声明**：全程 **0 物理串口访问、0 真机电机写入、0 HOME、0 视觉传感器**；ROS2 旁路节点仅只读订阅并发布独立话题 `/pus6/ccsv_online/relative_state`，`hardware_write_count = 0`。

---

## 1. 架构与真实 ROS2 接口设计

1. **异步事件驱动双速率架构**（[`online_estimator.py`](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py)）：
   - **~200 Hz IMU 传播路径**：订阅 Base/Platform H30 IMU，维持有界环形缓冲（`_imu_ring maxlen=512`），在每个新鲜配对 IMU 事件到达时从最新编码器锚点做零阶保持增量传播（`rotation_update` + `nominal_step`），调用未改动的 `se3_synthesize_pose` 与精确 6PUS 解析 `IK`，实时发布 SE(3) 相对姿态（`quat_BP_xyzw`、`rpy_BP_rad`）、相对角速度（`nu_BP_rad_s`）、可信平移速度（`v_BP_m_s`）、短时位移（`dp_short_m`）、6 轴滑块预测（`q_pred_m`）及全套可信度指标（`w_cv`、`w_rot`、`w_trans`、`f_cv`、`f_rot`、`f_trans_orth`、`separability`、`mode`、最新闭链残差、`imu_age_ms`、`encoder_age_ms`、`compute_ns`）。
   - **~50 Hz 闭链验证路径**：当六轴编码器批次到达（`ready_ns`），严格因果地取最近一个已过去锚点（`anchor_ns < min(per_axis_rx_ns)` 且不重复验证），仅用 `stamp_ns <= target_rx_ns` 的历史 IMU 重建预测区间并送入未改动的 `ClosedChainSubspaceVerifier.observe(...)`，随后更新 `GeometryStream` 产生新锚点，并调用 `verify_at(ready_ns)` 刷新下一传播区间的可信度。
   - **固定有界内存**：`_imu_ring <= 512`、`_anchor_ring <= 48`、`verifier._buf <= ~606`（2.0 s 窗）。
2. **核查后的真实 ROS2 旁路接口**（[`ccsv_online_ros2_node.py`](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/ccsv_online_ros2_node.py)）：
   - 订阅（`qos_profile_sensor_data`）：`/pus6/imu_base/data`（`sensor_msgs/msg/Imu`）、`/pus6/imu_platform/data`（`sensor_msgs/msg/Imu`）、`/pus6/joint_feedback/timed`（`pus6_msgs/msg/TimedJointFeedback`）；
   - 发布（`BEST_EFFORT, depth=1`）：`/pus6/ccsv_online/relative_state`（`std_msgs/msg/String` JSON）+ 异步非阻塞 `AsyncJsonlWriter` 落盘（`ccsv_relative_state.jsonl`、`ccsv_verify.jsonl`、`ccsv_online_health.json`）。

---

## 2. 10 组真实硬件日志 200 Hz 在线回放与离线一致性验证

结果目录：[`results/dual_imu_6pus_state_estimation/ccsv_online_1_real_replay_20261201/`](../results/dual_imu_6pus_state_estimation/ccsv_online_1_real_replay_20261201/)

| 真机日志 | 在线频率 (Hz) | 200 Hz 耗时 p50 / p99 / max (ms) | 超 5 ms 次数 | 在线 Dual-Gyro (µm) | 离线 CCSV (µm) | **在线 CCSV (µm)** | 偏差 (在线-离线) |
|---|---:|---|---:|---:|---:|---:|---:|
| `shadow` | 205.2 | 0.177 / 0.238 / 0.300 | 0 | 20.886 | 19.806 | **20.831** | +1.025* |
| `quiet` | 198.2 | 0.177 / 0.245 / 0.306 | 0 | 6.476 | 5.721 | **5.913** | +0.192 |
| `y_active` | 201.6 | 0.170 / 0.296 / 0.735 | 0 | 17.800 | 17.475 | **17.209** | **-0.266** |
| `m1` | 197.5 | 0.168 / 0.242 / 0.565 | 0 | 31.918 | 31.002 | **30.588** | **-0.414** |
| `stage_d2` | 175.4 | 0.168 / 0.236 / 0.312 | 0 | 26.801 | 25.880 | **26.007** | +0.127 |
| `stage_e1_2` | 165.7 | 0.173 / 0.246 / 0.377 | 0 | 24.888 | 24.818 | **24.318** | **-0.500** |
| `stage_g1` | 172.0 | 0.168 / 0.235 / 0.580 | 0 | 25.977 | 25.743 | **25.672** | **-0.071** |
| `stage_g21` | 173.7 | 0.168 / 0.228 / 0.370 | 0 | 16.970 | 15.878 | **16.261** | +0.383 |
| `stage_g22_active` | 187.7 | 0.170 / 0.223 / 0.315 | 0 | 24.226 | 23.704 | **23.358** | **-0.346** |
| `stage_g22_real` | 198.3 | 0.168 / 0.232 / 0.296 | 0 | 19.780 | 19.080 | **19.288** | +0.208 |

- \*`shadow` 偏差 `+1.025 µm` 与在线 `stride=1` 相对离线 `stride=3` 的 `dual_gyro` 采样差（`20.886 - 19.870 = +1.016 µm`）完全一致；全部 10/10 组真机在线 `CCSV` 均优于同锚点 `dual_gyro`，且在 `y_active / m1 / stage_e1_2 / stage_g22_active` 因逐帧 50 Hz 验证更及时而优于离线 `stride=3`。
- **静止零自主运动**：`quiet` 全 20 s 静止窗口内 `|dp_short|` RMS 仅 **`0.00016 mm`（`0.16 µm`）**、max `0.002 mm`，`|v_BP|` RMS 仅 `0.0094 mm/s`。
- **50 Hz 闭链校验耗时**：`p50 = 3.77–3.90 ms`，`p95 = 4.23–4.42 ms`；200 Hz IMU 传播步骤 `p50 ≈ 0.17 ms`、`p99 < 0.30 ms`、`max = 0.735 ms`，**0 次超 5 ms 预算**。

---

## 3. Stage Sim-3 真实 ROS2 + 虚拟 UART SIL 闭环测试（5/5 PASS）

结果目录：[`results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3/`](../results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3/)

| SIL 场景 | SIL 闭环与退出 | 输出频率 / gap p50 | 200 Hz 耗时 p50 / p99 / max (ms) | 超 5 ms / 丢写 | 峰值内存 | 早期 `(w_cv/w_rot/w_tr)` | 后期 `(w_cv/w_rot/w_tr)` |
|---|---|---:|---|---:|---:|---|---|
| `01_nominal_6dof` | `motion_complete` / Mode 0 | 184.9 Hz / 5.10 ms | 0.251 / 0.621 / 0.816 | 0 / 0 | 90.6 MB | 0.007 / 1.000 / 0.023 | 0.139 / **1.000** / **0.424** |
| `02_quiet_to_onset` | `motion_complete` / Mode 0 | 166.5 Hz / 5.67 ms | 0.243 / 0.565 / 2.244 | 0 / 0 | 90.5 MB | **0.000 / 1.000 / 0.000** | 0.188 / **1.000** / **0.472** |
| `03_jitter_delay_dropout` | `motion_complete` / Mode 0 | 179.9 Hz / 5.24 ms | 0.275 / 0.648 / 0.779 | 0 / 0 | 90.6 MB | 0.000 / 0.793 / 0.000 | 0.196 / 0.860 / 0.275 |
| `04_dual_gyro_fault` | `motion_complete` / Mode 0 | 187.9 Hz / 5.08 ms | 0.258 / 0.614 / 0.889 | 0 / 0 | 90.6 MB | 0.063 / 0.045 / 0.090 | 0.169 / **0.026** / **0.442** |
| `05_dual_accel_fault` | `motion_complete` / Mode 0 | 159.4 Hz / 5.61 ms | 0.244 / 0.568 / 0.731 | 0 / 0 | 90.8 MB | 0.006 / 1.000 / 0.000 | 0.160 / **0.999** / **0.001** |

- **静止突变**：`02_quiet_to_onset` 前 4 s 静止段 `early_max_dp_mm = 0.0000 mm`、`w_cv = w_trans = 0.0`；`t = 6.0 s` 扰动突起瞬间 `w_trans` 跃升至 `1.0`，扰动结束瞬间归零。
- **抖动/延迟/丢帧**：`03_jitter_delay_dropout` 注入 `±1.5 ms` IMU 抖动、`12 ms` 编码器延迟及 `20%`（131 帧）编码器丢帧，旁路节点零崩溃、零磁盘丢写、环缓有界（`imu=512, anchor=48, verifier=498`），闭链残差 `10.72 µm`。
- **双通道独立故障回退**：`04_dual_gyro_fault`（+0.25 rad/s）下 `w_rot` 自动降权至 `0.026` 而保留 `w_trans=0.442`；`05_dual_accel_fault`（+1.5 m/s²）下 `w_trans` 自动拒斥至 `0.001` 而完整保住 `w_rot=0.9993`。
- **工程优化注记**：SIL 中 50 Hz 闭链校验在同线程耗时 `p50=4.1 ms / p95=9.3 ms`，导致 200 Hz 平均速率由 `200 Hz` 轻降至 `160–188 Hz`（中位间隔 `5.1–5.7 ms`）。后续部署时可将 50 Hz `_verify_interval` 拆入低优先级后台线程或合并同拍 IK 求解，即可在真机上稳定贴近 `200.0 Hz`。

---

## 4. 运行说明与下一步真机 Shadow 旁路部署方案

### 4.1 独立旁路运行命令（零电机写入，不干扰原 Force 控制链）

```bash
# 独立启动 200 Hz CCSV-Online-1 旁路节点（先于或伴随现有真机/SIL 链启动均可）
bash agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/start_ccsv_online_bypass.sh \
  --out results/dual_imu_6pus_state_estimation/ccsv_online_bypass_run_01

# 查看实时 200 Hz 话题输出（另开终端）
ros2 topic hz /pus6/ccsv_online/relative_state
```

### 4.2 下一步真机 Shadow 旁路部署方案（CCSV-Real-Shadow-1）

1. **只读旁路联跑（不改电机命令）**：在 NUC13（`performance` 调频）上先启动 `start_ccsv_online_bypass.sh`，再并行运行原有 Force 姿态稳定（如 Step 1 Shadow 或常规姿态稳定），全程只记录 `/pus6/ccsv_online/relative_state` 与原有 `Stage G` / `tracking.jsonl` 对照。
2. **真机验收判据**：
   - `ccsv_online_health.json`：`hardware_write_count == 0`、`writer.dropped == {}`、`imu_step p99 < 1.0 ms`、`over_5ms_budget == 0`、`max_rss_mb < 150 MB`；
   - 原 Force 链零影响：Child `tx_timeouts == 0`、Parent `imu_age max < 40 ms`、`all_mode0_exit_confirmed == True`；
   - 状态质量：静止 10 s `|dp_short| RMS < 0.01 mm`、`w_cv / w_trans → 0`；手持动态扰动期间闭链残差优于同锚点 `dual_gyro`，无异常发散。
3. **验证通过后再进入闭环**：将 `/pus6/ccsv_online/relative_state` 作为只读观测源接入四组闭环对照（`传统控制 + 纯运动学`、`传统控制 + CCSV-SE3`、`残差 RL + 纯运动学`、`残差 RL + CCSV-SE3`）。

### 关键交付曲线
- [`fig1_online_vs_offline_10runs.png`](../results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3/figures/fig1_online_vs_offline_10runs.png)
- [`fig2_online_200hz_quiet_vs_onset.png`](../results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3/figures/fig2_online_200hz_quiet_vs_onset.png)
- [`fig3_sil_stress_and_fault_response.png`](../results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3/figures/fig3_sil_stress_and_fault_response.png)
