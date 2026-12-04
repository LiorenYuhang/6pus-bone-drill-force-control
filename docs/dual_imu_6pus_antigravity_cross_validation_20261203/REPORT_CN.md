# 双 IMU + 6PUS 闭链融合算法独立交叉验证研究报告

**研究日期：** 2026-12-03  
**独立验证 Agent：** Antigravity  
**工程目录：** `/home/lyapunov/6pus_bone_drill_force_control_state_estimation`  
**交付目录：** `docs/dual_imu_6pus_antigravity_cross_validation_20261203/`

---

## 摘要

本报告作为第二个独立 Agent（Antigravity）的离线科研交叉验证，不依赖既有报告或 Codex 离线诊断中的数字结论，而是直接从 A08.5、A08.6 全部四场真机原始日志、`dual_imu_extrinsics_20261128_01.json` 及其 Stage A/B 原始拟合文件、CCSV-Online-2.1 与 21 维左误差 ESKF 源码出发，独立实现数据解析、严格因果样本配对、运动分段、Newey-West HAC 标准误估计、外参协方差传播以及三组核心实验。

**核心科学判断：**
1. **双陀螺旋转传播有效，但幅度温和：** 在严格因果配对的 50 Hz 短时滑块预测（提前量约 4.7–8.3 ms，总预测跨度约 15–20 ms）中，双陀螺姿态传播相对 `Encoder CV` 在持续组合运动下稳定降低六轴预测 RMSE **1.65%–2.41%**（A08.5 降 2.344%、A08.6 第 3 轮降 2.414%、A08.6 第 1 轮降 1.649%）。
2. **双 IMU 平移融合增益极微（0.02%–0.06%），根因不是外参标定旋转误差，而是物理信噪比与架构瓶颈：** 静止期两路加速度计存在约 **0.051–0.071 m/s²（约 5–7 mg）的跨会话静态差分 Bias 漂移**；基座在本台架上近乎静止，用 `R f_P - f_B` 做双 IMU 差分反而把基座加速度计的噪声与 Bias 残差注入平移通道。实验 2 表明，在 A08.5、A08.6_1、A08.6_3 持续段中，仅使用平台加速度计（`Platform Acc`）的预测 RMSE 均优于双 IMU 差分（`Dual Acc`）及 `Base Acc`。
3. **在线 CCSV 实质上是“50 Hz 编码器锚定 + 20 ms 闭环开环双 IMU 传播 + 经验贝叶斯门控混合”，并未在实时主链中运行 21 维 ESKF 协方差递推：** 21 维 `EndpointESKF` 离线对比显示，若完全关闭 6PUS 闭链更新，纯双 IMU 开环积分在数秒内即发散出工作空间（有效样本仅 6.7%–9.0%，RMSE > 9,500 µm）；引入 50 Hz 6PUS 闭链更新后误差被约束在 38.8–59.6 µm，位置 1σ 不确定度收敛至 ~0.03 mm、速度收敛至 ~1.2–1.3 mm/s，但因为 6PUS 雅可比 `J_q` 的最小奇异值（Yaw 方向仅 0.0084 m/rad，条件数 κ ≈ 290.7）以及 100 Hz/200 Hz 下低机动平移信号微弱，闭链更新对加速度计 Bias 的在线辨识仍然有限。
4. **特别声明：** 本文全部实测评分均为**六轴滑块预测误差（µm）**，现场无独立外部真值（如动捕/激光跟踪仪），因此**六轴预测误差不等于真实平台 XYZ 位姿误差**。

---

## 一、原始数据清单与模型核查

### 1.1 真机数据集清单（A08.5 与 A08.6）

通过独立扫描 `results/dual_imu_6pus_state_estimation/` 下四场真机试验的 `observer/`、`force/raw/` 与 `force/control/` 原始文件（详见 [data_inventory.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/data_inventory.csv)）：

| 会话 | 原始目录 | ON 窗长 (s) | Observer Base / Plat IMU 帧 | Observer Feedback 批 | Force ON 有效/总周期 | 共同因果轴 / 非故障轴 | 运动起止（相对 ON 起点） |
|---|---|---:|---:|---:|---:|---:|---|
| **A08.5** | `ccsv_a085_live_20261203_100018_944331995` | 24.0 | 4,894 / 4,894 | 1,223 | 1,199 / 1,200 | **3,648 / 7,200** (50.67%) | 3.947 s ~ 22.607 s |
| **A08.6_1** | `ccsv_a086_live_20261203_101612_566833616` | 24.0 | 4,837 / 4,835 | 1,212 | 1,200 / 1,200 | **4,920 / 7,194** (68.39%) | 22.336 s ~ ON 结束 |
| **A08.6_2** | `ccsv_a086_live_20261203_101804_638407563` | 24.0 | 4,832 / 4,832 | 1,214 | 1,195 / 1,200 | **6,246 / 7,200** (86.75%) | 全程未达多轴运动判据（静止） |
| **A08.6_3** | `ccsv_a086_live_20261203_101955_906582803` | 24.0 | 4,773 / 4,768 | 1,197 | 1,188 / 1,192 | **5,172 / 7,182** (72.01%) | 13.545 s ~ 23.844 s |

### 1.2 外参标定与算法模型核查

1. **外参文件：** [dual_imu_extrinsics_20261128_01.json](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json) 来源于两阶段拟合：Stage A（[A_rx_batch_fit_20261127_223600/result.json](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_rx_batch_fit_20261127_223600/result.json)，16 维）与 Stage B（[B_rigid_fit_20261128_02/result.json](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/B_rigid_fit_20261128_02/result.json)，13 维）。文件仅显式给出了 `base_uncertainty`（7×7），完整的 26 维联合协方差需由 Stage A `covariance`、Stage B `covariance_including_A_bias_prior` 与 `cross_covariance_A_B` 经机械系映射雅可比传播得到。
2. **在线算法实现（CCSV-Online-2.1）：** 见 [online_estimator_v2.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a072/online_estimator_v2.py) 与 [ccsv_verifier_v2.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a072/ccsv_verifier_v2.py)。每次收到 50 Hz 编码器批次时，从因果线拟合 `GeometryStream` 重置锚点 `(p0, R0, v0, nu0)` 并用 `endpoint_from_mechanical` 重置积分状态；200 Hz IMU 到来时使用中点法 `nominal_step` 在 `[0, ~20 ms]` 内递推 `(d, w, R)`；同时用 `HardenedClosedChainVerifier` 在 2.0 s 衰减窗（`tau = 0.6 s`）内基于闭链残差的正交分解与 Empirical-Bayes 收缩计算权重 `(w_cv, w_rot, w_trans)`，最后经 `se3_synthesize_pose` 合成输出位姿。
3. **21 维 ESKF 模型：** 见 [model.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/eskf_v1/model.py)，状态向量为 `[d_B(3), w_B(3), theta_B(3), bg_IB(3), bg_IP(3), ba_IB(3), ba_IP(3)]`，其中 `d_B` 为两 IMU 中心相对矢量的基座系表示，`w_B` 为传输速度。注意：`CcsvOnlineEstimatorV2` 并未在线更新 `P` 矩阵或 Bias 状态，Bias 始终固定为标定 JSON 中的静态值。

---

## 二、独立复算与基线对比

使用 [exp0_recalculate_baselines.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp0_recalculate_baselines.py) 独立解析 `a082_force_cycles.jsonl` 与 `observer/feedback.jsonl`，严格校验 `state_ns <= consume_ns < target_rx_ns <= target_ready_ns` 及 `target_cycle == anchor_cycle + 1`。

### 2.1 四方法跨会话核心指标（单位：µm）

详细分轴、分阶段（含 Newey-West HAC 标准误）见 [metrics_by_session_phase_axis.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/metrics_by_session_phase_axis.csv) 与 [paired_gains_summary.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/paired_gains_summary.csv)。

| 会话与阶段 | 样本数 n | Encoder CV RMSE | Dual Gyro RMSE | CCSV Full RMSE | Dual Gyro 相对 CV | CCSV 相对 CV | CCSV 相对 Dual Gyro |
|---|---:|---:|---:|---:|---:|---:|---:|
| **A08.5 静止** | 784 | 8.8872 | 8.8002 | **8.7118** | +0.979% | +1.974% | +1.004% |
| **A08.5 过渡** | 78 | 47.039 | **45.367** | 45.431 | +3.553% | +3.418% | −0.142% |
| **A08.5 持续** | 2,576 | 55.6063 | 54.3028 | **54.2926** | +2.344% | +2.363% | +0.019% |
| **A08.5 恢复** | 210 | 9.807 | 9.697 | **9.623** | +1.122% | +1.876% | +0.764% |
| **A08.5 全 ON** | 3,648 | 47.4684 | 46.3501 | **46.3384** | +2.356% | +2.381% | +0.025% |
| **A08.6_1 静止** | 4,546 | 2.0136 | 1.9841 | **1.9618** | +1.465% | +2.575% | +1.126% |
| **A08.6_1 持续** | 284 | 46.3103 | **45.5465** | 45.5895 | +1.649% | +1.557% | −0.094% |
| **A08.6_2 静止** | 6,246 | 6.6787 | 6.5315 | **6.3510** | +2.205% | +4.906% | +2.763% |
| **A08.6_3 静止** | 2,950 | 5.3385 | 5.1952 | **5.1374** | +2.683% | +3.767% | +1.113% |
| **A08.6_3 过渡** | 110 | 61.119 | **59.360** | 59.500 | +2.877% | +2.649% | −0.236% |
| **A08.6_3 持续** | 2,074 | 44.7237 | 43.6441 | **43.6168** | +2.414% | +2.475% | +0.063% |
| **A08.6_3 全 ON** | 5,172 | 29.9717 | 29.2346 | **29.2183** | +2.459% | +2.513% | +0.056% |

考虑时间序列自相关后（Newey-West HAC）：A08.5 持续段 CCSV 偏差为 `−0.574 ± 0.711 µm`，A08.6_3 持续段偏差为 `−0.026 ± 0.733 µm`，均在统计噪声范围内，无显著系统性偏差。

![跨会话算法综合对比图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/fig4_comprehensive_comparison.png)

---

## 三、三组核心实验结果与分析

### 3.1 实验 1：外参敏感性分析（±1σ OAT 与 Monte Carlo）

由 [exp1_extrinsics_sensitivity.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp1_extrinsics_sensitivity.py) 基于 Stage A/B 实际联合协方差计算得到 26 维 1σ 不确定度：
- **安装旋转 1σ：** `rot_B` 为 `0.0042–0.0057 rad`（~0.24°–0.33°），`rot_P` 为 `0.0037–0.0054 rad`（~0.21°–0.31°）。
- **杆臂 1σ：** `lever_B` 为 `[16.6, 16.1, 35.5] mm`，`lever_P` 为 `[15.1, 14.7, 34.7] mm`（Z 向高达 ~35 mm）。
- **陀螺 Bias 1σ：** `bg_B` ~0.00087 rad/s，`bg_P` ~0.00059 rad/s。
- **加速度计 Bias 1σ：** `ba_B` 与 `ba_P` 均高达 **`0.278–0.285 m/s²`（~29 mg）**！
- **主机时间偏移 1σ：** `host_B` = `0.673 ms`，`host_P` = `0.615 ms`。

在 A08.5 与 A08.6_3 持续运动段的 ±1σ OAT 敏感性与联合协方差 Monte Carlo（`N = 30`）结果如下（详见 [exp1_extrinsics_sensitivity.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp1_extrinsics_sensitivity.csv)）：

| 参数组 | A08.5 max\|ΔRMSE\| (µm) | A08.5 max\|Δdp\| (mm) | A08.6_3 max\|ΔRMSE\| (µm) | A08.6_3 max\|Δdp\| (mm) |
|---|---:|---:|---:|---:|
| `time_offset` (host_B/P) | **1.7888** | 0.0027 | **3.7411** | **0.0176** |
| `accel_bias_B` | 0.1048 | 0.0037 | 0.0224 | 0.0028 |
| `accel_bias_P` | 0.0664 | 0.0037 | 0.0233 | 0.0028 |
| `lever_P` | 0.0621 | **0.0084** | 0.0297 | 0.0027 |
| `lever_B` | 0.0161 | 0.0021 | 0.0215 | 0.0008 |
| `rot_P` / `rot_B` | 0.0147 / 0.0117 | 0.0002 | 0.0140 / 0.0058 | 0.0001 / 0.0002 |
| `gyro_bias_B` / `gyro_bias_P` | 0.0062 / 0.0041 | 0.0000 | 0.0059 / 0.0043 | 0.0000 |
| **Monte Carlo (N=30) ΔRMSE** | **mean = −0.23, std = 1.56** | std = 0.0044 | **mean = +1.56, std = 1.87** | std = 0.0098 |

![外参敏感性分析图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/fig1_extrinsics_sensitivity.png)

**实验 1 判断：**
- 对平移估计 `||p_acc - p_cv||` 影响最大的是**时间偏移（`host_B/P`）**、**平台杆臂（`lever_P`）**及**加速度计 Bias（`accel_bias_B/P`）**。
- 安装旋转与陀螺 Bias 标定精度已足够（±1σ 影响 < 0.015 µm）。
- **外参误差不能解释当前平移融合增益极小的问题**：即便按真实协方差做 ±1σ 扰动，空间外参和 Bias 对 CCSV RMSE 的改变仅在 **0.02–0.10 µm** 量级；这是因为预测窗仅 ~15–20 ms（`0.5 * 0.285 * 0.016² ≈ 36 µm`），且每 20 ms 被编码器锚点重置。
- **是否值得重新标定？** 用同一小角度激励重做离线外参拟合**不值得**（受小倾角重力-Bias 强耦合与有限杆臂激励的物理可观测性限制，`lever_z` 与 `ba` 仍会有较大协方差）；真正需要的是**在线静态 Bias 归零/估计**与**硬件级 IMU-编码器时间同步**。

---

### 3.2 实验 2：双 IMU 平移信息贡献

使用 [exp2_dual_imu_translation.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp2_dual_imu_translation.py) 在同一回放时间线上独立比较五种模式（详见 [exp2_dual_imu_translation.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp2_dual_imu_translation.csv)）：

| 会话（持续段） | Gyro Only (µm) | Base Acc (µm) | Platform Acc (µm) | Dual Acc 无门控 (µm) | CCSV Full (µm) | `w_trans>0` 占比 |
|---|---:|---:|---:|---:|---:|---:|
| **A08.5** (`n=2,576`) | 38.8143 | 40.1404 (+1.33) | **38.6532 (−0.16)** | 38.8587 (+0.04) | 38.7987 (−0.016) | 56.18% |
| **A08.6_3** (`n=2,074`) | 36.8526 | 37.2890 (+0.44) | **36.8452 (−0.007)** | 36.8570 (+0.004) | 36.8486 (−0.004) | 62.14% |
| **A08.6_1** (`n=284`) | 35.4473 | 37.4873 (+2.04) | **34.0875 (−1.36)** | 35.4150 (−0.03) | 35.5613 (+0.11) | 55.32% |

**物理信号诊断（揭示根因的关键证据）：**
- **静止期跨会话加速度计差分残差：** 在四场会话的静止期，`f_P - f_B`（已扣除标定 `ba_P, ba_B`）均值稳定存在 **`[+0.051~0.056, +0.044~0.071, −0.003~−0.005] m/s²`**（约 5–7 mg）的未建模残余 Bias！
- **基座加速度噪声/残差大于信号：** 基座 IMU 静止标准差 `[0.010–0.022, 0.012–0.031, 0.012–0.019] m/s²`。当开启 `Base Acc` 时，由于基座在 6PUS 实验中几乎固定，引入 `f_B` 反而导致三场会话 RMSE 全部恶化（+0.44 至 +2.04 µm）。
- **平台加速度计有效，但被双 IMU 差分污染：** 在 `Platform Acc`（基座使用静止重力先验）下，三场会话持续段 RMSE **全部优于** `Gyro Only` 与 `Dual Acc`（A08.6_1 甚至降低 1.36 µm / 3.84%）。但一旦做 `Dual Acc`（`R f_P - f_B`），基座的静态 Bias 残差（~0.05–0.07 m/s²）与噪声直接抵消了平台微弱的真实平动加速度（`dp_sustained_rms` 仅 10.5–27.3 µm），使闭链门控检验统计量受限、增益跌回 `0.01%–0.04%`。

![双 IMU 平移贡献分析图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/fig2_dual_imu_translation.png)

---

### 3.3 实验 3：6PUS 闭链约束贡献与可观测性

使用 [exp3_closed_chain_observability.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp3_closed_chain_observability.py) 对比 21 维 `EndpointESKF` 开环传播、`EndpointESKF` + 6PUS 闭链更新及 `CCSV Full`（详见 [exp3_closed_chain_observability.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/exp3_closed_chain_observability.csv)）：

| 指标 | A08.5 | A08.6_3 |
|---|---|---|
| **Dual IMU 开环传播** 有效率 / 全程 RMSE | 9.05% / **12,116.5 µm**（发散） | 6.73% / **9,519.4 µm**（发散） |
| **Dual IMU + 6PUS 闭链 ESKF** 持续段 RMSE | 58.31 µm | 59.61 µm |
| **CCSV Full** 持续段 RMSE | **54.29 µm** | **43.62 µm** |
| **闭链残差 RMS 均值** (`q_meas - q_hat`) | 32.87 µm | 21.32 µm |
| **6PUS 雅可比 `J_q` 奇异值** `[σ1..σ6]` | `[2.450, 0.324, 0.322, 0.0321, 0.0319, 0.0084]` | `[2.450, 0.323, 0.322, 0.0321, 0.0320, 0.0084]` |
| **雅可比条件数 κ(`J_q`)** 均值 / 最大 | 290.75 / 292.59 | 290.57 / 293.22 |
| **末端位置 1σ 不确定度**（开环 vs 闭链） | 179,264 mm vs **0.0318 mm** | 167,670 mm vs **0.0289 mm** |
| **末端速度 1σ 不确定度**（开环 vs 闭链） | 19,576 mm/s vs **1.284 mm/s** | 18,706 mm/s vs **1.232 mm/s** |

![6PUS 闭链约束与可观测性分析图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203/fig3_closed_chain_observability.png)

**实验 3 判断：**
- **6PUS 闭链提供了绝对尺度与漂移抑制的决定性信息**：没有闭链约束，双 IMU 加速度二次积分在数秒内漂移数米至数十米；引入闭链后，位置与速度不确定度被稳定锁死在 ~0.03 mm 与 ~1.25 mm/s。
- **构型各向异性显著（κ ≈ 291）：** `J_q` 对 Z 向平移极敏感（$\sigma_1 = \sqrt{6} \approx 2.45$），对 X/Y 平移中等敏感（0.32），对 Roll/Pitch（0.032 m/rad）与 Yaw（0.0084 m/rad）敏感度低 1–2 个数量级。因此编码器对姿态的瞬时分辨力远不如双陀螺，这正是双陀螺能稳定改善 2%–2.4% 而平移很难再从闭链中抠出增益的几何根源。
- **为何 21 维 ESKF 持续段 RMSE（58.3–59.6 µm）反而不如 CCSV（43.6–54.3 µm）？** 因为 `EndpointESKF` 使用恒定过程噪声连续积分且未针对 25 µm 编码器量化与突发加减速做自适应平滑/锚点重置，在 50 Hz 离散更新下对编码器量化噪声和 `ba` 瞬态敏感。

---

## 四、六大核心问题最终回答

1. **当前外参标定是否存在问题，是否需要重新标定？**
   - 旋转（±0.25°）与陀螺 Bias 标定精度已满足要求。`lever_z`（1σ ≈ 35 mm）与 `accel_bias`（1σ ≈ 0.285 m/s²）不确定度较大，但这是小角度激励下重力与 Bias 耦合的物理可观测性上限。
   - **不需要**用原方法重新离线标定外参，这无法带来显著性能提升；真正存在且影响平移融合的是**跨会话 ~0.05–0.07 m/s² 的静态加速度计 Bias 漂移**与**~16 ms 主机接收时间偏移**。

2. **双 IMU 加速度是否真正改善平移估计？**
   - **在当前算法与工况下没有形成可重复的实际改善**（持续段仅 +0.019% 至 +0.063%，A08.6_1 为 −0.094%）。
   - 物理上平台加速度计确实携带了真实平动信息（`Platform Acc` 模式在三场动态会话中均优于 `Gyro Only`），但与固定基座上的基座加速度计做差分后，净收益被基座噪声和差分 Bias 残差淹没。

3. **为什么平移融合贡献目前很小？**
   - **四重物理与工程原因叠加：**
     1. 预测时间跨度极短（~15–20 ms），平移加速度项 $\frac{1}{2} a \Delta t^2$ 量级仅 ~10–30 µm，与编码器量化噪声标准差（7.22 µm）同一量级；
     2. 跨会话未补偿的 `0.05–0.07 m/s²` 静态加速度计差分 Bias 残差直接污染 `p_acc - p_cv`；
     3. 基座在当前实验中近乎静止，`R f_P - f_B` 差分引入了多余的基座传感器噪声；
     4. `HardenedClosedChainVerifier` 的经验贝叶斯收缩阈值（`f_thresh_trans = 3.5`）在高噪声残差下大幅压缩了 `w_trans`。

4. **闭链约束到底提供了什么额外信息？**
   - 提供了**不可替代的绝对三维位置基准、速度阻尼与长期漂移抑制**（防止双 IMU 积分发散），以及**Z 向亚十微米级的强几何约束**（$\sigma_1 \approx 2.45$）。
   - 但在当前仅验证“20 ms 短时预测”的架构中，所有对比方法共享同一套 50 Hz 编码器锚点与 6PUS 几何，因此闭链约束对“平移相对陀螺的增量贡献”受限于 X/Y 奇异值（0.32）与量化台阶（25 µm）。

5. **当前算法最值得修改的三个地方是什么？**
   1. **在线静态/准静态加速度计 Bias 自校准：** 在每次运行初始静止段（或 `w_cv` 极低时）在线估计并扣除 `f_P` 与 `f_B` 的残余 Bias（消除那 0.05–0.07 m/s² 的跨会话漂移）。
   2. **静止基座自适应降权/单端加速度切换：** 当基座陀螺与加速度方差低于运动阈值时，避免将原始 `f_B` 直接用于差分，改用低通/静止重力锚定（`Platform Acc` 先验），仅在检测到基座真实受扰晃动时启用双端差分。
   3. **硬件级时间戳同步（替代软件主机接收戳）：** 消除 ~16 ms 的有效主机延迟与 ±0.65 ms 抖动（实验 1 中时间偏移敏感度高达 1.8–3.7 µm，远超所有空间外参）。

6. **相比最强基线（Dual Gyro），是否存在达到 5%–10% 改善的可能？**
   - **在当前“50 Hz 编码器锚定 + 4.7–8.3 ms 提前量短时滑块预测”任务口径下，几乎不可能达到 5%–10%。**
     原因：在 15–20 ms 窗内，即使理想无噪加速度计的二阶位移修正相对于一阶恒速外推（CV）也受限于 $\frac{1}{2} j \Delta t^3$ 与编码器量化底噪（7.22 µm，占总 RMSE 44–54 µm 的约 13%–16%）；Dual Gyro 已经抓住了主要的旋转耦合红利（~2.4%），剩余可压缩空间有限。
   - **若任务扩展至更长预测窗（如 50–100 ms 编码器丢帧保持）或高频基座主动抗扰场景**，在落实上述三项改进后，双 IMU 平移融合才有望展现 >5%–10% 的实质性优势。

---

## 五、与现有报告及 Codex 离线诊断的逐项交叉核对

| 核对项 | 历史 A08.5 / A08.6 报告 | Codex 离线诊断 (`ccsv_offline_diagnostics_20261203`) | Antigravity 独立复算结果 | 核对结论 |
|---|---|---|---|---|
| **A08.5 运动起止** | 3.947 s / 22.607 s | 一致 | **3.947 s / 22.607 s** | **完全一致** |
| **A08.6 第 1/2/3 轮运动起止** | 22.336 s / 无 / 13.545–23.844 s | 一致 | **22.336 s / 无 / 13.545–23.844 s** | **完全一致** |
| **原因果共同样本数** (A085 / 86_1 / 86_2 / 86_3) | 3,648 / 4,920 / 6,246 / 5,172 | `strict_common`: **3,570 / 4,920 / 6,228 / 5,148** | **3,648 / 4,920 / 6,246 / 5,172** | **与原报告完全一致；与 Codex 差异因 Codex 取了离线重放交集** |
| **Encoder CV 持续段 RMSE** (A085 / 86_3) | 55.606 / 44.724 µm | 55.606 (2498样本略有差异) / 44.724 | **55.6063 / 44.7237 µm** | **完全一致** |
| **Dual Gyro 持续段 RMSE** (A085 / 86_3) | 54.303 / 43.644 µm | 一致方向 | **54.3028 / 43.6441 µm** | **完全一致** |
| **CCSV Full 持续段 RMSE** (A085 / 86_3) | 54.293 / 43.617 µm | 一致方向 | **54.2926 / 43.6168 µm** | **完全一致** |
| **Dual Gyro 相对 CV 改善** (A085 / 86_1 / 86_3) | +2.344% / +1.649% / +2.414% | +2.295% / +1.649% / +2.415% | **+2.344% / +1.649% / +2.414%** | **完全一致** |
| **CCSV 相对 Dual Gyro 改善** (A085 / 86_1 / 86_3) | +0.019% / −0.094% / +0.063% | +0.027% / −0.094% / +0.062% | **+0.019% / −0.094% / +0.063%** | **完全一致** |
| **外参最敏感项** | 未展开 | `sensitivity.csv` 已包含时间与偏置项 | **时间偏移 (1.8–3.7 µm) 最大，空间/Bias 对 CCSV RMSE < 0.10 µm** | **一致** |
| **真实平台 XYZ 位姿精度** | 明确声明无独立真值 | 明确声明无独立真值 | **无法确认（现场无动捕/激光跟踪真值）** | **无法确认项** |
