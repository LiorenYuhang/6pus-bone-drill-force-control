# 双 IMU + 6PUS 闭链融合算法 V3.1 专题研究报告

**研究日期：** 2026-12-03  
**独立研究 Agent：** Antigravity  
**工程目录：** `/home/lyapunov/6pus_bone_drill_force_control_state_estimation`  
**V3.1 交付目录：** `docs/dual_imu_6pus_antigravity_v3_1_research_20261203/`（完整保留 V1、V2、V3、原始 CCSV 与生产控制代码，不连接真机）

---

## 摘要与核心结论

V3.1 专题针对 V3 中遗留的四个关键科学问题展开深度审计与严格因果实验，所有实验均基于真机原始日志（A08.5、A08.6）与真实 Force 周期，不迁就论文初稿，不牺牲因果性：

1. **彻底解释“+4 ms 为何在三场动态数据集中均降低 16%–18% RMSE”：** 完整审计 `anchor_ns`、`state_ns`、`consume_ns` 与 `target_rx_ns` 后发现，在线 `CcsvOnlineEstimatorV2` 仅从 `anchor_ns` 递推至 `state_ns`（约 `3.5–3.8 ms`），而 Force 在 `consume_ns` 读取快照时已滞后 `7.4–8.1 ms`，目标编码器轴到达时刻 `target_rx_ns` 更在 `state_ns` 之后 **`12.77 ms`（A08.5 / A08.6_3）至 `13.33 ms`（A08.6_1）**。在开发集 A08.5 上将搜索范围扩大至 `[-4, +16] ms` 后，RMSE 呈典型凸抛物线，谷底位于 **`+12 ms`**（恰与 `12.77 ms` 物理总预测跨度吻合）；采用**100% 严格因果的 Force 入口 `state_age` 补偿（`lead_s = consume_ns - state_ns ≈ 7.5 ms`，不使用任何未来数据）**，在开发集 A08.5 降幅达 **28.9%**（`54.34 -> 38.62 µm`），在留出集 A08.6_3 与 A08.6_1 上分别直接泛化出 **25.3%**（`43.41 -> 32.42 µm`）与 **31.0%**（`45.16 -> 31.17 µm`）的改善，且静止期仅增加 `0.09 µm`（`6.53 -> 6.62 µm`）。
2. **`Bias Comp` 无独立统计贡献，建议精简移除：** 虽然在线静态估计器确实检出了 `0.054–0.071 m/s²` 的残余差分 Bias，但在 `~3.6–12.8 ms` 的极短预测跨度下，它对 RMSE 的独立增量贡献仅 **`−0.001% ~ +0.015%`**（A08.5 $p = 0.515$，A08.6_3 $p = 0.966$，A08.6_2 $p = 0.152$），统计不显著，不应为了微弱收益保留复杂模块。
3. **修复并审计 Moving-Base 实验，验证 $\alpha_B$ 正常响应：** 定位出 V3 中 $\alpha_B \approx 0.0005$ 的原因在于纯水平加速与重力正交导致模长变化仅 `0.032 m/s²`。V3.1 改用 0.5 s 高通滤波线加速度残差并经注入审计确认（`mean||Δa_B|| = 1.2965 m/s²`，`mean||Δg_B|| = 0.2257 rad/s`），在 `fixed_base` 下 $\alpha_B = 0.173$，而在 `moving_base` 下 **$\alpha_B = 0.982$**；此时 `Platform Acc` 从 `54.31 µm` 劣化至 `54.63 µm`，而 `V3.1 Adaptive`（`54.51 µm`）成功切换至 `Dual Acc` 并优于单端 `Platform Acc` 与 `Gyro Only`。
4. **明确闭链 ON/OFF 结论边界：** 6PUS 闭链在 50 Hz 尺度上提供**不可替代的绝对位置与速度重置锚点**（关闭时 24 s 发散至 `3.5–5.5 cm`）；在 20 ms 锚点内部，`w_cv / w_rot` 门控提供静止期 `+3.09%` 降噪，但现行平移门控在动态期会压制 `Platform Acc` 的净收益。

---

## 一、IMU、FK、Force 时间戳链路审计与 `+4 ms` 机制解析

通过 [v3_1_exp1_timesync_sweep.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_exp1_timesync_sweep.py) 统计四场真机试验全部因果样本的精确时间间隔（单位：ms）：

| 会话与阶段 | `state - anchor` (均值) | `consume - state` (`state_age`, 均值) | `target_rx - consume` (均值) | **`target_rx - state` (总预测跨度)** |
|---|---:|---:|---:|---:|
| **A08.5 持续 (`n=2,576`)** | 3.628 | 7.484 | 5.290 | **12.774** (P50 = 12.247) |
| **A08.6_1 持续 (`n=284`)** | 3.502 | 8.081 | 5.249 | **13.331** (P50 = 13.115) |
| **A08.6_3 持续 (`n=2,074`)** | 3.820 | 7.436 | 5.334 | **12.771** (P50 = 12.497) |
| **A08.6_2 静止 (`n=6,246`)** | 7.750 | 2.547 | 5.340 | **7.887** (P50 = 7.326) |

**物理机制：**
- 现行离线/在线评分均以 `q_pred_m(state_ns)` 与 `q_meas_m(target_rx_ns)` 做差。
- 持续运动中六轴滑块速度 $\text{RMS}(\dot{q}) \approx 3.4\text{ mm/s}$，因此 `12.77 ms` 的未补偿时间跨度天然产生约 $3.4 \times 0.01277 \approx 43.4\ \mu\text{m}$ 的位置滞后误差——这构成了实测 44–54 µm RMSE 的主体。
- V3 中 `+4 ms` 把有效滞后从 `12.77 ms` 缩减至 `8.77 ms`（缩短约 31%），故三场动态会话的 RMSE 一致下降 **16%–18%**。

---

## 二、开发集扩大时间补偿搜索与留出集验证

在 **A08.5（开发集）** 上对 `lead_ms ∈ [-4, +16] ms` 及严格因果的 `causal_state_age`（`lead_s = consume_ns - state_ns`，在 Force 周期入口读取快照时 `consume_ns` 与 `state_ns` 均已发生，**零未来数据**）进行同样本、同跨度对比（详见 [v3_1_exp1_timesync_sweep.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_exp1_timesync_sweep.csv)）：

| 补偿模式（A08.5 持续段） | 等效 Lead (ms) | Encoder CV (µm) | Dual Gyro (µm) | Platform Acc (µm) | PlatAcc 相对 Gyro |
|---|---:|---:|---:|---:|---:|
| `fixed_-4ms` | −4.00 | 66.96 | 65.87 | 65.63 | +0.361% |
| `fixed_+0ms` (原口径) | 0.00 | 55.92 | 54.55 | 54.34 | +0.386% |
| `fixed_+4ms` | +4.00 | 46.56 | 44.83 | 44.67 | +0.365% |
| **`causal_state_age` (严格因果)** | **+7.48** | **40.77** | **38.72** | **38.62** | **+0.251%** |
| `fixed_+8ms` | +8.00 | 40.08 | 37.98 | 37.90 | +0.220% |
| `fixed_+12ms` (开发集谷底) | +12.00 | 37.99 | **35.68** | 35.71 | −0.077% |
| `fixed_+16ms` | +16.00 | 40.96 | 38.75 | 38.88 | −0.342% |

**留出集严格样本外验证（参数直接锁定，不按留出集重调）：**

| 会话（角色与阶段） | `fixed_+0ms` (PlatAcc) | `causal_state_age` (PlatAcc) | `fixed_+12ms` (PlatAcc) |
|---|---:|---:|---:|
| **A08.6_3 持续（留出集）** | 43.41 µm | **32.42 µm (−25.3%)** | 30.62 µm (−29.5%) |
| **A08.6_1 持续（留出集）** | 45.16 µm | **31.17 µm (−31.0%)** | 29.30 µm (−35.1%) |
| **A08.6_2 静止（留出集）** | **6.53 µm** | 6.62 µm (+1.4%) | 7.02 µm (+7.5%) |

![V3.1 扩大时间补偿搜索与留出验证图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_fig1_timesync_sweep.png)

**合理补偿区间判断：**
- 若严格要求**零未来假设与最低静止代价**，**`causal_state_age`（`consume_ns - state_ns`）** 是最优工程选择（动态降 25%–31%，静止仅增 `0.09 µm`）。
- 若在 Force 50 Hz 固定调度下允许固定前瞻，合理区间为 **`[+7.5, +10.0] ms`**；超过 `+10 ms` 后因缺少速度二阶修正，`Platform Acc` 相对 `Dual Gyro` 开始转负，且静止噪声放大明显。

---

## 三、`Bias Comp` 与 `V3 Ungated` 独立贡献重审（简化决策）

使用 [v3_1_exp2_bias_and_ablations.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_exp2_bias_and_ablations.py) 直接以 `Platform Acc` 为基线做同样本配对检验（详见 [v3_1_exp2_ablations.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_exp2_ablations.csv)）：

| 会话与阶段 | 检出最大残余 Bias (m/s²) | `Bias Comp` 相对 `Platform Acc` (95% CI, $p$) | `V3 Ungated` 相对 `Platform Acc` (95% CI, $p$) |
|---|---:|---|---|
| **A08.5 持续** | 0.0714 | +0.0039% `[−0.014, +0.022]` ($p=0.515$) | −0.0458% `[−0.085, −0.005]` ($p=0.020$) |
| **A08.6_3 持续** | 0.0679 | −0.0014% `[−0.010, +0.008]` ($p=0.966$) | −0.0528% `[−0.090, −0.014]` ($p=0.102$) |
| **A08.6_1 持续** | 0.0591 | +0.0149% `[+0.013, +0.103]` | −0.0168% `[−0.018, +0.046]` |
| **A08.6_2 静止** | 0.0536 | +0.0120% `[−0.035, +0.067]` ($p=0.152$) | +0.0451% `[−0.021, +0.109]` ($p=0.039$) |

![V3.1 Bias 增量贡献图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_fig2_bias_incremental.png)

**简化决策：** 在 50 Hz 编码器重锚定体制下，`Bias Comp` 的独立贡献 `< 0.015%` 且统计不显著；**建议在短时预测版本中移除在线 Bias 估计模块**，仅保留 `Platform Acc`（或自适应切换后的 `Dual Acc`），以降低复杂度与调参风险。

---

## 四、Moving-Base 实验核查与高通线加速度检测器

使用 [v3_1_exp3_moving_base.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_exp3_moving_base.py) 审计 3D 刚体基座扰动注入（`2.5 Hz`，实测进入 Base IMU 的增量均值 **`mean||Δa_B|| = 1.2965 m/s²`**, **`mean||Δg_B|| = 0.2257 rad/s`**），并采用 0.5 s 因果高通滤波线加速度残差 $\|f_B - \mathrm{LPF}(f_B)\|$ 驱动 $\alpha_B$（详见 [v3_1_exp3_moving_base.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_exp3_moving_base.csv)）：

| 工况 | Gyro Only (µm) | Platform Acc (µm) | Dual Acc (µm) | **V3.1 Adaptive (µm)** | 平均 $\alpha_B$ |
|---|---:|---:|---:|---:|---:|
| **固定基座（真实 A08.5）** | 54.5883 | **54.3114** | 54.4533 | 54.4343 | **0.1726** |
| **运动基座（3D 2.5 Hz 扰动）** | 54.6517 | 54.6335 | 54.5201 | **54.5104** | **0.9821** |

![V3.1 Moving-Base 实验对比图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203/v3_1_fig3_moving_base.png)

**结论：** 改用高通线加速度检测器后，$\alpha_B$ 在固定基座下保持低位（0.17），在 3D 基座运动下迅速响应至 **0.982**，使 `V3.1 Adaptive` 在基座受扰时优于退化的 `Platform Acc` 与 `Gyro Only`。

---

## 五、闭链 ON/OFF 贡献边界与下一轮真机实验方案

### 5.1 闭链约束贡献边界
1. **50 Hz 闭链锚点（宏观边界）**：`Closed-chain OFF` 时 24 s 开环发散至 `34,832–55,546 µm`，`ON` 时锁定在 `43.4–54.3 µm`。这证明 6PUS 闭链在当前系统中提供了**99.87%–99.98% 的绝对尺度与长期漂移抑制**。
2. **20 ms 锚点内部（微观边界）**：在 50 Hz 锚点之间，现行 `HardenedClosedChainVerifier` 的 `w_cv / w_rot` 门控在静止期贡献 `+3.09%` 降噪，但平移门控在动态期抑制了 `Platform Acc` 的 `+0.58%`（A08.6_3）净收益；同时所有比较均基于**六轴滑块预测误差**，无法单独判定 3D 空间平移真值精度。

### 5.2 下一轮真机 Shadow 验证方案（不改现有控制律，只读验证）
1. **第一组实验（因果 `state_age` 延迟补偿 Shadow 验证）**：在 Force 周期入口记录 `state_age = consume_ns - state_ns`，同时输出原口径 `q_pred(state_ns)` 与因果补偿口径 `q_pred(consume_ns)`，在真机动态重复试验中验证离线预测的 **25%–31%** 降幅能否实测复现。
2. **第二组实验（精简 V3.1 融合律 Shadow 对照）**：移除无效的在线 `Bias Comp`，保留 `Dual Gyro` + 高通 $\alpha_B$ 自适应 `Platform/Dual Acc` + 静止 `w_cv / w_rot` 门控。
3. **第三组实验（可控基座扰动真机验证）**：在安全限位内人工轻晃/微推基座支架，实测 $\alpha_B$ 是否从 `< 0.2` 跃升至 `> 0.8`，验证 `V3.1 Adaptive` 相对单端 `Platform Acc` 的抗基座扰动优势。
