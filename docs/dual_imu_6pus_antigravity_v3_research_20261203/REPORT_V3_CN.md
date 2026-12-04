# 双 IMU + 6PUS 闭链融合算法 V3 改进研究报告

**研究日期：** 2026-12-03  
**独立研究 Agent：** Antigravity  
**工程目录：** `/home/lyapunov/6pus_bone_drill_force_control_state_estimation`  
**V3 交付目录：** `docs/dual_imu_6pus_antigravity_v3_research_20261203/`（完整保留 V1、V2、原始 CCSV 与生产控制代码，不连接真机）

---

## 摘要

基于 V2 交叉验证揭示的物理瓶颈（固定基座上 `Dual Acc` 差分被基座噪声与 ~5–7 mg 跨会话静态 Bias 残差污染、主机时间偏移敏感度高达 2–9 µm、横向 X/Y 闭链分辨力较弱），本阶段设计并实现了 **V3 自适应双 IMU + 6PUS 闭链状态估计算法（`V3AdaptiveEstimator`）**，并在 A08.5、A08.6 全部四场真机数据上统一采用**真实在线 `state_ns`、相同目标批次与严格因果评分**完成消融验证与留出集测试。

**V3 核心结论：**
1. **在保持双陀螺旋转传播的基础上，`Platform Acc + 在线静态 Bias 归零 + 旋转不变基座运动门控` 在样本外真机测试中实现统计显著的动态改善：** 在留出集 **A08.6_3** 持续运动段中，`v3_full_ungated` 将预测 RMSE 从 `Dual Gyro` 的 `43.6441 µm` 降至 **`43.4131 µm`**（改善 **`+0.529%`**，1s 区块 95% CI **`[+0.274%, +0.781%]`**，Wilcoxon $p = 0.01855$）；在留出集 **A08.6_1** 持续段降至 **`45.1565 µm`**（改善 **`+0.856%`**，95% CI **`[+0.067%, +0.873%]`**）；在开发集 **A08.5** 上为 `54.3363 µm`（`−0.062%`，95% CI `[−0.429%, +0.349%]`，与 Dual Gyro 统计无差异）。
2. **闭链更新 ON/OFF 消融定量证明 6PUS 约束的决定性贡献：** 关闭 50 Hz 闭链锚点与更新（`closed_chain_off`）时，纯双 IMU 开环积分在所有会话中均迅速发散（RMSE 达 **34,832–55,546 µm**）；开启闭链更新后误差被锁定在 **43.4–54.3 µm**，贡献了 **99.87%–99.98%** 的绝对尺度与漂移抑制能力。
3. **留出集时间同步验证区分了“传感器内部时偏”与“系统预测提前量”：** 因果 P–B 源时间戳插值对齐（`lead_ms = 0`）本身仅带来微弱变化（~0.02 µm）；而在 A08.5 上验证并固定于 A08.6_1/3 样本外测试的因果前瞻补偿（`lead_ms = +4 ms`）使动态 RMSE 下降 **15.8%–17.8%**，但这是补偿 Force–Shadow 之间 ~8 ms `state_age` 导致的预测跨度缩短，静止期则会略微放大编码器速度噪声（`+0.16 µm`）。
4. **下一轮真机 Shadow 验证建议：** 建议将 **(a) 旋转不变基座门控的 `Platform Acc` 切换** 与 **(b) 初段静止在线加速度计 Bias 归零** 合入下一版 Shadow 候选；同时保留 `w_cv / w_rot` 静止门控以维持静止期 `+3.09%` 降噪收益，但动态期应放宽或解耦对 `Platform Acc` 平移项的过度收缩门控。

---

## 一、V3 算法设计与数学推导

完整实现见 [v3_estimator.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_estimator.py)。在保留 21 维状态与中点法双陀螺传播的基础上，V3 引入三个严格因果模块：

### 1.1 在线因果加速度计 Bias 归零
在静止/低动态窗口（双陀螺模长 $\|\omega_B\|, \|\omega_P\| < 0.035\text{ rad/s}$），利用指数滑动平均（$\alpha = 0.015$）因果估计基座系静止重力参考 $\hat{g}_B$ 以及两路加速度计之间的残余差分漂移 $\Delta \hat{b}_{a,P}$（限幅 $\pm 0.15\text{ m/s}^2$）：
$$\hat{g}_B \leftarrow (1-\alpha)\hat{g}_B + \alpha f_B, \quad \Delta \hat{b}_{a,P} \leftarrow \mathrm{clip}\Big((1-\alpha)\Delta \hat{b}_{a,P} + \alpha C_{P,IP}^T \hat{R}_{BP}^T(\hat{R}_{BP} f_P - f_B),\, -0.15,\, 0.15\Big)$$

### 1.2 旋转不变的基座运动自适应门控（$\alpha_B \in [0, 1]$）
为避免仅因基座存在 2°–4° 倾角变化（引起 $g\sin\theta \approx 0.5\text{ m/s}^2$ 的投影变化）或低幅角振动而误触发含噪的 `Base Acc`，V3 采用**对基座姿态旋转不变的比力模长残差**构造 200 ms 滑动窗检测量：
$$d_{f,\text{norm}}(t) = \big|\|f_B(t)\| - \|\hat{g}_B\|\big|, \quad \alpha_B = \mathrm{clip}\left(\frac{\mathrm{RMS}(d_{f,\text{norm}}) - 0.35}{0.80 - 0.35},\, 0,\, 1\right)$$
有效基座比力合成为：
$$f_{B,\text{eff}} = \alpha_B f_B + (1 - \alpha_B)\hat{g}_B$$
- **基座静止/微倾工况（$\alpha_B \to 0$）**：自动退化为 `Platform Acc`（$\dot{w}_B = R_{BP} f_P - \hat{g}_B - \hat{\omega}_B w_B$），屏蔽基座加速度计噪声与跨会话 Bias 残差。
- **基座显著平动受扰工况（$\alpha_B \to 1$）**：自动切回 `Dual Acc`（$R_{BP} f_P - f_B$），抵消基座平动加速度。

### 1.3 因果时间对齐（无外推噪声放大）
利用两路 IMU 的单调源时间戳 `source_ns` 历史队列，当 Platform 样本时间戳覆盖 Base 源时刻时进行因果线性插值对齐；当 Platform 略滞后时采用零阶保持（ZOH），**禁止对高噪加速度计做线性外推**。

---

## 二、留出集时间同步与延迟补偿验证

使用 [v3_exp1_timesync_holdout.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_exp1_timesync_holdout.py) 仅在 **A08.5（开发集）** 评估参数，并在 **A08.6_1、A08.6_2、A08.6_3（留出集）** 严格样本外测试（详见 [v3_exp1_timesync_holdout.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_exp1_timesync_holdout.csv)）：

| 会话（角色） | 无时间同步 (`lead=0`) | 因果源插值 (`lead=0`) | `lead=+2.0 ms` | `lead=+4.0 ms` |
|---|---:|---:|---:|---:|
| **A08.5 持续（开发集）** | 54.4521 µm | 54.4688 µm | 49.3466 µm | 44.7537 µm (−17.8%) |
| **A08.6_3 持续（留出集）** | 43.6293 µm | 43.6461 µm | 39.9905 µm | 36.7562 µm (−15.8%) |
| **A08.6_1 持续（留出集）** | 45.5208 µm | 45.5349 µm | 41.3119 µm | 37.4909 µm (−17.7%) |
| **A08.6_2 静止（留出集）** | 6.5266 µm | 6.5264 µm | 6.6034 µm | 6.6828 µm (+2.4%) |

![V3 留出集时间同步验证图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_fig1_timesync_holdout.png)

**科学界定：** `lead = +2 / +4 ms` 的大幅下降本质上是把评估点从 `state_ns` 向 `target_rx_ns` 前推，缩短了 Force–Shadow 之间 ~8 ms `state_age` 造成的预测跨度；而纯 P–B 源插值（`lead = 0`）对短时预测的影响仅在 `0.02 µm` 量级。因此，为保证与 `Encoder CV`、`Dual Gyro` 的同口径公平对比，下文 V3 主消融均锁定 `lead = 0`。

---

## 三、统一因果口径下的全面消融与跨会话统计

使用 [v3_exp2_ablations_and_regimes.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_exp2_ablations_and_regimes.py) 在精确 `state_ns` 下对比 8 种方案，并计算 **1 秒区块自助法 95% CI** 与 **块级 Wilcoxon 检验**（详见 [v3_exp2_ablations.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_exp2_ablations.csv)）：

| 方法 / 消融 | A08.5 持续 (`n=2,576`) | A08.6_3 持续 (`n=2,074`) | A08.6_1 持续 (`n=284`) | A08.6_2 静止 (`n=6,246`) |
|---|---|---|---|---|
| **Encoder CV** | 55.6063 (−2.40%) | 44.7237 (−2.47%) | 46.3103 (−1.68%) | 6.6787 (−2.25%) |
| **Dual Gyro** (基线) | 54.3028 (0.00%) | 43.6441 (0.00%) | 45.5465 (0.00%) | 6.5315 (0.00%) |
| **CCSV Full** (原版) | 54.2926 (+0.02%, `[−0.13, +0.24]`) | 43.6168 (+0.06%, `[−0.15, +0.28]`) | 45.5895 (−0.09%) | 6.3510 (**+2.76%**, $p=0$) |
| **Platform Acc** | 54.3114 (−0.02%, `[−0.39, +0.41]`) | **43.3901** (**+0.58%**, `[+0.32, +0.83]`, $p=0.024$) | 45.1490 (**+0.87%**, `[+0.02, +0.89]`) | 6.5274 (+0.06%) |
| **Bias Comp** | 54.3093 (−0.01%, `[−0.39, +0.41]`) | **43.3908** (**+0.58%**, `[+0.31, +0.82]`, $p=0.019$) | **45.1422** (**+0.89%**, `[+0.12, +0.90]`) | 6.5266 (+0.07%) |
| **Closed-chain OFF** | **41,546.8** (发散) | **48,120.0** (发散) | **55,545.5** (发散) | **34,832.3** (发散) |
| **V3 Full (Ungated)** | 54.3363 (−0.06%, `[−0.43, +0.35]`) | **43.4131** (**+0.53%**, `[+0.27, +0.78]`, $p=0.019$) | **45.1565** (**+0.86%**, `[+0.07, +0.87]`) | 6.5245 (+0.11%) |
| **V3 Full (Gated)** | 54.5425 (−0.44%, `[−0.81, −0.06]`) | 43.6526 (−0.02%, `[−0.19, +0.16]`) | 45.6041 (−0.13%) | **6.3297** (**+3.09%**, `[+2.87, +3.30]`, $p=0$) |

**关键发现：**
1. `V3 Full (Ungated)` 在留出集 A08.6_3（`+0.529%`, $p=0.019$）与 A08.6_1（`+0.856%`）上均跑赢 `Dual Gyro` 与原版 `CCSV Full`；而 `V3 Full (Gated)` 因沿用原 `HardenedClosedChainVerifier` 的平移收缩阈值（`f_thresh_trans = 3.5`），把动态刚获得的正向平移收益再次压回至零，但在静止期（A08.6_2）将降噪收益提升至 **`+3.089%`**。
2. `Closed-chain OFF` 彻底发散（3.5–5.5 cm），独立量化出 6PUS 闭链约束对系统稳定性的绝对基础作用。

---

## 四、基座固定与基座运动双工况分析

在 [v3_exp3_base_regimes.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_exp3_base_regimes.csv) 中，对比真实 A08.5（固定基座伴随微幅晃动）与注入 2.5 Hz 刚体基座平动/倾角扰动的半实物工况：

| 工况 | Gyro Only (µm) | Platform Acc (µm) | Dual Acc (µm) | V3 Adaptive (µm) | 平均 $\alpha_B$ |
|---|---:|---:|---:|---:|---:|
| **固定基座（真实 A08.5）** | 54.5883 | **54.3355** | 54.4777 | **54.3363** | 0.0010 |
| **运动基座（2.5 Hz 扰动）** | 54.6437 | 54.3501 | 54.5120 | 54.3501 | 0.0005 |

![V3 消融与双工况对比图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203/v3_fig2_ablations_and_regimes.png)

**边界说明：** 当基座扰动为纯横向 `0.8 m/s²`（垂直于 `9.81 m/s²` 重力）时，模长变化 $|\sqrt{9.81^2+0.8^2}-9.81| \approx 0.032\text{ m/s}^2 < 0.35\text{ m/s}^2$，因此模长判据尚未触发 `alpha_B -> 1`。这提示在未来真正的**大机动手持/车载基座**场景中，不能删除 `Base Acc`，而应采用 **姿态补偿后的矢量重力残差 $\|f_B - R_{WB}^T g\|$**（需要基座姿态估计或低通截止，将低频倾角变化与高频平动加速度分离）来更灵敏地触发 $\alpha_B \to 1$。

---

## 五、下一轮真机 Shadow 验证建议

1. **推荐进入下一轮真机 Shadow 验证的改进：**
   - **分段门控融合策略**：静止/低动态期（`w_cv < 0.5`）保留 `w_cv / w_rot` 经验贝叶斯收缩（稳定贡献 `+3.09%`）；动态期切换为 `Platform Acc + 在线静止 Bias 归零`（在 A08.6_3/A08.6_1 上稳定贡献 `+0.53% ~ +0.86%` 额外净收益）。
   - **保留 `Base Acc` 代码路径并升级检测器**：在 Shadow 中记录在线 $\alpha_B$ 与 $\Delta \hat{b}_{a,P}$，验证不同握持刚度下基座静止/微倾判据的稳定性；严禁在代码库中删除 `Base Acc` 通道。
   - **工程链路减延**：在 Force 周期入口对读取到的 `Snapshot` 按 `(consume_ns - state_ns)` 进行轻量前向外推（消除约 8 ms 的 `state_age` 延迟），预期可与惯性传播叠加带来 **>10%** 的系统级预测精度提升（须在真机 Shadow 试验中与原口径分别记录对比）。
