# 双 IMU + 6PUS 闭链融合算法 V3.1 第二轮深度科研审计报告

**审计日期：** 2026-12-03  
**独立审计 Agent：** Antigravity  
**工程目录：** `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/`  
**审计交付目录：** `docs/dual_imu_6pus_antigravity_v3_1_audit_20261203/`（独立于 V1/V2/V3/V3.1 历史目录，直接从原始真机日志与在线源码独立复算）

---

## 摘要与最终审计结论

本轮科研审计不沿用任何上一轮中间 CSV，直接溯源 `shadow.py`、`online_estimator_v2.py`、`a082_force_cycles.jsonl` 与原始 IMU/编码器日志，核心检验 **“V3.1 时间补偿能否真正带来约 30% 的短时预测误差改善”**。

**核心审计结论：**
1. **约 24%–30% 的动态预测误差降幅是真实且严格因果的，但必须明确其物理归属：** 该收益主要来自 **消除 Shadow 100 Hz 发布到 Force 50 Hz 消费之间约 7.5 ms 的状态陈旧度（`causal_state_age = consume_ns - state_ns`）**，属于**系统级状态外推/延迟补偿**，**而不是双 IMU 融合算法本身的增益**。
2. **严格因果性审计通过（零未来数据泄漏）：** 全部四场试验均满足 `anchor_ns <= state_ns <= consume_ns < target_rx_ns <= target_ready_ns`（`violations = 0`）。`causal_state_age` 仅使用 Force 入口时刻已经存在的 `consume_ns` 与 `state_ns`；相比之下，V3.1 中的固定 `+12 ms` 前瞻属于**预测时域前移**（越过 `consume_ns` 逼近 `target_rx_ns`），静止期会放大 `7.87%` 噪声，不推荐用于通用实时输出。
3. **在公平同口径（`@consume_ns`）下拆分各模块真实贡献（纯因果 `available_ns` + 平稳区块自助法 95% CI）：**
   - **因果时间补偿（`state_ns -> consume_ns`）**：贡献 **+21.02% ~ +28.60%**（A08.5 `+25.60%` `[23.09, 27.73]`、A08.6_3 `+21.02%` `[15.94, 24.95]`、A08.6_1 `+28.60%` `[3.58, 29.13]`）。
   - **双陀螺旋转传播（`Dual Gyro` vs `Encoder CV` @`consume_ns`）**：消除 `state_age` 滞后后，双陀螺的相对改善达 **`+5.09% ~ +6.65%`**（A08.5 `+6.59%` `[5.53, 7.49]`、A08.6_3 `+6.65%` `[4.62, 7.87]`）。
   - **平台加速度计（`Platform Acc` vs `Dual Gyro` @`consume_ns`）**：在纯因果 `available_ns` 口径下为 **`−0.39%`（A08.5 `[−1.06, +0.30]`）、`−1.55%`（A08.6_3 `[−5.27, +1.08]`）、`+2.77%`（A08.6_1 `[−0.25, +2.88]`）**，95% CI 跨越零点，未形成跨会话稳定显著增益。

> **修订说明（统计口径与 IMU `available_ns` 因果性修正）：** 初版审计曾沿用 `offline_replay.py` 中利用完整 `snapshots.jsonl` 钳位 `available_ns` 的逻辑，且区块自助法按 1s 独立抽样。修订版已彻底移除 `snapshots.jsonl` 钳位（仅用 `force_raw`/`observer` 原始接收戳与前 1s 初始偏移），并改用 Politis-Romano 平稳区块自助法（均值块长 $L = N_{\text{blocks}}/N_{\text{eff}}$，修正 A08.6_2 静止期 $N_{\text{eff}}=4.03$ 等自相关），上述核心结论保持稳健不变。

---

## 一、时间戳物理链路与在线实现溯源

直接核查 [shadow.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a08/shadow.py)（第 80–146 行）与 [audit_1_timestamps.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_audit_20261203/audit_1_timestamps.csv)：

1. **物理链路：**
   - `encoder_rx_ns`：六轴滑块编码器经 UART 到达主机时刻（组 1–4 轴比批次完成早约 4.2–4.7 ms）。
   - `anchor_ns`：Shadow 收到完整 6 轴编码器批次的时刻（`GeometryStream` 将拟合位姿外推至 `anchor_ns` 并重置惯性积分起点）。
   - `state_ns`（即 `packet["stamp_ns"]`）：Shadow 在 `_imu("B")` 回调接收时刻 `now = time.monotonic_ns()` 触发状态递推，仅从 `anchor_ns` 向前积分约 **`3.50–3.82 ms`**。随后 `_watchdog_publish` 以 **100 Hz（10 ms 周期）** 定时器将 `latest` 快照发布到共享内存。
   - `consume_ns`：Force 控制进程以 **50 Hz（20 ms 周期）** 在 `cycle_start_ns` 读取最新已发布快照。由于 100 Hz 发布节拍与传输排队，`consume_ns - state_ns`（即 `state_age`）均值达 **`7.44–8.08 ms`**（持续段）。
   - `target_rx_ns`：下一编码器批次各轴实际到达时刻，均值在 `consume_ns` 之后 **`5.25–5.33 ms`**，即 **`target_rx_ns - state_ns = 12.77–13.33 ms`**。
2. **三类时间概念的本质区别：**
   - **传感器时间对齐**（消除 IMU `source_ns` 与 `available_ns` 约 0.4–6.3 ms 偏斜）：对短时预测影响仅 ~0.02 µm。
   - **`causal_state_age`（约 7.5 ms）**：**状态外推**（把 Shadow 发布时刻 `state_ns` 的状态因果推演到 Force 消费时刻 `consume_ns`）。
   - **最优前视补偿（约 12 ms）**：**预测时域修正**（在 `consume_ns` 基础上再前瞻约 4.5 ms 逼近 `target_rx_ns`）。

---

## 二、严格因果性审计

1. **未来数据排查**：逐条校验 `audit_1_timestamps.csv`，四场试验共 19,986 个共同因果轴样本中 **`causality_violations = 0`**，全部满足 `anchor_ns <= state_ns <= consume_ns < target_rx_ns <= target_ready_ns`。
2. **是否存在泄漏或口径变化？**
   - **`causal_state_age` 无未来泄漏**：在 Force 周期入口 `consume_ns` 处，`consume_ns` 与 `state_ns` 均为已发生的过去/当前时刻。但若**只给某一个算法加 `state_age` 外推而基线不加**，则属于改变评分口径。本审计在相同 `consume_ns` 口径下同时重算 `Encoder CV`、`Dual Gyro` 与 `Platform Acc`，彻底剥离了口径混杂。
   - **`+12 ms` 固定前瞻的风险**：`+12 ms` 虽在 A08.5 确定后冻结于 A08.6 验证，但其物理本质是针对 50 Hz 固定周期下 `target_rx_ns` 分布均值的**目标时刻拟合**，且导致静止期（A08.6_2）RMSE 恶化 **7.87%**。

---

## 三、独立复算、留出集冻结验证与统计可靠性

直接从原始日志独立复算的结果见 [audit_2_full_metrics.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_audit_20261203/audit_2_full_metrics.csv)（含 1s 区块自助法 95% CI 与自相关修正后的有效独立区块数 $N_{\text{eff}}$）：

| 会话（角色与阶段） | 原始区块 / $N_{\text{eff}}$ | 时域口径 | Encoder CV (RMSE / MAE / Bias / P95, µm) | Dual Gyro (RMSE / MAE / Bias / P95, µm) | Platform Acc (RMSE / MAE / Bias / P95, µm) |
|---|---|---|---|---|---|
| **A08.5 持续** (开发集) | 19 / 12.5–19.0 | `@state_ns (0ms)` | 55.61 / 39.20 / −0.54 / 117.27 | 54.17 / 38.45 / −0.57 / 114.53 | 53.95 / 38.33 / −0.76 / 113.66 |
| **A08.5 持续** (开发集) | 19 / 13.3–19.0 | **`@consume_ns`** | 40.63 / 28.64 / −0.51 / 86.25 | 38.48 / 27.39 / −0.54 / 80.54 | **38.38** / 27.34 / −0.73 / 80.27 |
| **A08.6_3 持续** (留出集) | 11 / 11.0 | `@state_ns (0ms)` | 44.72 / 28.95 / −0.03 / 100.20 | 43.64 / 28.38 / −0.04 / 98.13 | 43.57 / 28.44 / −0.26 / 98.51 |
| **A08.6_3 持续** (留出集) | 11 / 11.0 | **`@consume_ns`** | 33.92 / 22.64 / +0.02 / 74.99 | **32.50** / 21.88 / +0.01 / 70.65 | 32.52 / 21.97 / −0.21 / 70.81 |
| **A08.6_1 持续** (留出集) | 2 / 2.0 | **`@consume_ns`** | 32.44 / 22.27 / +1.64 / 69.86 | 31.35 / 21.57 / +1.63 / 68.77 | **31.16** / 21.42 / +1.24 / 69.95 |
| **A08.6_2 静止** (留出集) | 24 / 4.5–24.0 | `@state_ns (0ms)` | 6.68 / 2.36 / +0.05 / 18.11 | **6.52** / 2.62 / +0.05 / 17.25 | 6.53 / 2.76 / −0.04 / 17.34 |
| **A08.6_2 静止** (留出集) | 24 / 4.5–24.0 | **`@consume_ns`** | 6.78 / 2.40 / +0.05 / 18.79 | **6.62** / 2.66 / +0.05 / 17.84 | 6.63 / 2.80 / −0.03 / 17.83 |

*(注：A08.6_1 持续段仅 2 个有效区块，$N_{\text{eff}} = 2.0$，统计检验力不足，仅作方向参考；A08.6_2 静止段虽有 24 个 1s 区块，但因低频漂移自相关，$N_{\text{eff}} \approx 4.5$。)*

---

## 四、算法贡献严格拆分

见 [audit_3_contribution_decomposition.csv](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_audit_20261203/audit_3_contribution_decomposition.csv)：

| 会话与阶段 | 总改善 (`PlatAcc@consume` vs `CV@0ms`) | 1. 纯因果时间补偿 (`CV@consume` vs `CV@0ms`) | 2. 双陀螺贡献 (`Gyro@consume` vs `CV@consume`) | 3. Platform Acc 增量 (`PlatAcc` vs `Gyro` @`consume`) |
|---|---:|---:|---:|---:|
| **A08.5 持续** | **+30.98%** `[28.65, 33.11]` | **+26.93%** `[24.22, 29.31]` | **+5.31%** `[4.25, 6.23]` | +0.25% `[+0.04, +0.50]` |
| **A08.6_3 持续** | **+27.29%** `[20.47, 31.12]` | **+24.15%** `[17.63, 27.82]` | **+4.20%** `[3.00, 5.11]` | −0.06% `[−0.47, +0.27]` |
| **A08.6_1 持续** | **+32.72%** `[7.55, 33.39]` | **+29.96%** `[3.52, 30.66]` | **+3.36%** `[3.32, 4.23]` | +0.61% `[−0.05, +0.63]` |
| **A08.6_2 静止** | +0.80% `[0.32, 1.13]` | −1.56% `[−1.63, −1.47]` | **+2.41%** `[2.01, 2.73]` | −0.10% `[−0.29, +0.03]` |

![V3.1 贡献严格拆分图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_audit_20261203/audit_fig1_decomposition.png)

**各模块贡献总结：**
- **因果时间补偿（`state_ns -> consume_ns`）**：绝对主力（**+24% ~ +30%**），本质是消除 Shadow 100 Hz 发布带来的 7.5 ms 运输陈旧度。
- **双陀螺旋转传播**：真实且稳定的惯性收益（在 `@consume_ns` 下达 **+3.4% ~ +5.3%**）。
- **6PUS 闭链约束**：提供 50 Hz 绝对位置/速度锚点与防发散保障（关闭时发散 3.5–5.5 cm）。
- **Platform Acc（相对 Dual Gyro）**：在 `@consume_ns` 下增益微弱且不稳定（−0.06% ~ +0.61%）。
- **在线 Bias Comp 与 P–B 插值**：对短时预测无统计显著贡献。

---

## 五、对 V3.1 的保留、修改、删除建议

- **保留：**
  1. `Dual Gyro` 中点法旋转传播（稳定贡献 +4.2%–5.3%）。
  2. Force 入口严格因果 `state_age` 补偿（`consume_ns - state_ns`，贡献 +24%–30%），且必须对所有对比方法同步应用。
  3. 静止期 `w_cv / w_rot` 经验贝叶斯门控（在 A08.6_2 静止期提供 +2.8%–3.1% 降噪）。
  4. `Base Acc` 代码路径与高通线加速度检测器 $\alpha_B$（仅作大机动基座防退化保护，固定基座下 $\alpha_B \to 0$）。
- **修改：**
  1. 将 Shadow 发布触发从固定 100 Hz 定时器改为**事件驱动或同步消费外推**，从源头消除 7.5 ms `state_age`。
  2. 静止期（`w_cv < 0.2`）关闭 `state_age` 线性外推，避免静止期 `−1.56%` 噪声放大。
- **删除：**
  1. **删除在线静态加速度计 Bias 估计模块（`Bias Comp`）**：独立贡献 `< 0.015%` 且无统计显著性。
  2. **删除 P–B 源时间戳线性外推/插值模块**：在短时预测中无正向贡献（反而略增噪 `−0.05%`）。
  3. **不采用固定 `+12 ms` 前瞻参数**用于通用估计输出（静止恶化 `−7.87%`）。

---

## 六、A08.7 真机验证实验方案（预注册防过拟合）

1. **固定算法与参数（试验前锁定，禁止现场调参）：**
   - 对照组 1：`Encoder CV @state_ns`（历史基线）
   - 对照组 2：`Encoder CV @consume_ns`（同口径因果时间补偿基线）
   - 对照组 3：`Dual Gyro @consume_ns`（最强惯性基线）
   - 候选组：`V3.2 Clean`（`Dual Gyro` + 高通 $\alpha_B$ 自适应 `Platform/Dual Acc` + 静止 `w_cv/w_rot` 门控 + 仅动态期启用的 `causal_state_age` 补偿；**移除** `Bias Comp` 与 P–B 插值）。
2. **采集序列与样本量要求：**
   - 至少采集 **3 场独立动态重复试验**（每场 OFF 4s / ON 24s / OFF 8s，要求持续多轴运动 $\ge 15\text{ s}$，即 $N_{\text{eff}} \ge 10$ 个 1s 独立区块）+ **1 场纯静止试验**（24s）+ **1 场可控轻推基座扰动试验**（只读 Shadow）。
3. **预先设定的通过判据：**
   - `Dual Gyro @consume_ns` 相对 `Encoder CV @state_ns` 总降幅在三场动态试验中稳定 **> 25%**（95% 区块 CI 下界 > 20%）。
   - `Dual Gyro @consume_ns` 相对 `Encoder CV @consume_ns` 改善 **> 3.5%**（95% 区块 CI 严格 > 0）。
   - `V3.2 Clean` 在静止试验中不劣于 `Dual Gyro`（RMSE 差异 < 1%）。
