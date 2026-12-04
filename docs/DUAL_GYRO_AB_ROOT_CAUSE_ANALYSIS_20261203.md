# 6PUS Dual Gyro 真机 A/B 实验退化原因诊断报告

**分析日期**：2026-12-03  
**分析范围**：
- 实验 A（Classical PID，原 Platform IMU 反馈）：[ab_real_combined_A_20261203_1953](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ab_real_combined_A_20261203_1953)
- 实验 B（Classical PID + Dual Gyro 融合反馈）：[ab_real_combined_B_20261203_2009b](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ab_real_combined_B_20261203_2009b)
- 原始对比报告：[ab_real_combined_report_20261203.json](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ab_real_combined_report_20261203.json)
- 相关源码：[owned_ab.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/owned_ab.py)、[feedback.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/feedback.py)、[controller.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/controller.py)、[analyze.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/analyze.py)
- 图表目录：[dual_imu_6pus_ab_root_cause_20261203](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203)

---

## 一、实验公平性核查

直接比对两组原始 `configuration.json`、`experiment.json`、`events.jsonl` 与 `owner/` 串口审计日志，确认以下条件：

| 核查项 | 实验 A (`1953`) | 实验 B (`2009b`) | 是否一致 |
|---|---|---|---|
| **Git 版本** | `22184a94...` (`research/dual-imu-6pus-state-estimation`) | `22184a94...` (`research/dual-imu-6pus-state-estimation`) | 完全一致 |
| **外环 / 内环 PID 参数** | `attitude` & `joint` & `yaml_profile` | 与 A 逐字节一致 | 完全一致 |
| **XYZ 参考轨迹** | 捕获初始 FK XYZ 保持恒定 | 与 A 逻辑完全一致 | 完全一致 |
| **Fixed-Lag 延迟** | `30.0 ms`（`rate_hz = 50.0`） | `30.0 ms`（`rate_hz = 50.0`） | 完全一致 |
| **力输出限幅** | `±14.71 N`、`joint_increment_limit = ±4.0 N`、`max_rate = 5000 g/s` | 与 A 完全一致 | 完全一致 |
| **初始六轴位置 (steps)** | `[994, 995, 998, 998, 999, 999]` | `[997, 1001, 1000, 1000, 998, 1001]` | 差 `[3, 6, 2, 2, -1, 2]` 步（≤0.15 mm） |
| **实际反馈来源** | `pid`: 1951 周期（0 回退） | `dual_gyro`: 1839 周期（0 回退） | 仅反馈来源不同 |
| **Mode 3 与物理停止** | 39 次 `0x25` 回读均 `[3]*6`，`physical_stop_confirmed=True` | 39 次 `0x25` 回读均 `[3]*6`，`physical_stop_confirmed=True` | 完全一致 |
| **有效控制周期 / 实际频率** | `owner=1955`, `pid=1953`（中位 `20.00 ms`，P95 `21.94 ms`） | `owner=1843`, `pid=1841`（中位 `20.93 ms`，P95 `26.56 ms`，最大 `65.07 ms`） | **存在差异（B 组周期慢 ~4.7% 且抖动更大）** |
| **实际扰动窗口** | `22.25s -> 30.12s`（7.87 s，Base RMS `5.228°`，最大角速率 `46.1°/s`） | `23.94s -> 36.77s`（12.83 s，Base RMS `4.641°`，最大角速率 `43.2°/s`） | **时间窗与持续时长不同（手扶施扰固有差异）** |
| **先前失败 B 运行隔离** | — | `1955`/`1956`/`2007`/`2009` 均独立目录且已 Mode 0 停机 | **无数据污染** |

**公平性结论**：控制器参数、限幅、Fixed-Lag 配置、标定参数及硬件执行链路在 A/B 之间严格一致，仅姿态反馈来源不同，且前序失败运行未污染 `2009b`。但 **B 组控制周期中位数增加了 ~0.93 ms（P95 达 26.56 ms）**，且**原评分脚本使用了统一固定窗 `[22.0, 36.5]s`** 而非各自真实扰动/恢复窗。

---

## 二、定量分析与核心证据

### 1. Dual Gyro 姿态估计分析（不存在 3° 静态 Yaw 偏置）

1. **初始对齐与静态稳定性**：
   - `capture_world_alignment` 旋转矢量仅 `[-0.000, -0.001, -0.003]°`。
   - 静态段 `[0.5..22.0s]`，Dual Gyro 与原生 Platform IMU（`disagreement_rad`）的均值仅为 **`[-0.0039°, +0.0088°, -0.0348°]`**，标准差 `[0.0122°, 0.0105°, 0.0510°]`；静态漂移斜率 Roll `0.0013°/s`、Pitch `0.0007°/s`、Yaw `-0.0071°/s`。
2. **陀螺零偏漂移为何未累积**：
   - 静态 `[1..20s]` 实测 Base 陀螺均值 `[0.000243, 0.000311, -0.000389] rad/s`（相对标定值 `gyro_bias_B` 在 Z 轴偏移 `+0.00167 rad/s` = `+0.096°/s`）；Platform 陀螺均值 `[0.001073, -0.001219, 0.000519] rad/s`（Z 轴偏移 `+0.00266 rad/s` = `+0.153°/s`）。
   - 由于 `DualGyro.joint()` 每 20 ms 用编码器 FK（`r_bp`）重新锚定，陀螺积分仅跨 `state_age_ms`（中位 `2.07 ms`，P95 `2.66 ms`），因此 `0.15°/s * 0.002s = 0.0003°`，**不存在约 3° 的 Yaw 静态/积分偏置**。
3. **动态差异来源**：
   - 动态段 `[23.5..37.5s]`，两者差值均值仍很小（`[-0.062°, +0.082°, -0.227°]`），但瞬时 RMS 达 `[0.389°, 0.567°, 0.909°]`、峰值达 `[1.217°, 1.664°, 2.838°]`（见图 3）。该瞬时差异主要来自**两路信号约 45–65 ms 的时间偏移**（见下节）。

![Platform IMU vs Dual Gyro 姿态差异](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig3_platform_vs_dual_gyro_diff.png)

### 2. 时间同步与动态延迟（最关键的架构时序错位）

对 B 组动态段 `[23.5..37.5s]` 重采样至 200 Hz（5 ms）计算 `Dual Gyro (used_r_wp)` 与 `Platform IMU (legacy_r_wp)` 的互相关：
- **Roll**：最佳偏移 **`-45.0 ms`**（相关系数 `0.9993`）
- **Pitch**：最佳偏移 **`-65.0 ms`**（相关系数 `0.9890`）
- **Yaw**：最佳偏移 **`-60.0 ms`**（相关系数 `0.9959`）

**即：Dual Gyro 超前原生 Platform IMU 约 45–65 ms（见图 4）！** 原因直接定位在代码时序中：
1. 在 [active_stabilization_node.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/active_stabilization_node.py#L193-L198) 中，**Base IMU 前馈 `base_q` 与对比通道 `platform_q` 均在 Fixed-Lag 时刻 `measurement_ns = snapshot_end - 30 ms` 处插值查询**，外加 H30 内部四元数滤波固有延迟（~15–20 ms），总计滞后真实物理时刻约 45–50 ms。
2. 而在 [feedback.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/feedback.py#L217-L218) 中，`DualGyro.estimate(consume, qb0)` 使用的是 **`consume = self.clock()`（即当前实时时刻 `now`）**，且其内部用原始陀螺将编码器 FK 锚点前推至 `now`（仅 2 ms 延迟）。
3. **后果**：在 `ActiveStabilizer.target_pose()` 中，**基座前馈 `rb` 处于 `t - 30 ms`（再加滤波滞后），而平台反馈 `DualGyro` 处于 `t`（超前 `rb` 30–50 ms）**！当基座以 `~40°/s` 快速回正时，`rb` 滞后真实基座约 `1.2°–2.0°`，而 `DualGyro` 已经感知到最新姿态，两者时间基线不对齐，导致 PID 残差、前馈和六轴目标之间出现相位错位与过冲。

![相位超前/滞后放大对比](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig4_phase_lag_zoom.png)

### 3. B 组基座回正后约 2 秒残余振荡机制（`t = 24.0..29.4s`）

图 5 放大了 B 组第一次 Roll 脉冲（`24.06s -> 26.08s`）及基座静止后的振荡过程：
1. **`t = 24.06 -> 25.00s`**：基座 Roll 快速倾斜至 `+11.2°`（耗时 `0.94s`），期望姿态 `des_rpy` 同步给出 `-11.1°`，4/6 轴力输出饱和（`±4.0 N`），关节误差 `jerr_max` 达 `1.85 mm`。
2. **`t = 25.00 -> 26.08s`**：基座回正至 `0.0°`（耗时 `1.08s`）。由于内环 `±4.0 N` 饱和且 `DualGyro` 相对 `rb` 存在时序错位，**`t = 25.20..25.52s` 六轴全部 6/6 饱和**，`jerr_max` 飙升至 **`7.16 mm`**（A 组在相同回正过程最大仅 `2.30 mm`）。
3. **`t = 26.08 -> 29.39s`（基座完全静止在 `[-0.0°, 0.0°, -0.5°]`）**：
   - 平台因惯性与 6/6 饱和严重过冲至 **`+12.9°` Roll**（`t=25.97s`），随后非线性耦合甩向 **`-16.4°` Yaw**（`t=26.90s`）。
   - 此后 `des_rpy` 虽已回到 `[-0.3°, -0.1°, -0.2°]`，但由于积累了 `7.16 mm` 关节跟踪误差且 `4/6` 轴持续处于 `±4.0 N` 饱和状态（见图 7），电缸只能以限幅力缓慢消耗能量与误差，最终耗时 **3.3 秒**（`26.08 -> 29.39s`，主振荡约 2 秒）才收敛至 `0.5°` 以内。

![B 组 2 秒残余振荡放大图](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig5_b_residual_oscillation_zoom.png)

### 4. 六轴执行器与饱和对比（见图 6、图 7）

| 执行器指标 | 实验 A (`1953`) | 实验 B (`2009b`) |
|---|---|---|
| UART 写入耗时 `tx_dur_ms` (P50/P95) | `3.69 / 3.94 ms` | `3.73 / 4.08 ms` |
| UART 应答总延迟 `ack_lat_ms` (P50/P95) | `6.36 / 6.66 ms` | `6.43 / 6.86 ms` |
| 6 轴饱和周期数（`≥4.0 N`） | `[145, 162, 262, 214, 246, 190]`（7%–13%） | **`[448, 269, 279, 480, 297, 287]`（高达 26.1%）** |
| 关节跟踪 RMSE（`target - measured`, mm） | `[0.163, 0.409, 0.446, 0.341, 0.528, 0.191]` | **`[1.127, 0.604, 1.173, 1.217, 0.859, 0.608]`** |
| 关节跟踪 MAX (mm) | `[1.208, 3.139, 2.271, 2.322, 2.657, 1.209]` | **`[5.626, 4.475, 7.270, 5.367, 3.952, 2.884]`** |

**结论**：串口底层读写在 A/B 中同样健康（`stall = 0 ms`），力输出方向与 PID 修正方向完全一致；但 **B 组 1 轴和 4 轴饱和周期数达 A 组的 2.9–3.1 倍**，且所有 6 轴均出现明显跟踪滞后，直接削弱了大摆幅回正时的主动阻尼能力。

### 5. 评分方法与输入归一化核查（见图 1、图 2、图 8）

1. **`A` 组 `0.013s` 恢复时间为窗口假象**：原评分命令行统一传入 `--end 36.5`，但 A 组扰动实际在 `30.12s` 已结束（`36.5s` 时早已静止 6.4s）。按各组真实扰动起止窗重算（以 `|dBase/dt| > 2°/s` 检测）：
   - **A 真实窗 `[22.25, 30.12]s`**：Base RMS `5.228°`，Platform 误差 RMS `4.904°`（Roll `1.705°`、Pitch `1.269°`、Yaw `4.420°`），**输入归一化误差比 `0.938`**（分轴 `[0.476, 0.639, 1.360]`），真实 `recovery_s = 0.943 s`。
   - **B 真实窗 `[23.94, 36.77]s`**：Base RMS `4.641°`，Platform 误差 RMS `7.849°`（Roll `3.996°`、Pitch `2.791°`、Yaw `6.152°`），**输入归一化误差比 `1.691`**（分轴 `[1.283, 1.537, 2.105]`），真实 `recovery_s = 1.513 s`。
   - 归一化后，**B 组退化依然真实存在（归一化总误差为 A 组的 1.80 倍）**，并非输入幅度差异所致。
2. **为何 Yaw 0.5–5 Hz 频带功率下降但 RMSE 上升**：
   - 计算 `< 0.5 Hz` 低频段与 `0.5–5 Hz` 频带功率（图 8）：
     - **A**：`< 0.5 Hz` = `[1.881, 1.166, 6.262] deg²`，`0.5–5 Hz` = `[0.752, 0.480, 3.242] deg²`。
     - **B**：`< 0.5 Hz` = **`[13.613, 6.626, 19.362] deg²`**，`0.5–5 Hz` = `[1.305, 0.842, 2.257] deg²`。
   - A 组末尾包含连续 1–2 Hz 的 Yaw 往复晃动（能量集中在 0.5–5 Hz）；而 B 组 Yaw 误差主要来自 `t=26..29s` 的 **~0.3 Hz 慢速大摆幅耦合过冲（`-16.4°`）**，其能量落在 **`< 0.5 Hz` 频段**，因此拉高了总 RMSE，却未计入 `0.5–5 Hz` 频带功率。

![A/B 三轴姿态误差对比](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig1_ab_attitude_error.png)
![Base IMU 三轴扰动输入对比](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig2_base_imu_disturbance.png)
![六轴目标与实际位置跟踪](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig6_six_axis_tracking.png)
![六轴饱和对比](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig7_saturation_comparison.png)
![三轴 Welch 功率谱对比](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ab_root_cause_20261203/fig8_welch_psd_3axis.png)

---

## 三、根因排序与问题归属

### 已证实的根因（按影响程度排序）

1. **【时序错位 / 控制器匹配】Dual Gyro 与 Base 前馈/Fixed-Lag 存在 30–65 ms 时间基线错位（主要根因）**：
   - `DualGyro.estimate()` 在 `now` 评估，而 `ActiveStabilizer` 中的 `base_q` 前馈在 `now - 30 ms`（再加 H30 滤波延迟，总计滞后 45–65 ms）评估。快速回正时前馈与反馈处于不同物理时刻，诱发相位错位与过冲。
2. **【执行器饱和 + 非线性耦合】`±4.0 N` 关节力增量饱和放大了 Roll 过冲并引发 Yaw 耦合与 2 秒残余振荡（直接放大因素）**：
   - B 组 6/6 轴在快速回正期全部饱和，关节误差累积至 `7.16 mm`，随后通过六轴饱和限幅缓慢耗散，造成基座静止后仍振荡约 2–3 秒并甩出 `-16.4°` Yaw 耦合误差。
3. **【调度时序】B 组控制周期降频与抖动（46.0 Hz vs 48.8 Hz，max dt 65 ms）**：
   - B 组在主循环同步执行 `DualGyro` 运算，使周期中位数升至 `20.93 ms`（P95 `26.56 ms`），降低了高频相位裕度。
4. **【评价基准】原统一固定窗 `--end 36.5` 造成 A 组 `recovery_s = 0.013s` 失真**：
   - 各自真实窗下 A 组恢复时间为 `0.943 s`，B 组为 `1.513 s`。

### 较强推测

- **外环 Classical PID 参数与无滤波高速陀螺反馈不匹配**：原生 `Platform IMU` 自带 H30 内部滤波与 30 ms Fixed-Lag 平滑，而 `DualGyro` 几乎无滤波且超前 50 ms，直接套用原 `attitude_kp/kd` 容易在快速回正时激发高频/大摆幅过冲（需在对齐时间戳后进一步隔离验证）。

### 仍未知的问题

- 在将 `DualGyro` 评估时刻对齐到与 `base_q` 相同的 `measurement_ns`（或将 `base_q` 也用 Base 陀螺同步前推至 `now`）后，B 组与 A 组在完全一致的机械扰动输入下的纯算法差异幅度尚待真机/半实物验证。

---

## 四、九个核心问题明确结论

1. **Dual Gyro 是否存在姿态估计偏置？**  
   **不存在显著静态偏置或 3° Yaw 偏置**（静态均值仅 `[-0.004°, 0.009°, -0.035°]`，因 50 Hz 编码器 FK 锚定抑制了零偏积分）。动态 2.84° 峰值差异主要源于 45–65 ms 的时间偏移。
2. **是否引入额外时间延迟？**  
   **没有引入额外滞后，恰恰相反：Dual Gyro 比原 Platform IMU 超前 45–65 ms**（`state_age` 仅 `2.07 ms`），导致它与滞后 30–50 ms 的 Base 前馈 `rb` 发生时间错位。
3. **哪个轴的问题最严重？**  
   从归一化误差放大倍数看：**Roll 轴**恶化最显著（`err/base` 从 `0.476` 增至 `1.283`，放大 **2.70×**），**Pitch 轴**次之（`0.639 -> 1.537`，**2.41×**），**Yaw 轴**绝对误差最高（`6.152°`，**1.55×**，主要受 Roll 饱和后的耦合过冲拖累）。
4. **为什么 B 组 Roll、Pitch、Yaw 都变差？**  
   直接链条：`DualGyro` 相对 `base_q` 前馈超前 30–50 ms → 快速回正时触发 6/6 轴 `±4 N` 饱和（`jerr` 达 `7.16 mm`）→ Roll 过冲 `12.9°` 并耦合甩向 Yaw `-16.4°` → 饱和期耗散慢，三轴误差全面拉高。
5. **为什么 Yaw 的频带功率下降，但 RMSE 反而上升？**  
   B 组 Yaw 误差主力是 `t=26..29s` 的 **~0.3 Hz 慢速大摆幅耦合过冲**，能量落在 **`< 0.5 Hz`（`19.36 deg²`）**，未进入 `0.5–5 Hz` 统计带内；而 A 组包含 1–2 Hz 手持 Yaw 晃动（`3.24 deg²` 在带内）。
6. **2 秒残余振荡的直接原因是什么？**  
   **6/6 轴进入 `±4.0 N` 力增量饱和 + `7.16 mm` 关节跟踪误差累积后的低阻尼缓慢释放**，由回正期前馈/反馈时序错位激发。
7. **是否存在编码器 FK 锚定或外参问题？**  
   **未发现静态 FK 锚定或外参错误**：静态与低速阶段 `DualGyro` 与 `Platform IMU` 高度一致（静态均值差 `< 0.04°`），互相关系数高达 `0.989–0.999`。
8. **是否存在 Classical PID 与 Dual Gyro 动态特性不匹配？**  
   **存在**：当前架构把处于 `now` 的 `DualGyro` 塞入为 `now - 30 ms` Fixed-Lag 设计的 `ActiveStabilizer` 接缝中，造成前馈与反馈不同步。
9. **当前 Dual Gyro 是否具备继续接入主动稳定的条件？**  
   **工程链路（无回退、安全退出）已具备，但需先完成最小时间对齐修复后再做下一轮 A/B 实验**，否则仍会因前馈/反馈时间错位在快速扰动下诱发过冲。

---

## 五、最小修改与下一轮实验建议

1. **最小修改建议（不改 PID 算法）**：
   - **对齐前馈与反馈时间基准（二选一）**：
     - 方案 A（推荐）：在 `DualGyro.estimate(now, ...)` 中增加历史插值或直接传入 `measurement_ns`（使 `DualGyro` 与 `base_q` 严格处于同一 `Fixed-Lag` 时刻）；或者在 `FeedbackPID` 中将 `base_q` 也用 Base 陀螺前推至 `consume = now`，保证 `rb` 与 `r_wp` 严格同刻。
   - **修复 B 组周期保持**：在 `owned_ab.py` 中使用高精度定时补偿或将 `DualGyro` 运算耗时的抖动纳入周期预算，确保 B 组稳定在 `50.0 Hz`（`dt p95 < 22 ms`）。
   - **改进 `analyze.py` 窗口**：对 A、B 各自按 Base IMU 运动阈值自动检测独立扰动窗与真实恢复窗，并同时输出输入归一化指标（`err_rms / base_rms`）与 `< 0.5 Hz` 频带功率。
2. **下一轮实验建议**：
   - 先用本次保存的原始数据做**离线时序对齐复算**验证 `disagreement` 降至 `< 0.3°`；
   - 真机实验改用**可控、幅值一致的 ±3°–±4° 单轴（先 Roll，再 Pitch、Yaw）+ 三轴低幅组合**，避免手部超快大摆幅触发 6/6 轴长时间饱和。
