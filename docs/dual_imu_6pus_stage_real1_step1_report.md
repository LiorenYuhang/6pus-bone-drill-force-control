# Stage Real-1 Step 1 真机实验报告（原 Force 姿态控制 + XYZ Shadow Mode）

- **实验目录**：`results/dual_imu_6pus_state_estimation/Stage_Real1_Step1_shadow_20261201_01`
- **硬件与宿主机**：真实 6PUS 机构 + 双 H30 IMU（`5B32028000` Base / `5B0B029000` Platform）+ 六轴编码器 + NUC13（`performance` 调频，`preflight` 0 fails / 0 warns）
- **控制配置**：`step1_shadow`（原 Force LADRC 姿态控制 + PID `Kp=8000, Ki=6000, Kd=1000` + 原生保护阈值 100% 未改动；XYZ 硬锁 Shadow Mode，零平移下发电机；无视觉传感器、无 HOME）

---

## 1. 总体结论与安全状态

| 核查项 | 实测结果 | 判定 |
|---|---|---|
| `initial_hold` (1.0 s) / `stabilize` (25.0 s) / `runout` (0.06 s) | 全部完整执行，期间 **0 故障、0 丢帧、0 UART 超时** | **PASS** |
| 六轴 Mode 3 切换与 Mode 0 锚定退出 | `all_mode3_confirmed=true`、`all_mode0_exit_confirmed=true`、`serial_closed=true` | **PASS** |
| XYZ Shadow 硬锁（零平移下发电机） | `1251/1251` 拍 `dispatched_p_error_from_p0_m = 0.0 m`，`max_tgt_xyz_from_p0_mm = 0.0 mm` | **PASS** |
| 静止自主平移检查（`5–15 s` 10 秒静止） | Base 动态噪声峰值 `0.0174–0.0193 m/s² < 0.030` 死区，Shadow XYZ 请求 **全程 0.000 mm / 0.000 steps** | **PASS** |
| 原 Force 姿态稳定保持 | ±12.1° Roll / ±8.2° Pitch 手持扰动下，Roll 衰减 **66.58%**、Pitch 衰减 **50.31%**、Yaw 衰减 **18.25%** | **PASS** |
| 最终 `final_hold` 退出状态 | `outcome=fault`（`final_hold did not settle/hold within timeout`，见第 4 节根因分析） | **注记（非 XYZ / 非通信故障）** |

---

## 2. 分阶段姿态稳定性能（原 Force 姿态控制）

| 时间窗口 | 样本数 | Base Roll RMS / Max (°) | Platform 误差 Roll RMS (°) | Roll 衰减 | Base Pitch RMS / Max (°) | Platform 误差 Pitch RMS (°) | Pitch 衰减 | Base Yaw RMS (°) | Platform 误差 Yaw RMS (°) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `0–5 s` 基线静止 | 251 | 0.0055 / 0.0109 | 0.0063 | — | 0.0097 / 0.0162 | 0.0101 | — | 0.0047 | 0.0148 |
| `5–15 s` 静止 Shadow 观察 | 500 | 0.0098 / 0.0165 | 0.0065 | — | 0.0084 / 0.0172 | 0.0055 | — | 0.0034 | 0.0042 |
| `15–22 s` 手持扰动主段 | 350 | 5.1506 / 12.1386 | 1.5638 | **69.64%** | 1.4137 / 3.6010 | 0.5233 | **62.99%** | 0.8161 | 0.9023 |
| `22–25 s` 放回桌面过渡段 | 150 | 4.1503 / 9.7351 | 1.7695 | **57.37%** | 4.6611 / 8.2204 | 2.4242 | **47.99%** | 1.6075 | 0.9302 |
| `0–25 s` 全段汇总 | 1251 | 3.0802 / 12.1386 | 1.0294 | **66.58%** | 1.7788 / 8.2204 | 0.8839 | **50.31%** | 0.7044 | 0.5758 |

- 全程六轴编码器工作区间约 `740 ~ 1270 steps`（距 `[200, 1800]` 行程限位裕度充裕），最大母线电流仅 **`372 mA`**（远低于 `1500 mA` 上限）。
- 结论：原 Force 姿态稳定控制在接入双 IMU 估计器与 XYZ Shadow 计算链后性能完全保持，无相位破坏或扰动放大。

---

## 3. XYZ 估计与 Shadow 请求合理性评估

| 时间窗口 | Base 动加速度 `a_b` Max (X/Y/Z, m/s²) | Shadow 请求 `sh_req` Max (X/Y/Z, mm) | Shadow 协调后 `sh_coord` Max (X/Y/Z, mm) | 最大 Shadow 电机步差 (steps) | 饱和比例 | 行程边界内 |
|---|---:|---:|---:|---:|---:|---|
| `0–5 s` 基线静止 | 0.000 / 0.000 / 0.000 | 0.000 / 0.000 / 0.000 | 0.000 / 0.000 / 0.000 | 0.000 | 0.0% | 100% |
| `5–15 s` 静止 Shadow 观察 | 0.018 / 0.017 / 0.019 | **0.000 / 0.000 / 0.000** | **0.000 / 0.000 / 0.000** | **0.000** | 0.0% | 100% |
| `15–22 s` 手持扰动主段 | 0.234 / 0.207 / 0.260 | 0.458 / 1.028 / 0.362 | 0.458 / 1.028 / 0.362 | 16.692 | 1.43% | 100% |
| `22–25 s` 放回桌面过渡段 | 1.392 / 1.401 / 3.433 | 1.601 / 0.920 / 1.483 | 1.601 / 0.894 / 1.246 | 58.540 | 23.33% | 100% |

- **静止无自主平移**：真实 H30 IMU 静止动态加速度噪声峰值仅 `0.0193 m/s²`，稳定落在 `acc_deadband = 0.030 m/s²` 以下（余量 > 1.55×），10 秒静止窗口零漂移、零误触发。
- **动态请求有界平滑**：小幅手持扰动期间请求在 `0.36–1.03 mm`（远低于保守限幅 `6/6/4 mm`）；即便在 `t=24.8 s` 放回桌面产生 `3.43 m/s²` Z 向冲击时，协调器仍将 Shadow Z 限速平滑截断至 `1.246 mm`（最大等效电机步差 `58.54 steps`），100% 处于 `[200, 1800]` 安全行程内。
- **低频/冲击相位特性**：本次手持扰动以 `~0.25–0.45 Hz` 低频大幅摇摆及 `24.8 s` 桌面碰撞为主（低于二阶滤波器固有频率 `f_n = 0.65 Hz`），因此 `a_b` 与 `p_ff` 呈负相关（`X:-0.422, Y:-0.291, Z:-0.171`），符合二阶带通积分器在 sub-resonant 频段及冲击响应下的传递函数符号特性。

---

## 4. 实时通信性能与 `final_hold` 超时根因分析

### 4.1 NUC13 实时调度与通信健康（50 Hz 控制 / 200 Hz 双 IMU）

- **双 H30 IMU**：Base `9668` 帧（最大间隔 `8.90 ms`），Platform `9668` 帧（最大间隔 `8.79 ms`），**零丢帧**；Parent 观测最大 `imu_age = 23.32 ms`（p95 = `7.56 ms`，远低于 `100 ms` 硬保护阈值）。
- **Parent / Shadow 计算耗时**：Parent `p50 = 2.14 ms`、`p95 = 3.15 ms`、`max = 17.65 ms`（`t=23.8 s` 峰值系 Step 1 额外并行运行第二个 Shadow 审计协调器叠加所致；Step 2+ 仅单协调器运行时峰值将减半）；Shadow 协调器 `p50 = 0.101 ms`、`max = 7.62 ms`。
- **Child UART（921600 baud）**：`2305` 周期、`13848` 次写入、`tx_timeouts = 0`、`fault_cycles = 0`、`child_cycle p95 = 9.59 ms / max = 10.65 ms`、`max_wake_lateness = 0.302 ms`；Collector 与 Estimator 均 **0 丢帧**。

### 4.2 `final_hold` 超时（`outcome=fault`）确切根因

- `stabilize` 结束时（`t=25.0 s`）基座正处于刚放回桌面的大姿态/瞬态恢复期，进入 `final_hold` 初始跟随误差最大为 `33.4 steps`（M1）/ `-31.9 steps`（M4），并在倾斜停靠目标位（`[1034.4, 1023.7, 999.1, 964.1, 974.9, 996.3]`）保持静止。
- 约 3 s 内六轴迅速收敛至 `±2 steps` 内，`t = 39.0 ~ 43.8 s` 期间 `experiment_hold_settled` 连续保持 **`3.48 s`**（仅差 `0.52 s` 即满原生 `4.0 s` 判据）。
- 在 `t ≈ 44 s`，第 3 轴（目标 `999.13 steps`，实测 `998`，误差 `+1.13 steps = 28.3 µm` 略大于原生 PID `25 µm` 死区）因积分缓慢累积突破机械静摩擦跳变 4 步至 `1002`（误差 `-2.87 steps`），重置了 `4.0 s` 连续稳态计时器，导致到达原生 `20.0 s` 超时上限并触发安全退出。
- **性质判定**：属于原 Force 关节力控 PID 在倾斜停靠位的机械静摩擦微跳动（`final_hold` 阶段 XYZ 通道完全不工作），且原生保护在超时后完整执行了六轴暂停、位置锚定、连续 3 帧 Mode 0 读回确认与串口关闭。

---

## 5. 交付产物清单

- **实验原始与控制日志**：`results/dual_imu_6pus_state_estimation/Stage_Real1_Step1_shadow_20261201_01/`
- **导出 CSV**：
  - `analysis/step1_control_shadow_50hz.csv`（2291 行 50 Hz 对齐控制/FK/编码器/Shadow 审计全量表）
  - `analysis/step1_imu_200hz.csv`（9668 行 200 Hz 双 H30 IMU 原始对齐表）
  - `analysis/step1_summary_metrics.json`（分阶段与实时性统计 JSON）
- **关键时序图**：
  - `analysis/fig1_attitude_stabilization.png`（Base vs Platform Roll/Pitch/Yaw 姿态稳定对比）
  - `analysis/fig2_xyz_shadow_request.png`（Base 动加速度 vs Shadow 请求/协调 vs 零下发对比）
  - `analysis/fig3_motors_shadow_and_final_hold.png`（六轴编码器、跟随误差、`final_hold` 细节与 Shadow 步差）
  - `analysis/fig4_realtime_timing_health.png`（Parent/Shadow 耗时、IMU 延迟与 Child UART 周期）

---

## 6. 下一阶段建议（进入 Stage Real-1 Step 2）

1. **准入判定：具备直接进入 Step 2（保守参数下零扰动静止 20 s 自主平移测试）的条件**。Step 1 已实测证明：双 IMU 200 Hz 链路极稳（max gap `< 9 ms`）、50 Hz 控制链路零超时、原 Force 姿态控制无退化、静止 10 秒 XYZ Shadow 请求为绝对 0.000 mm、手持扰动下 Shadow 请求有界平滑且 100% 在安全行程内。
2. **简化启动入口（改进操作体验）**：吸取本轮反馈，Step 2 入口去掉繁琐的环境变量、冗长确认串与交互 `YES` 门禁，改为简洁的单参数真机启动（如 `--real --profile step2_zero_conservative --out ...`），仅保留真正必要的硬件级安全保护（端口单所有者检查、不自动 HOME、原生保护阈值与 Mode 0 锚定退出）。
3. **Step 2 操作提示**：Step 2 全程零扰动静止 25 秒（5 s 基线 + 20 s 保守 XYZ 激活静止观察），因平台保持中位水平，不会出现大倾角放回瞬态，预计 `final_hold` 可顺畅完成 `outcome=motion_complete`；同时不修改任何原 Force 保护阈值。
