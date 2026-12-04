# A08.2 NUC13 真机静止 Shadow 同步实验

2026 年 12 月 3 日 09:02（北京时间），在 NUC13ANKi5 上使用 ROS 2 Jazzy、DDS Domain 0 和 Fast DDS 完成静止 OFF / ON / OFF 对照。原 Real‑1 Step 1 的试验配置为 5 秒基线加 30 秒观察，本次取稳定段内 **4 秒 OFF、12 秒 ON、4 秒 OFF**，预热和过渡排除。保留原运行时长上限。全程无人工扰动，无 HOME、轨迹或 CCSV 主动补偿。

## 启动、采集与退出

A08.2 启动器现在直接使用 Real‑1 已有的免交互确认模式，停止重复询问急停、行程与现场条件。原启动软件检查、串口唯一所有者检查、模式交接回读、位移边界和故障停机继续生效。

第一次运行启动了两路 IMU，但 UART Child 在串口初始化前因同名 Python 模块 `protocol` 导入失败。保留该次记录，候选改为按确切路径加载已有 CCSV 新鲜度判据，并在真实 Child 入口相同模块搜索条件下回归。修复后再次启动，六轴 Mode 3 均确认，原 Force 返回 `motion_complete`，确认 **六轴 Mode 0 恢复、串口关闭、记录完整**。原 Force 完成 2,364 个周期，包含该工况的正常保持控制与收尾。两路 Shadow 节点的硬件写入计数均为 0。运行结束后无本次串口所有者留存。[首次启动错误](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090213_920610575/force/control/child_start_failure.jsonl) · [真机运行日志](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/force/experiment_report.json)

| 进程 | PID | 真机 ON 窗实收 |
|---|---:|---:|
| Base H30，`ttyACM0` | 996215 | 2,400 帧，199.983 Hz |
| Platform H30，`ttyACM1` | 996232 | 2,400 帧，200.020 Hz |
| 原 Force Parent | 996187 | 原 LADRC / 关节参考入口 |
| 原 Force UART Child，`ttyUSB0` | 996291 | 实际 Force 周期 50.000 Hz |
| 六轴反馈桥 | 996292 | 600 批，49.990 Hz，无编码器故障码 |
| CCSV Shadow / 独立观察器 | 996336 / 996337 | 独立 50 Hz 观察器记录 600 周期 |

## 真实 Force 周期与 Shadow 开销

各段均无 Force 周期序号缺口。周期工作耗时自实际周期入口计至异步日志入队前。周期间隔用相邻实际入口计算。旁路复制时间单独计量。

| 阶段 | 周期数 | 实际频率（Hz） | 工作耗时 P50 / P95 / P99 / 最大（ms） | 周期间隔 P99 / 最大（ms） |
|---|---:|---:|---:|---:|
| OFF 前 | 200 | 50.00024 | 7.813 / 10.736 / 11.228 / 11.433 | 20.116 / 20.139 |
| ON | 600 | 49.99993 | 7.728 / 10.616 / 11.137 / 13.161 | 20.202 / 20.271 |
| OFF 后 | 200 | 49.99852 | 7.525 / 10.400 / 10.773 / 10.898 | 20.135 / 20.239 |

快照复制耗时 **P50 4.25 µs、P95 6.35 µs、P99 10.57 µs**。ON 段工作耗时中位数和 P99 均落在两个 OFF 段之间。ON 段周期间隔 P99 比两个 OFF 段分别增加 0.087 ms、0.068 ms，最长单周期工作耗时 13.161 ms。短时此次试验未见持续控制退化，尾部小幅变化与较短的观测窗口一并保留。

## 状态可用性与预测覆盖

真实 Force 入口和独立观察器各有 **597 / 600 个有效周期（99.50%）**。真实 Force 的 3 次无效均由 25 ms IMU 源龄阈值拒绝，最长连续 2 周期。有效状态龄是周期入口减估计状态戳，和用于失效判断的 IMU 源龄分别计量。

| 读取位置 | 状态龄 P50 / P95 / P99 / 最大（ms） | 同样本覆盖率 |
|---|---:|---:|
| 真实 Force 入口 | 11.473 / 12.007 / 17.863 / 17.947 | 1,500 / 3,600（41.67%） |
| 独立 50 Hz 观察器 | 13.732 / 14.359 / 20.144 / 20.528 | 1,500 / 3,600（41.67%） |

以真实 Force 入口时刻查独立订阅记录，600 个周期的有效性结论全部一致，598 个指向同一快照。两种时序的最终 250 个目标批次、1,500 个目标轴及预测状态相同，逐轴预测提前量中位数分别为 4.719 ms 和 2.461 ms。真实 Force 分支中 762 个目标轴无前一锚点上的有效预测，1,338 个目标轴在 Force 读取前已收到。仅对通过原逐轴因果检查的 1,500 个轴计算下面的误差。覆盖率与状态可用率是两个独立指标。

## 三种方法的共同样本评分

| 方法 | 总体 RMSE（µm） | MAE（µm） | Bias（µm） | P95 绝对误差（µm） |
|---|---:|---:|---:|---:|
| Encoder CV | 7.952 | 3.321 | −0.153 | 21.904 |
| Dual Gyro | 7.865 | 3.458 | −0.154 | 21.474 |
| CCSV | **7.771** | 3.410 | −0.144 | **20.895** |

| 轴 | 共同轴样本 | Encoder CV RMSE（µm） | Dual Gyro RMSE（µm） | CCSV RMSE（µm） |
|---|---:|---:|---:|---:|
| 1 | 250 | 13.015 | 12.883 | 12.734 |
| 2 | 250 | 7.788 | 7.705 | 7.606 |
| 3 | 250 | 0.000 | 0.360 | 0.360 |
| 4 | 250 | 0.000 | 0.371 | 0.371 |
| 5 | 250 | 6.217 | 6.115 | 6.026 |
| 6 | 250 | 10.523 | 10.397 | 10.283 |

CCSV 的总体 RMSE 比 Encoder CV 低 **2.28%**，比 Dual Gyro 低 **1.19%**。轴 3、4 的编码器在 ON 窗停留于单一码位，Encoder CV 在这两轴的误差更小。CCSV 的总体 MAE 比 Encoder CV 高约 0.088 µm。有效快照的 `w_trans` 均为 0，本次静止数据无法评价双加速度计的动态平移收益。滑块预测误差按编码器观测计算。

## 结论与复现

- 本次 12 秒真机 ON 窗支持 CCSV 在实际 Force 50 Hz 周期入口旁路使用。连续无效最长 40 ms 量级，因果评分覆盖率 41.67%。
- CCSV 本场总体 RMSE 有小幅收益。一次短静止会话无法推断重复性、动态收益或长时表现。
- 本场无周期丢失或持续工作耗时上升，ON 段周期尾部抖动略高。可以计划下一次**只读动态**验证，继续保留逐轴因果口径及原 Force 保护。未进入主动补偿。
- 复现入口为 `bone_ws/scripts/start_ccsv_a082_force_shadow.sh`，已有 Real‑1 会话授权沿用。A08.2 不再需要交互确认选项。离线程序为 `agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a082/analyze_a082.py`，传入本次结果目录及新的 `--out` 目录即可重算。
- 本轮修改仅在 A08.2 候选的 `run_a082.py`、周期适配器 `overlay/pus6_force_control/mode3_process_child.py` 和 `test_a082.py`。原算法、标定、Force 控制源码及历史实验数据保留。

[Force 原始周期日志](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/force/control/a082_force_cycles.jsonl) · [原生 Force 耗时日志](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/force/control/child_perf_cycles.jsonl) · [IMU、反馈与独立观察器原始日志](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/observer/)

[OFF/ON/OFF CSV](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/analysis/force_off_on_off.csv) · [真实 Force 配对 CSV](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/analysis/paired_force_cycle_start.csv) · [分轴与状态统计](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/analysis/summary.json) · [周期、耗时和状态年龄图](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/analysis/force_timing_and_age.png) · [总体与分轴 RMSE 图](../results/dual_imu_6pus_state_estimation/ccsv_a082_live_20261203_090255_688075191/analysis/paired_rmse.png)
