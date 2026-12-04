# A08.1 NUC13 静止姿态只读实测

2026 年 12 月 2 日 23:59（北京时间）启动，跨午夜完成 60 秒观测。主机为 `lyapunov-NUC13ANKi5`，ROS 2 Jazzy，DDS Domain 0，Fast DDS。本次使用真实 H30 与六轴电机状态反馈、现有 CCSV Shadow 估计与独立观察器。未施加扰动。真实 Force 周期同步部分未执行。

## 启动方式与 Force 阻塞

启动前确认三个持久串口路径存在且空闲，ROS 图中没有对应的重复发布者。双 H30 使用 E0 既有启动参数，反馈使用 E0 既有 10 Hz `read_only_feedback`。采集前每个输入话题均有一个发布者，独立订阅确认收到真实编码器来源和逐轴时间戳。

| 进程 | PID | 现场角色 |
|---|---:|---|
| Base H30 | 906280 | `ttyACM0` |
| Platform H30 | 906281 | `ttyACM1` |
| 六轴只读反馈 | 906315 | `ttyUSB0` 的唯一所有者 |
| A08.1 启动脚本 | 906336 | 仅管理 Shadow 与观察器 |
| A08.1 观察器 | 906350 | 原始 IMU、快照、编码器与 50 Hz 周期记录 |
| CCSV Shadow 估计器 | 906351 | 原有估计和状态话题 |

既有 Stage Real‑1 Step 1 在实机入口检查现场急停、行程居中等确认。其稳定段最长 30 秒、基线最长 10 秒，无法提供本实验的 60 秒连续 Force 窗及两侧 Off 窗。其 Mode 3 入口会将保持力交接给电机，逐轴模式切换后的 6 步位移检查只能事后发现超限，无法从系统时间戳或空闲串口确认当前现场机械条件。通用 Force 入口在默认配置下也不启用本次要求的 `child_perf_cycles.jsonl`。本次未启动真实 Force 进程，未改入口、时长上限、PID/LADRC 或安全参数。输出中的 Force 统计标为 `UNAVAILABLE`。[Real‑1 入口](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_real1/run_real1_step1.py#L129) · [原模式交接](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py#L146)

结束时本次启动的进程全部正常退出，三处串口已释放。驱动审计记录 `0x30` 状态查询 4,680 次，寄存器写入计数为 **0**，关闭后的累积写入计数仍为 **0**。无 HOME、运动命令、模式切换或主动补偿。

## 接收与状态新鲜度

| 60 秒窗口 | 实收数量 | 实收频率 | 收包间隙 P99 |
|---|---:|---:|---:|
| Base H30 | 12,000 | 200.003 Hz | 6.691 ms |
| Platform H30 | 12,001 | 200.007 Hz | 6.703 ms |
| 六轴反馈 | 600 批 | 10.000 Hz | 102.360 ms |

各轴各有 600 条反馈，编码器批次中无记录故障。两路陀螺与加速度三轴均可用，记录器无写入丢弃。窗内快照引用的 5,943 个 Base、5,942 个 Platform IMU 来源 ID 均在独立 IMU 记录中找到对应 Header。

独立 50 Hz 观察器完成 3,000 个周期，**2,998 个有效（99.93%）**，两个无效周期均由现有 IMU 新鲜度检查识别。有效状态龄 **P50 2.682 ms、P95 12.714 ms、P99 13.045 ms，最大 18.261 ms**。快照收到即读时的状态龄 P50 / P95 / P99 为 1.250 / 6.932 / 8.526 ms。以上两项使用各自实际读取时间。真实 Force 周期的入口、结束、状态年龄和 Shadow 开关闭合对照均无实测值。

## 静态误差

同样本评分保留上一批编码器锚点，并逐轴验证 `state_ns ≤ consume_ns < target_rx_ns < encoder_callback_ns`。两种读取场景均得到 **3,600 个共同评分轴、600 个目标批次**，覆盖率 100%。独立 50 Hz 读取的逐轴提前量中位数 9.195 ms，快照到达即读为 4.570 ms。读取方式分别评分。10 Hz 反馈的批间时序与 Force 的约 50 Hz 反馈不同，因此覆盖率不能外推到 Force。

| 独立 50 Hz 同样本滑块评分（µm） | RMSE | MAE | Bias | P95 绝对误差 |
|---|---:|---:|---:|---:|
| Encoder CV | 13.310 | 6.912 | +0.012 | 31.659 |
| Dual Gyro | 12.287 | 8.040 | +0.013 | 29.057 |
| CCSV | **10.938** | 7.227 | +0.009 | **25.592** |

CCSV 的 RMSE 比 Encoder CV 低 17.82%，比 Dual Gyro 低 10.98%。相对 Encoder CV，CCSV 的 MAE 高 0.315 µm。快照到达即读的 RMSE 依次为 13.751、12.515、10.958 µm。两套结果只反映这场只读静止工况的滑块预测。

| 独立 50 Hz 静态估计波动 | Encoder CV | Dual Gyro | CCSV |
|---|---:|---:|---:|
| 相对首秒平均平移的偏差 P95 | 119.02 µm | 119.02 µm | **99.27 µm** |
| 相对首帧旋转的偏差 P95 | 0.1831° | 0.1508° | **0.1386°** |

CCSV 末秒相对首秒的平均估计平移变化约为 `[-16.4, -35.4, -0.5] µm`。六轴实际读数峰峰值依次为 25、25、25、0、25、50 µm，均在 0–2 个编码器档位内。位姿波动来自估计输出，滑块评分使用真实编码器反馈，现场没有独立空间位姿真值。

本轮完成真实数据只读静止组，验证了独立 50 Hz 对 CCSV 的静态可用性，也观测到该工况下相对 Dual Gyro 的预测收益。原 Force 50 Hz 控制周期的可用性、开关负载及主动补偿条件仍需同步实测。未进入扰动或补偿阶段。

## 数据入口

- [实验目录](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/) · [原始 IMU、编码器、快照和观察周期](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/observer/) · [串口审计](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/driver/driver_report.json)
- [独立 50 Hz 配对 CSV](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/paired_independent_50hz.csv) · [快照收到即读配对 CSV](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/paired_snapshot_at_receipt.csv) · [分轴误差与可用性 JSON](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/summary.json) · [静态与时序诊断 JSON](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/static_diagnostics.json)
- [编码器曲线](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/encoder_static.png) · [双 IMU 原始曲线](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/raw_imu_static.png) · [位姿波动与状态龄](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/pose_age_static.png) · [三种方法分轴误差](../results/dual_imu_6pus_state_estimation/ccsv_a081_live_static_readonly_20261202_235908_385458/static/analysis/paired_rmse_static.png)
