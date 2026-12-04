# A08.1 Force 周期对齐与小扰动试验

## 对齐点和测量边界

Stage Real1 使用 Mode 3 子进程里的真实关节 PID 周期。入口由 `mode3_process_child.py` 的 `cycle()` 在 `time.monotonic_ns()` 取戳，随后读取已接受参考，取上一次反馈的六轴位置和逐轴接收时间，再调用 `self.pid.update()`。现有 `child_perf_cycles.jsonl` 的 `cycle_start_ns` 来自该入口，`cycle_end_ns` 记录到本周期 PID、输出与反馈处理之后。现有 `tracking.jsonl` 也带 `target_timestamp_ns`、`cycle_ms`、反馈与周期序号。选用 `child_perf_cycles.jsonl` 可避免跟踪桥漏掉已完整执行的控制周期。原 PID 调用没有单独的入口时间戳，A08.1 采用更保守的周期入口作为可用边界。原 Force 继续消费原有反馈。

历史 A08 的发布图只证明双 IMU、编码器和 Shadow 的话题存在，无法辨别当时是哪个 Force 启动入口在运行。本工具支持有上述 PID 周期记录的 Mode 3 Force 链路。若现场执行的是其他启动入口，需提供同语义的真实周期日志，驱动节拍、参考发布时刻和 ROS 反馈订阅时刻无法代替 PID 周期入口。

A08.1 在独立观察进程中记录 Base 与 Platform 的 ROS 原始三轴角速度、线加速度、原始 Header 时间、帧名和主机单调接收时间。A08 发布端、估计器、Force、UART 和运动输出均使用原有实现。采集器单独运行，结束时用日志按真实 Force 周期入口查找当时独立订阅者已经收到的最新快照。输出表示该时刻 Shadow 可用的状态，上游 PID 没有接入 CCSV。

## 在 NUC 采集

等待操作者按原有流程建立同一工况的 Force 链路，使用**本次正在运行**的 `control/child_perf_cycles.jsonl`。工具仅启动 Shadow 及订阅记录进程，无需给 Force 进程发送信号。控制日志应覆盖打开 Shadow 前、Shadow 稳定观测窗和关闭 Shadow 后。默认每场为 15 秒关、5 秒预热、60 秒观测、15 秒关，另有发现与进程退出开销。两个 Off 窗保持与 On 窗一致的工况，静止组用于主要的开关负载对比。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
root="results/dual_imu_6pus_state_estimation/ccsv_a081_live_$(date +%Y%m%d_%H%M%S)"
trace=/实际本次Force运行目录/control/child_perf_cycles.jsonl

bone_ws/scripts/start_ccsv_a081_shadow.sh \
  --scenario static --force-trace "$trace" --out "$root/static"

# 扰动组如使用另一次 Force 运行，取该次自己的控制日志路径。
bone_ws/scripts/start_ccsv_a081_shadow.sh \
  --scenario disturbance --force-trace "$trace" --out "$root/disturbance"
```

脚本提示 `A08.1 measurement active` 时进入采集窗，分析时间零点以 `observer/health.json` 中的实际测量起点为准。日志还在写入时可在控制器按原流程结束后补算，输出写到新目录。重复 `--dynamic` 可将人工事件的记录时间按实际起止标记为动态段，单位为相对采集起点的秒。

```bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a081/analyze_a081.py \
  "$root/disturbance" --force-trace "$trace" --out "$root/disturbance/reanalysis" \
  --dynamic 12:15 --dynamic 24:27 --dynamic 36:39 --dynamic 48:51
```

`force_aligned_cycles.csv` 给出真实周期起止、快照状态戳与接收戳、状态序号、年龄、有效性、六轴预测值和目标轴到达时间。六轴预测共享状态戳。各轴预测提前量按该轴实际接收时间单独计算。`next_axis_*` 是事后核查，含已经晚于目标的行。`target_axis_*` 只标识通过评分的样本。三个场景各用同一场景内的共同目标轴对 Encoder CV、Dual Gyro、CCSV 计算 RMSE、MAE、Bias 和 P95。覆盖率分母为窗内有有效接收戳的非故障目标轴。保留此前一批锚点及 `consume_ns < target_axis_rx_ns` 规则。若真实 Force 日志未覆盖当前窗，标记不可用。分别输出关闭前、打开时和关闭后的周期耗时、间隙和周期数。应同时检查三个窗的首尾覆盖，避免将不完整 Force 日志视作完整运行。

## 单轴人工扰动设计

选择 **Base 坐标 Y** 方向，在已批准的工况和操作幅度内，由现场操作者使用已有合规扰动夹具或外部指示表做单方向的人工扰动。保持原 Force 控制配置，避免把手伸入运动机构。一个 60 秒观测窗先静置 10 秒，再做两组交替方向的轻推与释放。每次采用相同的起始位置、方向约束和加载节奏，中间留出回到静态基线的时间。记录各段起止及正负方向，分析用实际标记。若有外部位移表，记录方向、最大相对位移和回位，用来核对扰动方向。它不参与 CCSV 或主评分。

- 对每轴用同姿态静止记录的段前中位数和整段峰峰编码器范围作为本轴参照。每档为 25 µm。一次持续变化至少跨两档，并超过相同轴静止组的峰峰范围，作为可分辨编码器位移的证据。例如若静止范围仍和 A08 一样，第 1–5 轴需达到 50 µm，第 6 轴需超过 50 µm。
- 用短段中位数确认变化持续存在，使用同轴重复事件和反向事件检查符号与回位。单个跳档不计为确认事件。此判据仅用于解释实验激励，评分器仍保留原有样本与阈值。
- 将双 IMU 的原始曲线分别与动作起止和轴接收时间对齐。IMU 的一致性证据取重复事件相对于各自静止噪声的变化。若运动量低于编码器可辨范围、没有足够的真实 Force 因果对或收益只见于快照到达分支，报告该限制。

## 当前证据

12 月 1 日真实 Stage Real1 Step 3 的原始 `child_perf_cycles.jsonl` 有 2,303 个无序号缺口的周期，首尾频率 50.000 Hz，周期执行耗时 P50 6.847 ms、P99 10.200 ms，周期间隔 P99 20.101 ms。该日志与 12 月 2 日 A08 两场测量窗不重叠，无法据此补算同步的可用率、覆盖率、状态龄或开关代价。

| A08 历史采集和复算 | 静止 | 扰动 |
|---|---:|---:|
| 独立 50 Hz 可用率 | 98.90% | 99.37% |
| 独立 50 Hz 有效状态龄 P50 / P99（ms） | 12.06 / 20.08 | 14.49 / 14.77 |
| 独立 50 Hz 预测覆盖率 | 27.26%（4,905） | 0% |
| 快照到达预测覆盖率 | 81.03%（14,582） | 65.81%（11,845） |
| 独立 50 Hz 同样本 RMSE（µm，CV / Gyro / CCSV） | 13.507 / 13.331 / 13.097 | 无因果样本 |
| 快照到达同样本 RMSE（µm，CV / Gyro / CCSV） | 9.198 / 8.998 / 8.727 | 10.532 / 10.297 / 9.993 |
| 实际 Force 入口对齐与 Shadow 开关耗时比较 | 不可用 | 不可用 |

历史 A08 扰动幅度与静止组接近，且两场没有同步的真实 Force PID 周期记录。主动单轴补偿结论仍需本阶段的同步只读采集。

软件侧已通过原 A08 的 4 项定向回归。隔离 ROS 2 运行 8 秒使用私有话题、模拟传感器和模拟 Force 时戳，独立收到两路各 1,600 个原始 IMU 样本。模拟 Force 入口 400 周期、399 个可用，保留 2,322 个共同轴，所有评分行通过严格因果复核，Shadow 写硬件计数为 0。该结果验证采集和计算路径。[软件复算数据](../results/dual_imu_6pus_state_estimation/ccsv_a081_software_9exdu9/isolated/dynamic_check/summary.json)
