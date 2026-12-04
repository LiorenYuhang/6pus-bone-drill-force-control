# CCSV-Online-2.2 A08 只读 Shadow

2026-12-02 · NUC13ANKi5 · ROS 2 Jazzy

**A08 节点、独立 50 Hz 消费观察器、采集与比较脚本已完成。真实 50 Hz 可用性和相对运动收益仍待两组现场数据验证。** 本轮只做 ROS 图发现和隔离 Mock。检查时，当前 DDS 域未发现三路真实发布者。  
[ROS 图快照](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/live_graph_readonly.json)

## 接入和判读

| 输入 | 类型 | 实际发布代码与 QoS |
|---|---|---|
| `/pus6/imu_base/data` | `sensor_msgs/msg/Imu` | H30 Base，SensorDataQoS |
| `/pus6/imu_platform/data` | `sensor_msgs/msg/Imu` | H30 Platform，SensorDataQoS |
| `/pus6/joint_feedback/timed` | `pus6_msgs/msg/TimedJointFeedback` | J14 Feedback Bridge，SensorDataQoS，现场只采纳 `SOURCE_HARDWARE` |

输入保持 Best Effort、Volatile、Keep Last 5。IMU 来源用原 ROS header 身份和同一 NUC 的单调时钟映射，编码器使用六轴主机 RX 完成时刻。A08 直接复用 A07.2 估计器和原标定，处理收到的约 200 Hz 双 IMU 及约 50 Hz 异步反馈。10 ms Watchdog 同时用于发布有变化的最新快照，唯一应用发布话题为 `/pus6/ccsv_shadow_v22/state`，类型 `std_msgs/msg/String`，Best Effort、深度 1。该话题只供 Shadow 观察。

独立观察器用单调时钟每 20 ms 读取最新实收快照。消费时按原 25 ms 的 IMU 源龄和 150 ms 的最旧编码器轴龄检查。结果分别保存实际观察回调、固定计划网格的可用率、状态年龄和每个快照的来源时间戳。漏执行的观察周期仍在计划分母中。若提供现有 Force 周期日志，还会把独立收到的快照对齐到已记录的 Force 周期起点，作为可用性观测。

三法共用锚点和状态时刻。Encoder CV 用编码器几何匀速预测。Dual Gyro 用相同平移和双陀螺相对旋转。CCSV 使用实际 A07.2 融合结果。逐轴只与同一锚点后首批反馈配对，预测必须在该轴 RX 前已被消费。每个目标轴只取最后一条满足条件的同锚点预测，三法使用完全相同的样本。另对独立收到的快照计算覆盖，区分固定 50 Hz 相位和融合本身。滑块域 RMSE 表示短时闭链预测一致性，外部 Cartesian 位姿真值仍需独立量测。  
[H30 发布端](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/h30_imu/src/h30_imu_node.cpp:47) · [反馈 Bridge](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_feedback_bridge.py:85) · [前一阶段证据](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_1_next_report_20261202.md)

## NUC 隔离软件验证

| Mock 场景 | 50 Hz 观察有效周期 | 状态龄 P50 / P95 / P99 (ms) |
|---|---:|---:|
| 静止，60 s | 3,000 / 3,000 | 10.23 / 10.38 / 10.43 |
| Z/yaw 扰动，60 s | 2,999 / 3,000 | 5.13 / 5.30 / 10.19 |
| Platform IMU 与编码器各断流 1 s，14 s 窗 | 604 / 700 | 5.59 / 5.81 / 10.63 |

两个 60 s 组的预定网格与实际有效周期计数相同，记录器零丢失。扰动组有 1 个周期触发 IMU 源龄拒绝。断流后首次有效 50 Hz 消费，分别距 Platform 和编码器恢复发送 **21.71 ms** 和 **59.16 ms**。静止模拟的三方法位置漂移均在数值精度范围，实体平台漂移尚未测量。

扰动组同样本 **17,988** 个目标轴，Encoder CV、Dual Gyro、CCSV 的 RMSE 为 **97.89、97.84、97.16 µm**。CCSV 较前两者低 **0.75% 和 0.70%**。静止 Mock 的 50 Hz 相位只覆盖每批较晚到达的三轴，共 8,979 个轴。独立快照补充比较覆盖六轴、17,994 个轴。各子集独立报告覆盖和分轴数。Mock 的 Shadow 估计器占单逻辑 CPU 约 40–41%，观察器约 7–8%。原 Force 进程 CPU 与调度影响为 **UNAVAILABLE**，本轮无控制进程参与。

冻结核心 **25/25**，完整软件回归 **56/56**。首次 Mock 启动发现 ROS 固定长数组元素需转为 Python 整数后再用严格 JSON 发布，已修复并复测。全程硬件写入 **0**。未打开物理串口，未发送电机、HOME 或模式命令。  
[静止原始消费 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/static/analysis_final/cycles.csv) · [扰动配对原始 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/disturbance/analysis_final/paired_samples.csv) · [扰动完整统计](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/disturbance/analysis_final/summary.json) · [断流恢复](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/fault_final/mock_recovery.json) · [冻结核心](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/frozen_core.json) · [软件回归](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_2_a08_verified_20261202/pytest_completed.log)

## 现场手动命令

在已运行现有数据链路的同一 NUC 与 DDS 域操作。先看三路真实发布者，再顺序做静止、扰动两组。每组在 `A08 measurement active` 出现后计时约 60 秒。扰动由现场人员按已有获准操作执行。脚本只启动 Shadow 和观察器。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
root="results/dual_imu_6pus_state_estimation/ccsv_a08_live_$(date +%Y%m%d_%H%M%S)"

bone_ws/scripts/start_ccsv_a08_shadow.sh --inspect
bone_ws/scripts/start_ccsv_a08_shadow.sh --scenario static --out "$root/static"
bone_ws/scripts/start_ccsv_a08_shadow.sh --scenario disturbance --out "$root/disturbance"
```

若已确认 CPU 2 和 4 可分配给 Shadow，可加 `--estimator-cpu 2 --observer-cpu 4`。要评估原控制进程影响，在两组命令中加 `--control-pid force=实际PID --control-pid uart=实际PID --control-trace /实际路径/child_perf_cycles.jsonl`，并在原系统已有的同工况下采集。工具默认先采 15 秒控制进程基线，再启动 Shadow。进程 CPU、上下文切换和可观测调度信息来自只读 `/proc`。给出既有控制日志后可独立复算周期间隔、执行耗时和当时的状态可用率。若控制日志在该进程自行退出后才写全，可对相同采集目录补分析，输出选新目录。

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a08/analyze.py \
  "$root/static" --out "$root/static/reanalysis" --control-trace /实际路径/child_perf_cycles.jsonl
```

每组保留快照、原始六轴反馈、每周期实际实收与状态年龄、计划网格 CSV、配对样本、进程采样和 `analysis/summary.json`。新增源代码集中在 `ccsv_online_v2_2_a08/`，启动脚本位于 `bone_ws/scripts/`。原 Force 控制器、A07.2 和历史实验数据未修改。真实数据结果成立后再安排单轴补偿验证。  
[启动脚本](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/scripts/start_ccsv_a08_shadow.sh) · [Shadow 和消费观察器](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a08/shadow.py) · [分析入口](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a08/analyze.py) · [Mock 测试入口](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a08/mock_trial.py)
