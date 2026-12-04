# A08.3 NUC13 组合动态真机 Shadow 实验

**2026 年 12 月 3 日。最后一次重采记录到明确的多轴运动，但原 Force 的零平移输出保护触发，OFF / ON / OFF 提前结束。** 前两次按操作者要求排除，数据保留，本文统计只使用最后一次重采。

## 真机启动与停止

复用 A08.2 的 ROS 2 Jazzy、DDS Domain 0、Fast DDS、双 H30、原六轴 UART Child 和 Force 参数。原 Real‑1 时长边界内安排 4 秒 OFF、14 秒 ON、4 秒 OFF，暖机不计入统计。实收 OFF 前 4 秒和 ON 7.362 秒，共 200 / 368 个真实 Force 周期。ON 开始后 2.046 秒，桌面收到开始扰动提示。保护在提示后 5.315 秒触发，结束提示改为提前停止提示，OFF 后与静止恢复段均缺测。提示时间是桌面调用时标，实际运动起点用编码器另外核查。

原 Force 触发 `HARD SHADOW VIOLATION`。协调后的待下发参考平移偏离初始位置 **1.111×10⁻⁷ m（0.111 µm）**。原 Real‑1 校验在 `plan.target()` 返回前抛出，Parent 尚未调用该周期的参考发布函数。偏离量来自软件计算的候选参考。原停机流程已观察确认六轴 Mode 0、串口关闭，无需独立停机，UART 写入超时计数为 0。未绕过保护或再次启动。Shadow 无硬件写入，未接入控制、未执行 HOME 或主动补偿。[原 Force 故障日志](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/force/control/parent_fault.json) · [停机确认](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/force/control/force_shutdown.json) · [原零平移校验](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_real1/step1_shadow_plan.py#L47)

## 可观测运动与权重

提示前各执行器编码器的峰峰值为 **25 / 25 / 0 / 0 / 0 / 25 µm**，提示后至故障前为 **6.925 / 5.475 / 4.650 / 6.750 / 5.275 / 4.525 mm**。Base 和 Platform 原始陀螺模长峰值分别由约 **0.0040 / 0.0045 rad/s** 升到 **0.303 / 0.494 rad/s**。两路 IMU 与六轴测量均记录到实际运动。编码器随姿态和平移共同变化，现场缺少独立位姿真值，无法单独确认真实平移幅值或空间位姿误差。

提示前 102 个有效 Force 周期的 `w_trans` 全为 0。提示后至保护触发的 266 个有效周期中，69 个（25.9%）的 `w_trans>0`，P95 为 0.779，最大为 1.0。融合输出的 XYZ 相对平移峰峰值为 1.166 / 1.721 / 0.107 mm，输出相对初始转角最大约 11.46°。这些量来自估计。图中阴影表示提示后的可观测窗口，虚线表示额外核查出的持续多轴运动起点。

## 同样本滑块预测

主评分使用实际 Force 入口。同一目标批次、同轴、同一次已记录快照用于三种方法。每个样本严格要求状态戳不晚于读取时刻，且读取早于该轴反馈完成时刻。窗口划分只决定某一已评分样本的归组。按提示后总窗计算主动态分数，另外提供一组按实测运动开始切分的核查。实测起点定义为至少两轴超过提示前各自编码器范围再外扩两档、并持续三个批次时的第一个批次末轴接收时刻。这只用于解释分析，原评分及估计器阈值保持原样。持续运动于 ON 开始后 **4.707 秒** 被检测到，在故障前提供 **2.655 秒** 数据。

| 区间 | 共同比较轴 / 非故障轴 | Encoder CV RMSE | Dual Gyro RMSE | CCSV RMSE |
|---|---:|---:|---:|---:|
| 提示前静止（2.046 s） | 558 / 616（90.58%） | 3.404 µm | 3.333 µm | **3.243 µm** |
| 提示后至保护触发（5.315 s） | 1,398 / 1,592（87.81%） | 34.793 µm | **32.464 µm** | 32.565 µm |
| 持续多轴运动子段（2.655 s） | 698 / 794（87.91%） | 48.942 µm | **45.690 µm** | 45.834 µm |

| 持续多轴运动子段 | RMSE（µm） | MAE（µm） | Bias（µm） | P95 绝对误差（µm） |
|---|---:|---:|---:|---:|
| Encoder CV | 48.942 | 36.722 | +0.725 | 96.233 |
| Dual Gyro | 45.690 | 34.660 | +0.654 | 90.227 |
| CCSV | 45.834 | 34.802 | +0.716 | 90.292 |

持续运动时，CCSV 的总体 RMSE 相对 Encoder CV **降低 6.35%**，相对 Dual Gyro **高 0.32%**，六轴 RMSE 均略高于 Dual Gyro。提示后、平移权重为正的 360 个共同轴，CCSV 与 Dual Gyro RMSE 为 44.663 / 44.547 µm。该子集可用于核对权重与误差的对应关系，缺少量测证明可将其归因为加速度融合本身。[分轴与分段指标](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/a083_final/segmented_scores.csv)

## Force 实时性及结论

截至保护触发，**368 / 368（100%）** 个 ON 周期状态有效，Force 无序号缺口。状态龄 P50 / P95 / P99 **3.706 / 13.719 / 13.901 ms**，快照读取耗时 P99 **9.04 µs**。OFF 前 / ON 的周期频率 **49.9978 / 49.9991 Hz**，执行耗时 P99 **10.675 / 11.246 ms**，周期间隔 P99 **20.166 / 20.205 ms**。ON 期间包含真实扰动，OFF 基线静止且缺少 OFF 后，因此 0.570 ms 的耗时差无法单独归因于 Shadow。

- 已观测到实际多轴运动和 `w_trans` 动态激活。短记录支持 CCSV 相对 Encoder CV 的滑块预测收益，未显示相对 Dual Gyro 的改善。
- **当前证据不足以进入单轴主动补偿。** 原零平移保护中止了完整对照。应先在离线回放中定位原协调参考为何偏离固定平移，再在保留保护时补齐只读动态对照。
- 新增候选文件仅为 `ccsv_online_v2_2_a083/run_a083.py`、`analyze_a083.py` 和本报告。沿用 A08.2 的运行、采集和原评分接口。控制、融合、标定、权重和保护参数保留。前两次重采记录未删除。

## 数据与复现

[原始 IMU、编码器和观察周期](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/observer/) · [真实 Force 周期 JSONL](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/force/control/a082_force_cycles.jsonl) · [提示时标](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/disturbance_cues.jsonl) · [共同样本 CSV](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/a083_final/segmented_causal_pairs.csv) · [完整统计 JSON](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/a083_final/summary.json)

[分轴 RMSE 图](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/a083_final/rmse_by_segment_and_axis.png) · [实际运动与权重图](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/a083_final/observed_motion_and_weights.png) · [周期耗时、状态龄和有效性图](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/a083_final/force_timing_age_and_validity.png)

以下为本次采集命令记录与可独立复算的分析命令。当前只执行离线复算。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
stage=agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a083
raw=results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023

# 原采集命令记录。保护触发后本轮已停止。
# PUS6_REAL1_STEP1_AUTH=REAL1_STEP1_SHADOW_AUTHORIZED \
#   python3 "$stage/run_a083.py" --out /新采集目录

PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 \
  "$stage/analyze_a083.py" "$raw" --out "$raw/a083_reanalysis"
```
