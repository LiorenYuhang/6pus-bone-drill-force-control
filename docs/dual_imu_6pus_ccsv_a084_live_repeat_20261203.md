# A08.4 重采真机验证

2026 年 12 月 3 日 09:52，北京时间，NUC13，原 Real‑1 参数。双 H30、六轴原 Force、A08.4 固定 XYZ 候选和 CCSV 只读旁路采用原入口启动。**完成 4 秒 OFF / 14 秒 ON / 4 秒 OFF 数据窗。零平移保护通过真机动态路径。退出收尾阶段触发原静稳超时，并确认六轴恢复 Mode 0。**

## 初始化保护与零平移核查

原初始化检查在 `LiveSource.task()`。进入稳定控制时，它要求已有 Stage G 输出的六轴机械状态，同时检查时效和质量。该状态供姿态协调、机械几何与影子平移计算使用。上次失败发生在首帧机械状态尚未建立时。本次启动状态如期到达，使用原检查完整进入稳定阶段。本轮未删改任何初始化、急停、行程或故障停机检查。[原初始化检查](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/run_real.py#L33)

检查真实 Parent 的 2,818 条已记录参考，初始化、稳定、runout 和最终保持阶段的 XYZ 最大偏差均为 **0 m**。稳定段 1,750 条参考中有 **11 次**进入 A08.3 曾触发故障的 G2.2 回退分支。这些参考同样保持初始 XYZ。这里验证的是待下发的参考约束，平台实际位置受扰动和闭链响应影响，需用编码器与 IMU 观察。[参考核查 JSON](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/motion_timing/summary.json)

## 真机采集与控制周期

双 H30 在 ON 窗各收到 2,800 帧，Base / Platform 实收 **199.996 / 200.014 Hz**。六轴反馈 700 批，实收 **49.997 Hz**。Force 在 ON 窗以 **50.000 Hz** 完成 700 周期，无序号缺口，其中 **699 个有效（99.86%）**。唯一无效周期由原 IMU 源龄条件识别。有效状态龄 P50 / P95 / P99 **7.560 / 12.060 / 17.715 ms**，快照读取耗时 P99 **8.273 µs**。

| 阶段 | 周期数 | 频率（Hz） | 工作耗时 P50 / P99（ms） | 周期间隔 P99（ms） |
|---|---:|---:|---:|---:|
| OFF 前 | 201 | 50.000 | 7.098 / 10.313 | 20.270 |
| ON | 700 | 50.000 | 7.654 / 10.927 | 20.275 |
| OFF 后 | 201 | 50.002 | 7.060 / 9.996 | 20.225 |

ON 段工作耗时 P99 较两侧分别高 0.614 ms 和 0.931 ms，周期间隔 P99 变化小，无周期缺口。现场运动跨过 ON 与 OFF 后的分界，三段工况不同，无法仅用此差值估计 Shadow 的独立影响。[完整时间序列](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/analysis/force_timing_and_age.png) · [原始三阶段 CSV](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/analysis/force_off_on_off.csv)

## 提示时刻、实测运动与预测

提示时间记录到统一单调时钟。可辨别的持续多轴运动在 ON 开始后 **13.135 秒**出现，晚于停止提示 **1.097 秒**，在 ON 窗内只留下 **0.865 秒**。实际起点沿用基于静态范围、至少两轴和连续三批反馈的核查，未修改因果规则。提示区间的成绩单独保存，不能当成整段真实动态成绩。停止提示之后到 ON 结束仍有显著运动，Shadow 没有可评分的静止恢复段。

| 真实 Force 周期同样本 | 共同比较轴 | Encoder CV RMSE | Dual Gyro RMSE | CCSV RMSE |
|---|---:|---:|---:|---:|
| 全 ON 窗 | 3,558 / 4,200（84.71%） | 15.821 µm | 15.297 µm | 15.305 µm |
| 持续多轴运动子段 | 248 / 260（95.38%） | 55.938 µm | 53.929 µm | 54.028 µm |

动态子段 CCSV 相对 Encoder CV 改善 **3.41%**，相对 Dual Gyro RMSE 高 **0.18%**。停止提示后 98 个有效 Force 周期，36 个 `w_trans>0`，最大 1.0。此段六轴峰峰值 **0.875–3.900 mm**，CCSV 估计相对旋转幅度达约 8.67°。(w_trans) 对实际运动有响应。本次未发现额外的滑块预测优势，现场没有独立位姿真值。[按实测起点重分段](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/motion_timing/summary.json) · [运动和权重图](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/dynamic_analysis/observed_motion_and_weights.png) · [共同轴误差](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/motion_timing/measured_motion_pairs.csv)

## 收尾

完整记录三个采集窗后，原 Force 进入最终保持。既有静稳条件要求连续 **4 秒**，本次最长连续满足 **1.361 秒**，在 **20 秒**收尾窗口到期时触发原 `final_hold did not settle/hold within timeout`。原终端流程已确认六轴 Mode 0、硬件停止、串口关闭。本次未发生零平移保护触发，未修改收尾条件，未执行 HOME 或主动补偿。[原 Force 退出报告](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/force/experiment_report.json) · [硬件停止确认](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/force/control/force_shutdown.json)

下一轮若继续只读动态评估，应确认实际机械运动落在 ON 窗内并留足静止恢复段。当前短动态子段及收尾结果不足以进入主动平移补偿。

[原始数据目录](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/) · [评分 CSV 含 MAE、Bias 和 P95](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/dynamic_analysis/segmented_scores.csv) · [按轴 RMSE 图](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822/dynamic_analysis/rmse_by_segment_and_axis.png)

复算使用同目录的新输出目录。

```bash
root=/home/lyapunov/6pus_bone_drill_force_control_state_estimation
cd "$root"
stage=agent_docs/stages/dual_imu_6pus_state_estimation
raw=results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_095232_584698822
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 python3 \
  "$stage/ccsv_online_v2_2_a084/analyze_motion_timing.py" "$raw" --out "$raw/motion_timing_reanalysis"
```
