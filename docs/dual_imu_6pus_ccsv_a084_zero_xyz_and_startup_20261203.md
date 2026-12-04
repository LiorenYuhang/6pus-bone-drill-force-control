# A08.4 零平移保护修复与真机启动记录

2026 年 12 月 3 日，NUC13。**用 A08.3 原始真机参考精确复现并修复了零平移协调器的缺陷。A08.4 真机启动随后被另一条原有初始化保护中止，未进入 Shadow ON。** 本轮没有完整动态数据。

## 原故障复现与修复

从 A08.3 的 `parent_reference_details.jsonl` 读取最后一个已接受参考的姿态、六轴位置和参考速度，用 `parent_fault.json` 中的下一次请求与原单调时钟差（19.844290 ms）重建 `SafeDeployCoordinator` 输入。保留实录初始滑块位置、实录上下限和原运动参数。原分支复现了 XYZ 偏差 **(+0.111114, −0.051161, −0.015678) µm**，最大分量与真机故障中的 **0.111 µm** 相符。

触发路径为 G2.2 的姿态优先回退。在快速可行性检查未通过时，旧协调器从 `q + v·dt` 求正运动学来构造惯性续行姿态。续行的 XYZ 偏差进入姿态优先种子，Shadow 分支最终采纳该种子。仅将 XYZ 请求设为初始位置，无法约束续行解。偏差来自回退路径允许的平移自由度，远大于该坐标的双精度舍入量。该周期在原检查处停止发送。

A08.4 通过显式候选模式启用固定 XYZ。在同一个初始 XYZ 上协调姿态和计算六轴精确 IK，覆盖纯姿态续行、姿态优先回退和收尾制动。若原六轴速度、加速度、行程约束下不存在可行姿态，仍沿原失败路径停止。原 **1e−12 m** 零平移检查不变，候选还在收尾返回前检查该不变量。未启用该候选的运行继续使用原默认解算路径。

同一实录算例修复后，XYZ 偏差为 **(0, 0, 0)**，逆解与返回的六轴命令一致，原六轴约束仍通过。注入真的非零平移时，稳态和收尾保护均报错。分开运行 A08.4 与原 A08/A08.2 模块入口，定向回归 **12 项通过**。同进程混跑时，两个测试模块竞争 Force 包导入路径，分开运行覆盖各自实用入口。[回归和复现输出](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/targeted_tests.log) · [原 A08.3 故障目标](../results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/force/control/parent_fault.json)

## A08.4 实机执行结果

通过既有 Real‑1 真机入口启动双 H30、原六轴 UART Child 和反馈桥。Mode 3 已确认。原 Force 在初始保持阶段完成 **51 周期**，实测 **49.999 Hz**，最大周期间隔 **20.175 ms**，执行耗时 P50 / P95 / P99 **7.404 / 10.351 / 10.573 ms**。这段是启动期数据，未进入计划中的 OFF 前基线、ON 或 OFF 后。

转入稳定阶段时，原 Force Parent 进入 `LiveSource.task()`，尚未收到第一份有效 Stage G 机械状态，报 `six-axis mechanical state not initialized`，早于执行本次要验证的动态参考路径。Stage G 收到两路各 653 条 IMU 消息、5 条六轴反馈，整个进程输出 **0 条**机械状态。原几何启动需要各轴至少三次可用、时间连续的反馈。反馈桥前 22 个发布记录相邻约 20 ms，随后在 Parent 报错前出现 **320.764 ms** 发布间断，后一批桥接记录约 **301 ms** 旧。独立 ROS 采集器存档中的两批编码器均在 Parent 报错后才收到。原 UART Child 没有写入超时或内部故障计数，故障的直接原因是控制依赖的 ROS 机械状态未就绪。现有日志不足以把反馈桥长尾归因于某一进程或内核调度环节。

原退出确认 **六轴 Mode 0 已恢复、硬件停止确认、串口关闭**，没有再启动、HOME、人工扰动或主动补偿。计划中的组合扰动提示未发出。保留 51 条原生 Force 周期、反馈桥日志和双 IMU 原始数据。[Force 启动故障](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/force/control/parent_fault.json) · [停机确认](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/force/control/force_shutdown.json) · [启动时序图](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/startup_analysis/force_startup_abort.png)

## 证据边界和判断

- **零平移保护的触发根因已离线修复。** 原故障精确重现，候选使原算例在姿态约束下满足零平移。A08.4 真机动态验证未到达受影响路径。
- **完整组合动态实验未完成。** A08.4 没有同步 CCSV 快照、XYZ 或权重曲线，也没有同样本动态评分和 OFF / ON / OFF 对照。
- **CCSV 动态优于 Dual Gyro 或闭链平移带来额外收益，尚无新证据。** A08.3 仅作历史参照，持续运动子段为 Encoder CV 48.942 µm、Dual Gyro 45.690 µm、CCSV 45.834 µm。上述均为编码器预测误差。
- **现有证据不足以进入主动稳定补偿。** 应在离线明确反馈桥启动长尾和机械状态依赖的差别后，补齐同步只读实验。当前没有修改这条初始化保护。

## 修改与复算

- `stage_g/g_reference.py` 和 `stage_sim3/deploy_plan.py` 增加只在候选激活的固定 XYZ 分支。
- `ccsv_online_v2_2_a082/force_entry.py` 增加 A08.4 的明确选择入口。
- `ccsv_online_v2_2_a084/fixed_shadow_plan.py`、`test_fixed_shadow.py` 和 `analyze_startup.py` 为新增候选和回归工具。未改 PID/LADRC、输出算法、设备参数、融合公式和原阈值。历史数据保持原样。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
stage=agent_docs/stages/dual_imu_6pus_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 -m pytest -q -p no:cacheprovider \
  "$stage/ccsv_online_v2_2_a084/test_fixed_shadow.py"

raw=results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 \
  "$stage/ccsv_online_v2_2_a084/analyze_startup.py" "$raw" --out "$raw/startup_reanalysis"

# 本次真机启动命令记录。本轮已按保护触发条件停止。
# PUS6_REAL1_STEP1_AUTH=REAL1_STEP1_SHADOW_AUTHORIZED PUS6_A084_FIXED_SHADOW_XYZ=1 \
#   python3 "$stage/ccsv_online_v2_2_a083/run_a083.py" --out /新采集目录
```

[本次原始数据目录](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/) · [启动周期 CSV](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/startup_analysis/startup_cycles.csv) · [启动统计 JSON](../results/dual_imu_6pus_state_estimation/ccsv_a084_live_20261203_094810_227148258/startup_analysis/summary.json)
