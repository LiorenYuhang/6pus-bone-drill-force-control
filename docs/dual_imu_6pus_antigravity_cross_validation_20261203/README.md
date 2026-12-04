# 双 IMU + 6PUS 闭链融合算法独立交叉验证（Antigravity, 2026-12-03）

本目录为第二个独立 Agent（Antigravity）对 `双 IMU + 6PUS 闭链状态估计算法` 的离线科研分析与独立交叉验证产物。所有数据读取、因果样本筛选、分段统计、外参协方差传播、消融实验及 21 维 ESKF 可观测性分析均从原始真机日志（A08.5、A08.6）与标定文件（`dual_imu_extrinsics_20261128_01.json` 及 Stage A/B 原始拟合结果）独立实现与复算。

## 目录结构

- `REPORT_CN.md`: 完整中文科研分析报告（含数据清单、三大实验结果、六大核心问题回答及与 A08.5/A08.6 历史报告及 Codex 离线诊断的逐项交叉核对）。
- `common_io.py`: 独立原始数据加载、严格因果配对、运动分段与 Newey-West HAC 标准误计算模块。
- `exp0_recalculate_baselines.py`: 独立复算 Encoder CV、Dual Gyro、CCSV Full 及 CCSV w/o Translation。
- `exp1_extrinsics_sensitivity.py`: 实验 1（26 维联合外参协方差重构、OAT ±1σ 敏感性与 Monte Carlo 分析）。
- `exp2_dual_imu_translation.py`: 实验 2（Gyro Only / Base Acc / Platform Acc / Dual Acc 无门控 / CCSV Full 五模式对比与物理信号诊断）。
- `exp3_closed_chain_observability.py`: 实验 3（21 维 ESKF 开环传播 vs 6PUS 闭链更新 vs CCSV Full、闭链残差、雅可比奇异值与条件数、状态协方差可观测性分析）。
- `plot_comprehensive.py`: 生成跨会话综合对比图。
- 数据输出：`data_inventory.csv`、`metrics_by_session_phase_axis.csv`、`paired_gains_summary.csv`、`exp1_extrinsics_sensitivity.csv`、`exp2_dual_imu_translation.csv`、`exp3_closed_chain_observability.csv`。
- 图表输出：`fig1_extrinsics_sensitivity.png`、`fig2_dual_imu_translation.png`、`fig3_closed_chain_observability.png`、`fig4_comprehensive_comparison.png`。

## 完整复现命令

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_20261203
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1

python3 exp0_recalculate_baselines.py
python3 exp1_extrinsics_sensitivity.py
python3 exp2_dual_imu_translation.py
python3 exp3_closed_chain_observability.py
python3 plot_comprehensive.py
```
