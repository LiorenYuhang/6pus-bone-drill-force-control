# 双 IMU + 6PUS 闭链融合算法 V3 改进研究（Antigravity, 2026-12-03）

本目录为 V3 阶段独立离线科研与算法原型验证产物（V1、V2 及生产代码均完整保留，不连接真机）。

## 目录结构

- `REPORT_V3_CN.md`: V3 完整中文科研报告（含数学推导、算法设计、留出集时间同步验证、闭链 ON/OFF 消融、基座固定/运动双工况对比、跨会话统计置信区间及下一阶段真机 Shadow 验证建议）。
- `v3_common.py`: 独立原始数据解析、精确 `state_ns` 因果配对与 1s 区块自助法统计模块。
- `v3_estimator.py`: V3 自适应双 IMU + 6PUS 融合估计器（含在线静态加速度计 Bias 归零、基座线加速度自适应门控 $\alpha_B$、因果 P-B 源时间戳插值对齐、闭链更新 ON/OFF 消融开关）。
- `v3_exp1_timesync_holdout.py`: 留出集时间同步与延迟补偿验证（仅在 A08.5 调参，在 A08.6_1/2/3 严格样本外测试）。
- `v3_exp2_ablations_and_regimes.py`: 精确 `state_ns` 下 8 种算法/消融对比及基座固定/运动双工况测试。
- 结果 CSV：`v3_exp1_timesync_holdout.csv`、`v3_exp2_ablations.csv`、`v3_exp3_base_regimes.csv`。
- 科研图表：`v3_fig1_timesync_holdout.png`、`v3_fig2_ablations_and_regimes.png`。

## 完整复现命令

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_research_20261203
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1

python3 v3_exp1_timesync_holdout.py
python3 v3_exp2_ablations_and_regimes.py
```
