# 双 IMU + 6PUS 闭链融合算法 V3.1 第二轮深度科研审计（Antigravity, 2026-12-03）

本目录为第二轮独立科研审计产物（直接从原始真机日志、`shadow.py`、`online_estimator_v2.py` 与标定文件独立复算，不依赖任何历史中间 CSV；V1/V2/V3/V3.1 及生产代码均完整保留）。

## 目录结构

- `REPORT_AUDIT_V3_1_CN.md`: 完整中文科研审计报告（含时间戳物理链审计、因果性核查、A08.5 定参 + A08.6 冻结留出验证、时间补偿与双 IMU 贡献严格拆分、有效独立区块统计、A08.7 真机实验方案及 V3.1 保留/修改/删除清单）。
- `audit_common.py`: 独立原始数据加载器、严格因果样本配对与有效独立区块数 $N_{\text{eff}}$ / 区块自助法统计模块。
- `audit_1_timestamps_and_causality.py`: 时间戳物理链路与零未来泄漏审计。
- `audit_2_independent_recalc.py`: 独立回放复算、时间补偿与双 IMU 贡献拆分及留出集冻结验证。
- 对比 CSV：`audit_1_timestamps.csv`、`audit_2_full_metrics.csv`、`audit_3_contribution_decomposition.csv`。
- 科研图表：`audit_fig1_decomposition.png`。

## 完整复现命令

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_audit_20261203
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1

python3 audit_1_timestamps_and_causality.py
python3 audit_2_independent_recalc.py
```
