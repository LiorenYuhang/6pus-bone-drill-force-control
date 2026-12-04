# 双 IMU + 6PUS 闭链融合算法 V3.1 专题研究（Antigravity, 2026-12-03）

本目录为 V3.1 专题研究产物（完整保留 V1、V2、V3 及原生产控制代码，不连接真机）。

## 研究内容

1. `v3_1_exp1_timesync_sweep.py`: 审计 IMU、FK、Force 完整时间戳链路，在开发集 A08.5 上执行 `[-4, +16] ms` 扩大时间补偿搜索及严格因果 `state_age`（`consume_ns - state_ns`）补偿，并在留出集 A08.6_1/2/3 上验证。
2. `v3_1_exp2_bias_and_ablations.py`: 量化 `Bias Comp` 与 `V3 Ungated` 相对 `Platform Acc` 的独立增量贡献（含 1s 区块 95% CI 与 Wilcoxon 检验），以及 `Closed-Chain ON/OFF` 消融边界。
3. `v3_1_exp3_moving_base.py`: 审计 3D 基座扰动注入（核查 $\Delta a_B, \Delta g_B$），验证高通线加速度基座检测器 $\alpha_B$ 在固定基座与运动基座双工况下的响应。
4. `REPORT_V3_1_CN.md`: V3.1 完整中文科研报告、数学推导、对比表格、结论边界及下一轮真机实验方案。

## 完整复现命令

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_v3_1_research_20261203
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1

python3 v3_1_exp1_timesync_sweep.py
python3 v3_1_exp2_bias_and_ablations.py
python3 v3_1_exp3_moving_base.py
```
