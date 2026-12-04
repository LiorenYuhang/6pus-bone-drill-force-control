# 双 IMU + 6PUS 闭链融合算法独立交叉验证 V2（Antigravity, 2026-12-03）

本目录为 V2 深度复核版本（独立于 V1 目录 `docs/dual_imu_6pus_antigravity_cross_validation_20261203/`，V1 全部产物完整保留）。

## 核心改进

1. **回放一致性闭环 (`v2_step1_replay_consistency.py`)**：彻底定位并消除 V1 `exp2` 的 `54 µm vs 38 µm` 差异（源于预测评估点取在 `consume_ns` 而非实际在线读取的 `state_ns`），在精确 `state_ns` 上完整复现 A08.5（54.14 vs 54.29 µm）与 A08.6（43.62 vs 43.62 µm）原始 RMSE。
2. **精确 `state_ns` 加速度消融 (`v2_step2_accel_ablation.py`)**：在精确在线 `state_ns` 上对比 `Gyro Only`、`Base Acc`、`Platform Acc`、`Dual Acc (No Gate)`、`CCSV Full` 五种模式，并附 1s 区块自助法 95% CI。
3. **500 次 Monte Carlo 外参/Bias 敏感性分析 (`v2_step3_mc500_sensitivity.py`)**：基于 Stage A/B 26 维联合协方差，在精确 `state_ns` 下完成 ±1σ OAT 与 `N = 500` Monte Carlo 仿真。
4. **特征长度归一化雅可比 SVD (`v2_step4_jacobian_svd.py`)**：引入平台特征半径 $L_c = 27.50\text{ mm}$ 归一化 6PUS 雅可比，揭示各自由度真实可观测性排序与右奇异向量。
5. **时间序列配对统计 (`v2_step5_paired_statistics.py`)**：基于 1 秒时间区块的自助法 95% CI 与块级 Wilcoxon 符号秩检验。

## 完整复现命令

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_cross_validation_v2_20261203
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1

python3 v2_step1_replay_consistency.py
python3 v2_step2_accel_ablation.py
python3 v2_step3_mc500_sensitivity.py
python3 v2_step4_jacobian_svd.py
python3 v2_step5_paired_statistics.py
```
