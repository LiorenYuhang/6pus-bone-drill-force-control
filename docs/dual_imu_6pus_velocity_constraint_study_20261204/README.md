# 双 IMU 与 6PUS 速度约束验证

- [中文研究报告](REPORT_CN.md)
- [延续的闭链误差研究](../dual_imu_6pus_closure_error_study_20261204/REPORT_CN.md)
- [算法和离线程序](../../agent_docs/stages/dual_imu_6pus_state_estimation/velocity_constraint_study_20261204/)
- [本轮比较数据、图表和日志](../../results/dual_imu_6pus_state_estimation/velocity_constraint_study_20261204/)

## 复算

在研究仓库根目录使用 Bash。运行环境和依赖与上一轮闭链误差研究相同。下列命令创建新的输出目录，仅执行离线事件重放、数值检查与内存 Force 仿真。

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation/velocity_constraint_study_20261204
source "$stage/env.sh"
out="results/dual_imu_6pus_state_estimation/velocity_constraint_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"

python3 "$stage/evaluate_velocity.py" dev --out "$out/development" --workers 4
sel="$out/development/selection.json"
python3 "$stage/evaluate_velocity.py" verify --selection "$sel" --out "$out/truth" --mc 18 --workers 7
python3 "$stage/rate_diagnostics.py" --selection "$sel" --truth "$out/truth" --out "$out/rate_diagnostics"
python3 "$stage/ablate_velocity.py" --selection "$sel" --out "$out/ablation" --workers 4
python3 "$stage/sensitivity.py" --out "$out/identification" --workers 3

python3 "$stage/replay_velocity.py" --selection "$sel" --out "$out/archived" --workers 4
python3 "$stage/force_velocity.py" --selection "$sel" --out "$out/force" --workers 5

python3 "$stage/final_validation.py" --selection "$sel" --out "$out/final_truth" --mc 16 --workers 7
extra="$out/final_truth/selection.json"
python3 "$stage/check_scheduled.py" --out "$out/scheduled_checks.json"
python3 "$stage/replay_velocity.py" --selection "$sel" --extra-selection "$extra" --out "$out/final_archived" --workers 4
python3 "$stage/force_velocity.py" --selection "$sel" --extra-selection "$extra" --reuse "$out/force" --out "$out/final_force" --workers 5
python3 "$stage/result_checks.py" "$out"
```

`--workers` 只改变独立工况的并行度。命令的顺序保留了开发选择、阶段一留出、阶段二新留出的关系。带 `--reuse` 的闭环命令复用同工况下的原生与 A/B/C/D 数值轨迹，将 E 在同一扰动、噪声、配置和植物模型下重新闭环。去掉 `--reuse` 可重新运行所有分支。

## 结果入口

| 文件 | 用途 |
| --- | --- |
| `development/selection.json` | 第一阶段四个合成开发数据的损失和冻结选择 |
| `truth/truth.json`、`truth/comparison.csv` | 13 个固定留出、18 个随机留出，分阶段和分轴指标 |
| `truth/*.npz` | 第一阶段固定留出的逐查询误差、运动标签、编码器速率误差 |
| `rate_diagnostics/rate_diagnostics.json` | 速度协方差尺度、误差时间相关、雅可比变化与数值差分 |
| `ablation/ablation.json` | 六个留出工况的速度策略、比力、杆臂、偏置和固定协方差消融 |
| `identification/observability.json` | 联合动态灵敏度、SVD、参数列相关性、跨会话方向和时移转移 |
| `final_truth/truth.json`、`final_truth/comparison.csv` | 新候选最终独立留出、各方法统一比较 |
| `archived/archived.csv`、`final_archived/archived.json` | 同事件重放、Base 激励归一化、分方向 H1 和一致性指标 |
| `force/force.json`、`final_force/force.json` | 原 Force 闭环真值、恢复、执行力、频响与受限分支 |
| `scheduled_checks.json` | 比力系数、偏置数值导数和固定协方差检查 |
| `key_metrics.csv`、`verification.json` | 精简对比表、独立种子和逐查询结果复核 |

均方根姿态用 SO(3) 对数向量，位置、速度均在 Base 系。历史原生 Platform 四元数仅用于一致性比较。仿真真值来自独立的刚体轨迹或物理模型。
