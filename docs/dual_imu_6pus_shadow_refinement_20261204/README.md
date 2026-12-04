# NUC13 静态 Shadow 后的融合优化

[中文研究报告](REPORT_CN.md) · [算法与离线程序](../../agent_docs/stages/dual_imu_6pus_state_estimation/shadow_refinement_20261204/) · [本轮结果](../../results/dual_imu_6pus_state_estimation/shadow_refinement_20261204/) · [原始静态记录](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/)

从仓库根目录使用 Bash。需要仓库的既有 Python/ROS 2 环境、NumPy、SciPy、Matplotlib 和 PyYAML。程序只使用保存的文件和内存仿真。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
stage=agent_docs/stages/dual_imu_6pus_state_estimation/shadow_refinement_20261204
source "$stage/env.sh"
raw=results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/run
out="results/dual_imu_6pus_state_estimation/shadow_refinement_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"

python3 "$stage/recorded_timing.py" "$raw" --out "$out/recorded_timing"
python3 "$stage/real.py" "$raw" --out "$out/real"
python3 "$stage/experiments.py" develop --out "$out/development" --workers 4
python3 "$stage/experiments.py" develop-inertial --out "$out/development_inertial" --workers 4
python3 "$stage/experiments.py" ablation --out "$out/ablation" --workers 5
selection="$out/development/selection.json"
python3 "$stage/experiments.py" truth --selection "$selection" --out "$out/truth" --workers 10 --mc 20
python3 "$stage/experiments.py" force --selection "$selection" --out "$out/force" --workers 4
python3 "$stage/real.py" "$raw" --lattice-only --out "$out/lattice_real"
python3 "$stage/experiments.py" truth --lattice --out "$out/lattice_truth" --workers 10 --mc 16
python3 "$stage/experiments.py" force --lattice --reuse "$out/force" --out "$out/lattice_force" --workers 4
python3 "$stage/real.py" "$raw" --qualified-only --out "$out/qualified_real"
python3 "$stage/experiments.py" truth --qualified --out "$out/qualified_truth" --workers 10 --mc 16
python3 "$stage/experiments.py" force --qualified --reuse "$out/force" --out "$out/qualified_force" --workers 4
python3 "$stage/verify.py" "$out" --out "$out/verification"
```

运行程序先创建各子目录，复算时使用新的 `out`。Force 仿真由四个内存物理工况并行执行。`--reuse` 在逐项核对控制器和植物配置后复用同工况的 Native/A/B/E 基线，仅计算新候选的闭环轨迹。候选 F、L、M 分别通过 `model_for` 的 `Option(timing=True)`、`LATTICE`、`QUALIFIED` 创建。A、B、E 继续由冻结的实现构造。Force 保留原控制实现及保存的参数，只有仿真反馈插口切换估计分支。

| 产物 | 内容 |
| --- | --- |
| `real/real_diagnostics.json`、`real/updates.npz` | 静态回放、六维创新、NIS、更新降权、比力增益、端点门限、静态消融 |
| `recorded_timing/invalid_queries.csv` | 无效查询时序及两侧陀螺年龄 |
| `development*/selection.json` | 四个开发工况、端点/时序和两款比力策略 |
| `ablation/ablation.json`、`ablation/ablation.png` | 五个真值工况逐项消融和按运动区间汇总 |
| `truth/truth.csv`、`truth/truth.json`、`truth/*_errors.npz` | 11 个固定留出和 20 个 Monte Carlo，三维分轴误差、逐区间评分和配对区间 |
| `force/force.csv`、`force/force.json`、`force/*.npz` | Force 闭环真值、恢复时间、频响、限幅和逐时序轨迹 |
| `lattice_*/`、`qualified_*/` | 门限直接修正 L 和仅比力增益门控 M 的静态、独立真值与闭环结果 |
| `verification/verification.json`、`verification/*/*_truth.npz` | 误差和恢复独立复算，各固定工况的逐查询六自由度真值 |
