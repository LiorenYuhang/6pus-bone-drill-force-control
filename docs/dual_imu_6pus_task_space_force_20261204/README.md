# 六自由度主动稳定架构与 Force 仿真

[中文报告](REPORT_CN.md) · [算法代码](../../agent_docs/stages/dual_imu_6pus_state_estimation/task_space_force_study_20261204/) · [本轮结果](../../results/dual_imu_6pus_state_estimation/task_space_force_study_20261204/)

使用仓库既有 Bash + ROS 2 Python 环境、NumPy、SciPy、Matplotlib 和 PyYAML。视频程序使用 OpenCV 的 VP8 WebM 编解码器。视频由数值植物轨迹渲染。程序读取冻结的 Force/IMU 参数和数值模型，只在内存推进仿真。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
stage=agent_docs/stages/dual_imu_6pus_state_estimation/task_space_force_study_20261204
source "$stage/env.sh"
out="results/dual_imu_6pus_state_estimation/task_space_force_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"
python3 "$stage/study.py" tune --out "$out/development" --workers 12
selection="$out/development/selection.json"
python3 "$stage/study.py" holdout --selection "$selection" --out "$out/validation" --workers 12 --mc 20
python3 "$stage/study.py" ablation --selection "$selection" --out "$out/ablation" --workers 6
python3 "$stage/stability.py" "$selection" --out "$out/stability.json"
python3 "$stage/diagnose.py" "$out/validation" --out "$out/diagnostics"
python3 "$stage/recovery.py" "$out/validation" --selection "$selection" --out "$out/long_recovery" --workers 7
python3 "$stage/video.py" "$out/validation" --case combined --out "$out/closed_loop_combined.webm"
python3 "$stage/video.py" "$out/validation" --case stroke_force_stress --out "$out/closed_loop_stress.webm"
```

每次复算使用新的 `out`。留出阶段直接读取开发阶段冻结结果。每个算法分支均使用保存的 Force 参数和同一工况扰动，通过原六轴力控算出仿真施力，显式记录运行失败及未恢复工况。

| 产物 | 内容 |
| --- | --- |
| `development/selection.json` | 开发工况、完整位姿/阻尼增益网格、损失和冻结值 |
| `validation/comparison.json`、`validation/comparison.csv` | 五架构、固定和 Monte Carlo 数据、配对区间 |
| `validation/traces/*.npz` | 留出工况 50 Hz 真值、估计误差、位姿参考、行程和施力 |
| `ablation/components.json` | XYZ/RPY、线速度/角速度阻尼逐项消融 |
| `stability.json` | 各机械配置与延迟下的局部离散极点 |
| `diagnostics/common_h1.csv` | 输入强度、相干性合格的共享频点增益与相位 |
| `diagnostics/diagnostics.json` | 固定工况独立复算与 M 速度通道相位 |
| `long_recovery/extended_recovery.json` | 三个困难工况的 22 秒尾段和饱和记录 |
| `closed_loop_combined.webm`、`closed_loop_stress.webm` | 组合与低阻尼大幅压力条件下的五架构同步闭环视频 |
