# Dual-IMU + 6PUS 闭链融合与六自由度主动稳定论文复现包（A / B / C）

本目录打包了用于论文写作的三组正式真机实验（**A / B / C**）的完整原始数据、核心控制/估计代码与统一离线分析脚本。

## 目录结构

- `data/`：三组正式真机实验完整原始数据
  - `paper_exp_A_native_force_20261208/` — **实验 A**（原始 Force：原生双 IMU + 3-DoF 姿态，锁定 XYZ）
  - `paper_exp_B_m_fusion_20261210/` — **实验 B**（原始 Force + 仅增加 M 闭链运动学融合，锁定 XYZ）
  - `paper_exp_C_m_6dof_force_20261208/` — **实验 C**（M 闭链运动学融合 + 6-DoF 位姿补偿与速度阻尼 Force）
- `analysis/`：
  - `analyze_paper_abc.py` — 统一原生 Platform IMU 口径 A / B / C 离线分析脚本
  - `paper_abc_summary.json` — 脚本生成的三组汇总定量指标
- `report/`：
  - `PAPER_ABC_EXPERIMENTAL_ANALYSIS.md` — 论文定量分析报告
- `code/`：核心控制、M 闭链估计器、6PUS 运动学与配置文件快照

## 复现分析命令

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
python3 docs/paper_dual_imu_6dof_abc/analysis/analyze_paper_abc.py
```
