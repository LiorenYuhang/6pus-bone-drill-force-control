# 双 IMU + 6PUS 闭链状态估计与六自由度主动稳定论文实验文档索引

本目录聚焦用于论文写作的三组正式真机对照/消融实验（**实验 A / B / C**），所有中间调试与历史阶段报告已清理。

---

## 一、三组正式论文实验定义与数据位置

| 实验编号 | 架构说明 | 启动命令入口 | 本地结果目录（`results/`） | 论文复现包数据目录（已入库） |
| :--- | :--- | :--- | :--- | :--- |
| **实验 A** | **原始 Force（基线）**：原生双 H30 IMU + 3-DoF SO(3)/LADRC 姿态控制（锁定 XYZ）+ 精确解析 IK + 关节 PI-D | `bash bone_ws/scripts/run_ab_6dof_experiment.sh A <输出目录> --confirm-active 80` | `results/dual_imu_6pus_state_estimation/paper_exp_A_native_force_20261208/` | [data/paper_exp_A_native_force_20261208/](paper_dual_imu_6dof_abc/data/paper_exp_A_native_force_20261208/) |
| **实验 B** | **仅增加 M 闭链运动学融合（消融组）**：M 状态估计器（`QualifiedMotion`）+ 与 A 相同的 3-DoF SO(3)/LADRC 姿态控制（锁定 XYZ、无 6-DoF 平动补偿与速度阻尼） | `bash bone_ws/scripts/run_ab_6dof_experiment.sh B <输出目录> --confirm-active 80` | `results/dual_imu_6pus_state_estimation/paper_exp_B_m_fusion_20261210/` | [data/paper_exp_B_m_fusion_20261210/](paper_dual_imu_6dof_abc/data/paper_exp_B_m_fusion_20261210/) |
| **实验 C** | **M 融合 + 6-DoF 位姿补偿与速度阻尼 Force（完整方案）**：M 状态估计器 + `PositionLadrcAttitude` + `TaskReference`（XYZ+RPY 6-DoF 补偿 + 6 Hz 线/角速度阻尼）+ `project_to_stroke` | `bash bone_ws/scripts/run_ab_6dof_experiment.sh C <输出目录> --confirm-active 80` | `results/dual_imu_6pus_state_estimation/paper_exp_C_m_6dof_force_20261208/` | [data/paper_exp_C_m_6dof_force_20261208/](paper_dual_imu_6dof_abc/data/paper_exp_C_m_6dof_force_20261208/) |

---

## 二、核心文档与复现入口

- **实验操作指南与命令行说明**：[DUAL_IMU_6DOF_ABC_EXPERIMENT_GUIDE.md](DUAL_IMU_6DOF_ABC_EXPERIMENT_GUIDE.md)
- **A / B / C 论文定量分析报告**：[PAPER_ABC_EXPERIMENTAL_ANALYSIS.md](PAPER_ABC_EXPERIMENTAL_ANALYSIS.md)
- **论文完整复现包（代码 + 三组原始数据 + 分析脚本）**：[paper_dual_imu_6dof_abc/README.md](paper_dual_imu_6dof_abc/README.md)
- **统一离线分析脚本**：[analyze_paper_abc.py](paper_dual_imu_6dof_abc/analysis/analyze_paper_abc.py) · 汇总数据：[paper_abc_summary.json](paper_dual_imu_6dof_abc/analysis/paper_abc_summary.json)
