# 双 IMU＋6PUS 主动稳定真机 A/B/C 实验操作指南

> 适用包：`pus6_force_control`（`mode3_dual_imu` 与 `mode3_m_task_space`）  
> 统一交互脚本：[run_ab_6dof_experiment.sh](../bone_ws/scripts/run_ab_6dof_experiment.sh)

---

## 一、三组实验定义（消融对照）

| 实验 | 入口程序 | 状态估计 | 外环控制 | 逆解与安全内环 |
| :--- | :--- | :--- | :--- | :--- |
| **实验 A（原始 Force）** | `ros2 run pus6_force_control mode3_dual_imu` | 原生双 H30 四元数 Slerp | 3-DoF `PositionLadrcAttitude`（锁定 XYZ） | 精确解析 IK + `JointPositionForcePID` + 50 N/轴限幅 |
| **实验 B（仅增加 M 运动学融合）** | `ros2 run pus6_force_control mode3_m_task_space --fusion-only` | M 闭链运动学融合（`QualifiedMotion`） | 与 A 相同的 3-DoF `PositionLadrcAttitude`（锁定 XYZ，关闭 6-DoF 平动补偿与速度阻尼） | 与 A 相同的精确解析 IK + `JointPositionForcePID` + 50 N/轴限幅 |
| **实验 C（M + 6-DoF Force）** | `ros2 run pus6_force_control mode3_m_task_space` | M 闭链运动学融合（`QualifiedMotion`） | `PositionLadrcAttitude` + `TaskReference`（XYZ+RPY 6-DoF 补偿，6 Hz 线/角速度阻尼） | `project_to_stroke` + `JointPositionForcePID` + 50 N/轴限幅 |

---

## 二、真机运行命令行

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation

# 实验 A：原始 Force（原生双 IMU + 3-DoF 姿态）
bash bone_ws/scripts/run_ab_6dof_experiment.sh A \
  results/dual_imu_6pus_state_estimation/paper_exp_A_$(date +%Y%m%d_%H%M%S) \
  --confirm-active 80

# 实验 B：原始 Force + 仅增加 M 闭链运动学融合（3-DoF 姿态、锁定 XYZ）
bash bone_ws/scripts/run_ab_6dof_experiment.sh B \
  results/dual_imu_6pus_state_estimation/paper_exp_B_$(date +%Y%m%d_%H%M%S) \
  --confirm-active 80

# 实验 C：M 闭链运动学融合 + 6-DoF 位姿补偿与速度阻尼 Force
bash bone_ws/scripts/run_ab_6dof_experiment.sh C \
  results/dual_imu_6pus_state_estimation/paper_exp_C_$(date +%Y%m%d_%H%M%S) \
  --confirm-active 80
```

*(软件 Dry-Run 演练将 `--confirm-active` 替换为 `--dry-run`，不会打开真实串口或写入电机。)*

---

## 三、实验流程与评价规范

1. **三轴组合人工扰动**：自然、连续的三轴组合晃动，目标幅度约各轴 **±10°**；A / B / C 采用完全一致的 5 阶段终端交互流程（静止 2 s 记录初值 → 人工扰动 → 按 `Enter` 停扰 → 静止记录 30 s 恢复窗 → 自动写入 `finish_request.json` 平滑退出至 Mode 0）。
2. **统一评价口径**：严格以 **Base H30 IMU 实测输入**为基准、以**未融合的原生 Platform H30 IMU 世界系 SO(3) 误差**为输出评价通道（严禁拿 M 融合内部姿态直接替代原生 Platform IMU 评估）。
3. **核心评价指标**：
   - 输入归一化姿态增益（角度归一化增益 `plat_rms / base_rms` 与角速度归一化滞后 `plat_rms / base_vel_rms`）；
   - 共同有效频点 H1 频域传递率与相干性（`Coherence ≥ 0.6`）；
   - 停扰后 30 秒恢复窗收敛时间（≤ 0.5° / ≤ 1.0° 持续 1 s）及尾段残余误差 RMS；
   - M 估计器在线有效率、50 N/轴力限幅触发帧数、最小行程裕量（距 `[200, 1800]` steps）与 `all_mode0_exit_confirmed`。
