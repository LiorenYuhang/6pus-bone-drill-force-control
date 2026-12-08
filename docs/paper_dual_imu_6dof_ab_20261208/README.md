# 双 IMU＋6PUS 闭链融合与六自由度主动稳定真机 A/B 实验研究资料包（2026-12-08）

本目录为《双 IMU＋6PUS 闭链运动学融合与六自由度主动稳定》论文的**独立、完整、跨平台可复现真机实验资料包**，包含原始真机 A/B 数据、M 状态估计与六自由度任务空间控制源码及参数快照、跨平台复算分析脚本、汇总 JSON、全部四张论文配图以及完整中文实验分析报告。

---

## 一、目录结构

```text
docs/paper_dual_imu_6dof_ab_20261208/
├── README.md                                      # 本说明文档
├── MANIFEST.json                                  # 完整文件清单（相对路径、字节大小、SHA256）
├── SHA256SUMS.txt                                 # 标准 SHA256 校验清单
├── data/
│   ├── formal_6dof_A_20261208_113127/             # 实验 A 全部原始真机数据（原样保留）
│   └── formal_6dof_B_rerun_20261208_114813/       # 实验 B 全部原始真机数据（原样保留）
├── code/
│   ├── estimator/                                 # M 状态估计器及依赖源码快照（refined.py 等）
│   ├── control/                                   # 6-DoF 任务空间控制与原 Force 三进程源码快照
│   ├── kinematics/                                # 6PUS 解析运动学与几何配置加载源码快照
│   └── config/                                    # 实验实际参数配置与外参标定文件
├── analysis/
│   ├── analyze_paper_ab.py                        # 跨平台（Windows/Linux）可复现分析脚本
│   ├── requirements.txt                           # Python 依赖（仅需 numpy, scipy, matplotlib）
│   ├── paper_ab_summary.json                      # 复算汇总 JSON
│   ├── fig1_ab_time_domain_unified.png            # 图1：统一原生 Platform IMU 时域扰动与误差对比
│   ├── fig2_ab_h1_frequency_coherence.png         # 图2：Roll/Pitch/Yaw 三轴 H1 频响与相干性
│   ├── fig3_ab_recovery_curves.png                # 图3：停扰后 30 秒恢复曲线
│   └── fig4_b_6dof_and_m_contribution.png         # 图4：M 融合一致性与 6-DoF 平动补偿（真实时间戳）
└── report/
    └── PAPER_AB_EXPERIMENTAL_ANALYSIS_20261208.md # 完整中文实验分析报告与论文结果/讨论段落
```

---

## 二、数据来源与实验 A/B 定义

两组数据均采集自 NUC13 真机 6PUS 并联骨钻平台（Mode 3 闭环，ROS 2 Jazzy，50 Hz 控制周期，双 Wheeltec H30 IMU 约 200 Hz），均施加自然、连续的大幅度三轴组合人工扰动（目标约各轴 ±10°，实测 Base 扰动总 RMS 分别为 8.70° 与 8.77°，峰值均超过 20°），停扰后均完整记录 30 秒静止恢复过程：

- **实验 A（原始 Force 对照基线）**：`data/formal_6dof_A_20261208_113127`
  - 外环：双 H30 四元数主机接收时刻 Slerp + `PositionLadrcAttitude`（锁定初始 XYZ，仅 3-DoF 姿态稳定）
  - 内环：6PUS 解析逆解 + `JointPositionForcePID` + ±50 N/轴软件力限幅 + 1500 mA 过流保护
- **实验 B（M 估计器 + 6-DoF 位姿＋速度阻尼 Force）**：`data/formal_6dof_B_rerun_20261208_114813`
  - 外环：M 状态估计器（`QualifiedMotion`）+ `PositionLadrcAttitude` + `TaskReference`（XYZ+RPY 六自由度补偿，`k_ff=0, k_x=0.25, k_R=0.18, T_x=T_R=0.055 s`，6 Hz 低通线/角速度阻尼）+ `project_to_stroke`
  - 内环：完全复用原 `JointPositionForcePID`、`JointPositionServoCore` 与 ±50 N/轴力限幅
  - 数据记录：同时保存原生双端 200 Hz IMU（`raw_imu.jsonl` + `parent_reference_details.jsonl` 中的 `native_imu`）与 M 融合输出（`m_r_wb`、`m_r_wp`、`p_bp_m`、`v_bp_m_s`、`omega_world_rad_s`、`m_valid`、`fallback_to_native`），M 有效率 100.00%（2,799/2,799，0 次回退）。

---

## 三、核心评价指标与计算方法

为消除不同人工晃动下原始 RMSE 不可比的问题，统一采用**未融合的原生 Platform H30 IMU** 作为姿态输出评价通道、**Base H30 IMU** 作为实测输入通道：

1. **SO(3) 世界系姿态误差**：对两组 `native_imu.platform_q_xyzw` 按同一 `PositionLadrcAttitude` 机械坐标系变换（`apply_z90_transform(relative_quat(qp0, q_cur))`）计算相对初始捕获姿态 $R_0$ 的旋转误差向量 $e_R = \text{Log}(R_0 R_{WP,\text{native}}^T)$（单位：度）。
2. **输入归一化姿态增益**：$\text{Gain}_{\text{RMS}} = \text{RMS}(\|e_R\|) / \text{RMS}(\|\text{rot}_{\text{base}}\|)$（同时计算 Roll/Pitch/Yaw 分轴增益、2 秒分段增益均值±标准差、峰值比）。
3. **H1 频域传递率与相干性**：在扰动窗口内以 `fs = 50 Hz`、`nperseg = 256`（Welch/CSD）计算 $H_1(f) = |P_{yx}(f)| / P_{xx}(f)$ 与相干性 $\gamma^2(f)$，仅在两组相干性均 $\ge 0.6$ 且输入功率谱 $\ge 2\%$ 峰值的共同有效频点比较。
4. **恢复时间与残余误差**：以 `operator_events.jsonl` 中 `disturbance_stop_prompt` 为 $t=0$，计算 30 秒恢复窗内 $\|e_R\|$ 首次连续保持 $\le 0.5^\circ$ / $\le 1.0^\circ$ 达 1.0 s（50 帧）的时刻，以及 `[10–30 s]`、`[25–30 s]` 尾段 RMS。

---

## 四、Windows 与 Linux 复现方法

`analysis/analyze_paper_ab.py` 不依赖 ROS 2 或任何 Linux 绝对路径，在 Windows 与 Linux 上均可直接运行：

```bash
# 1. 安装依赖（建议使用 Python 3.10+）
pip install -r docs/paper_dual_imu_6dof_ab_20261208/analysis/requirements.txt

# 2. 运行复算分析与图表生成
python docs/paper_dual_imu_6dof_ab_20261208/analysis/analyze_paper_ab.py
```

运行后将在 `analysis/` 目录重新生成 `paper_ab_summary.json` 及全部 4 张 PNG 图表。

---

## 五、研究局限与边界说明

1. **绝对世界平移不可观测**：双 IMU + 6PUS 闭链只能估计相对基座的位姿 $p_{BP}$ 与速度 $v_{BP}$，基座在世界系下的恒定平移与匀速漂移不可观测。
2. **作动力代价权衡**：在相近 ±10°–20° 扰动下，实验 B 扰动期增量作动力 RMS 较 A 提高 21.0%（2.705 N → 3.272 N），但峰值力 22.11 N 远低于 50 N 软件限幅（0 帧饱和），最小行程裕量 10.20 mm。
3. **软件限幅边界**：50 N/轴力限幅由上位机 `SixAxisForceDrive` 实施，驱动器固件侧依赖 1,500 mA 过流保护与 `0x27` 目标力回读监控。
