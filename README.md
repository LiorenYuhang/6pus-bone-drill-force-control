# 双 IMU + 6PUS 六自由度状态估计研究工程

> **Dual-IMU & 6PUS Parallel Manipulator 6-DoF State Estimation Research Framework**  
> 专用于骨科手术机器人 6PUS 并联机构在基座强扰动下的双 IMU + 闭链运动学融合六自由度状态估计。

---

## 1. 项目概述与理论背景

本仓库为《双 IMU 与 6PUS 闭链运动学融合的六自由度状态估计研究报告》（见 `docs/paper1/`）的**专用真机部署与算法研究仓库**。

### 1.1 核心研究目标
骨科磨削/打孔机器人在手持或台车移动作业中面临基座多自由度扰动。本项目融合基座 IMU（Base IMU）、动平台 IMU（Platform IMU）与 6PUS 并联机构六轴驱动副直线编码器反馈：
1. **相对几何状态估计**：利用 6PUS 闭链运动学约束（FK/IK），在机构可解构型内解算动平台相对基座的高精度位姿 $T_{BP}$ 与相对速度；
2. **惯性/运动学多速率融合**：利用双端高频 IMU（200 Hz 比力与角速度）结合中频编码器（10~50 Hz），克服单一 FK 的时延与离群抖动，抑制纯惯导积分的零偏发散；
3. **世界状态与共模平移边界**：识别两端共同平移下的共模遗漏问题，明确内部闭链约束对世界绝对平移的可观测性极限，为外加位姿真值（光学动捕）提供统一融合接口。

---

## 2. 硬件系统架构与数据链路

### 2.1 机构几何与驱动副定义
- **机构类型**：6PUS（Prismatic–Universal–Spherical）六自由度并联机构。
- **名义几何参数**（详见 `bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml`）：
  - 基座铰点分布半径：$R_B = 0.040\text{ m}$；
  - 动平台铰点分布半径：$R_P = 0.0275\text{ m}$；
  - 斜连杆长度：$L = 0.084\text{ m}$；
  - 名义高度：$Z_{\text{nominal}} \approx 0.1326\text{ m}$；
  - 几何角度：$\lambda = 30^\circ, \mu = 60^\circ$。
- **重要坐标偏置约定**：
  - 电机线性比例：$25\ \mu\text{m/step}$（$40000\text{ steps/m}$）；
  - 步数原点伸出量：$s_i = \text{raw\_steps}_i \times 2.5 \times 10^{-5}\text{ m}$；
  - 运动学滑块坐标：$q_i = 0.050 + (\text{raw\_steps}_i - 1000) \times 2.5 \times 10^{-5}\text{ m} = s_i + 0.025\text{ m}$；
  - **1000 steps 对应物理行程标称 $s=0.025\text{ m}$，运动学坐标 $q=0.050\text{ m}$（存在严格 25 mm 坐标偏置，在采集器与估计器中必须解耦分开）**。

### 2.2 传感器与接口配置
| 传感器 / 执行器 | 硬件型号 / 节点 | 串口分配 (by-id) | 物理波特率 | ROS 2 话题 | 标称发布率 |
|---|---|---|---|---|---|
| **Base IMU** | Wheeltec H30 (`h30_imu_node`) | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00` (`ttyACM0`) | 460800 | `/pus6/imu_base/data` | 200 Hz |
| **Platform IMU** | Wheeltec H30 (`h30_imu_node`) | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00` (`ttyACM1`) | 460800 | `/pus6/imu_platform/data` | 200 Hz |
| **6PUS 电动缸总线** | 因时驱动 (`read_only_feedback`) | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` (`ttyUSB0`) | 921600 | `/pus6/joint_feedback/timed` | 10 Hz (只读) |

---

## 3. 独立只读采集器与安全保证

为严格隔离控制风险与保障研究数据的纯粹性，专门新增了 `pus6_state_estimation` 软件包：

### 3.1 零写入硬件安全红线（Strict 0-Write Policy）
- **严格禁止**：启动 Mode 3 力控、下发任何位置/速度/力指令、执行电机寄存器写入（`0x32`）、执行 HOME、Pause、Tare、切换模式或电机自动配置。
- **只读查询机制**：采用 `legacy_single_process + read_only + full_state` 架构，关闭 J7 Servo。仅向电动缸发送 `0x30`（状态查询）和 `0x31` 命令。
- **写入审计**：节点与底层总线驱动具备实机写计数器，退出时验证 `motor_register_write_count == 0`。

### 3.2 异步无损记录与数据完整性
- **独立多线程有界存储**（`AsyncJsonlWriter`）：记录程序运行在控制进程之外，采用非阻塞队列与后台独立写线程，磁盘 IO 不影响总线与 ROS 调度。
- **无假借原始数据**：
  - 完整记录 IMU 的 `orientation`, `angular_velocity`, `linear_acceleration` 及各自协方差矩阵；
  - 遇到部分帧（如仅陀螺或仅加计），原样保留当前测量，**严禁用上一帧填补当前缺失数据**；
  - 显式记录 `raw_steps` 与机构参数导出的 `q_geometry_m`；
  - 显式记录逐轴接收完成时间 `per_axis_rx_done_monotonic_ns`（主机 drain 代理，非电机硬件瞬时采样）。

---

## 4. 快速上手与运行指南

### 4.1 环境准备与编译构建
系统环境：Ubuntu 24.04 LTS / ROS 2 Jazzy / Python 3.12。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash

# 编译状态估计软件包与依赖
cd bone_ws
colcon build --packages-select pus6_state_estimation pus6_kinematics h30_imu pus6_msgs
source install/setup.bash

# 运行自动化单元测试
pytest -v src/pus6_state_estimation
```

### 4.2 软件仿真 / Mock 采集验证
无需连接硬件，可一键验证完整订阅、偏置解算、部分帧保留与落盘机制：

```bash
# 终端 1：启动确定性仿真数据源（包含完整帧、陀螺独立帧、加计独立帧）
ros2 run pus6_state_estimation mock_sources --duration 20.0

# 终端 2：启动采集器记录 10 秒
ros2 run pus6_state_estimation collect --ros-args \
  -p experiment:=mock \
  -p duration_s:=10.0 \
  -p data_source:=mock \
  -p minimum_overlap_s:=8.0
```

### 4.3 E0 真机 60 秒静态采集（严格零写入）
在操作者确认机构已安全静止支撑后运行：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash

# 运行一键式编排采集脚本（必须显式传入 --static-confirmed）
ros2 run pus6_state_estimation e0_runner --duration 60.0 --static-confirmed
```

运行特性：
1. 自动执行 `fuser -s` 检查 3 处串口占用，若有其他控制进程或占用则安全终止；
2. 自动拉起 Base IMU、Platform IMU 与 Read-Only 电机驱动；
3. 采集 60 秒并在结束后通过进程组 SIGINT 安全平稳关闭所有子节点；
4. 退出前自动核验 `motor_register_write_count == 0`，不执行任何电机恢复动作。

---

## 5. 数据存储结构与字段说明

每次采集生成唯一独立会话目录：`results/dual_imu_6pus_state_estimation/<experiment>_<YYYYMMDD_HHMMSS_ffffff>/`

```text
results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495/
├── base_imu.jsonl         # Base IMU 原始姿态、角速度、比力序列 (200 Hz)
├── platform_imu.jsonl     # Platform IMU 原始姿态、角速度、比力序列 (200 Hz)
├── joint_feedback.jsonl   # 六轴编码器 raw_steps、几何 q、力、电流、温度 (10 Hz)
├── driver_report.json     # 电机驱动侧总线遥测与 0 寄存器写入严格证明
├── metadata.json          # Git 提交、几何参数快照、节点参数与环境元数据
└── summary.json           # 丢包统计、通道有效性、重叠时长、完成度判定
```

### 关键数据行样例（`joint_feedback.jsonl`）
```json
{
  "stream": "joint_feedback",
  "sequence": 0,
  "monotonic_ns": 7179087244840,
  "raw": {
    "raw_steps": [1000, 999, 1002, 1000, 999, 1001],
    "positions_meters": [0.025, 0.024975, 0.02505, 0.025, 0.024975, 0.025025],
    "per_axis_rx_done_monotonic_ns": [7179069506503, 7179072651621, 7179075864838, 7179079114537, 7179082448966, 7179085500416],
    "forces_g_raw": [-188, 187, 133, 1039, -199, -21],
    "currents_ma": [0, 0, 0, 0, 0, 0],
    "temperatures_c": [30, 30, 30, 30, 30, 30],
    "fault_codes": [0, 0, 0, 0, 0, 0],
    "source": 2
  },
  "derived": {
    "q_geometry_m": [0.05, 0.049975, 0.05005, 0.05, 0.049975, 0.050025],
    "q_formula": "home_stroke_m + (raw_steps-home_raw_steps)*meters_per_step"
  }
}
```

---

## 6. 核心研究与工程文档索引

- **核心研究报告与真机方案**：
  - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/双IMU与6PUS闭链运动学融合的六自由度状态估计研究报告.pdf`
  - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/核心数学公式推导.md`
  - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/真机实验方案.md`
  - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/研究报告.md`
- **前期源码与链路审计**：
  - `agent_docs/stages/dual_imu_6pus_state_estimation/source_data_link_audit_20261126.md`
- **文档整理与清理记录**：
  - `agent_docs/stages/dual_imu_6pus_state_estimation/markdown_cleanup_record_20261126.md`
- **机构运动学与标定协议**：
  - `bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml`
  - `docs/technical_guide/README_CN.md`
  - `docs/archive/uart_history/`
- **硬件规程与安全**：
  - `docs/operations/home.md`
  - `docs/operations/manual_recovery.md`
  - `docs/operations/force_shutdown_history.md`

---

## 7. 真机 A/B/C 主动稳定消融实验与论文数据

- 详细操作手册与命令行见：[docs/DUAL_IMU_6DOF_ABC_EXPERIMENT_GUIDE.md](docs/DUAL_IMU_6DOF_ABC_EXPERIMENT_GUIDE.md)
- 三组论文实验定量对比分析见：[docs/PAPER_ABC_EXPERIMENTAL_ANALYSIS.md](docs/PAPER_ABC_EXPERIMENTAL_ANALYSIS.md)
- 论文复现包（代码 + 三组原始数据 + 统一分析脚本）见：[docs/paper_dual_imu_6dof_abc/README.md](docs/paper_dual_imu_6dof_abc/README.md)

### 7.1 A/B/C 对照组定义与数据位置
- **实验 A（原始 Force）**：`mode3_dual_imu`（原生双 H30 四元数 + 3-DoF SO(3)/LADRC + 锁定 XYZ + 关节力内环）。数据：`docs/paper_dual_imu_6dof_abc/data/paper_exp_A_native_force_20261208/`
- **实验 B（原始 Force + 仅增加 M 闭链运动学融合）**：`mode3_m_task_space --fusion-only`（M 估计器闭链融合 + 与 A 相同的 3-DoF SO(3)/LADRC + 锁定 XYZ + 精确解析 IK + 关节力内环）。数据：`docs/paper_dual_imu_6dof_abc/data/paper_exp_B_m_fusion_20261210/`
- **实验 C（M 融合 + 6-DoF 位姿补偿与速度阻尼 Force）**：`mode3_m_task_space`（M 估计器 + 6-DoF 任务空间位姿补偿＋6 Hz 线/角速度阻尼 + `project_to_stroke` + 关节力内环）。数据：`docs/paper_dual_imu_6dof_abc/data/paper_exp_C_m_6dof_force_20261208/`

### 7.2 统一终端交互命令
可使用统一交互脚本 `bash bone_ws/scripts/run_ab_6dof_experiment.sh A|B|C <输出目录> --confirm-active 80` 执行（保持静止 2 s → 自然连续 ±10° 三轴人工扰动 → 按 `Enter` 停扰 → 静止记录 30 s 恢复窗 → 自动平滑退出至 Mode 0）。
