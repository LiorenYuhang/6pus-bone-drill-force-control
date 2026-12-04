# Stage Real-0：6PUS 双 IMU 六自由度主动稳定真机部署准备与安全审查报告

> **阶段安全声明**：本阶段（Stage Real-0）严格执行**零真机连接、零物理串口写入、零电机动作、零 HOME 执行、零视觉传感器引入**。所有动态回归均仅通过 Linux 虚拟 PTY（`/dev/pts/*`）完成；物理串口 `/dev/ttyUSB0`、`/dev/ttyACM0`、`/dev/ttyACM1` 仅作只读元数据与 `fuser` 空闲核查，修改时间戳全程未变化。

---

## 一、仿真与真机代码边界及零真值泄漏审计

本工程仅使用 **Base IMU（H30）**、**Platform IMU（H30）** 与 **六轴电机编码器反馈**，不包含任何 RealSense、AprilTag 或视觉定位模块。通过静态 AST 扫描（`preflight_check.py`）与人工逐行复核，代码边界划分如下：

| 层级 | 模块路径 | 真机/仿真复用状态 | 职责与隔离边界 |
| :--- | :--- | :--- | :--- |
| **原工程真实控制核心** | `bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py` | **100% 原样复用** | Parent 50 Hz 生命周期状态机、IPC、停机与安全报告 |
| **原工程真实驱动/PID** | `mode3_process_child.py`、`j14_uart_child_main.py`、`force_lifecycle.py`、`j7_real_uart_adapter.py` | **100% 原样复用** | 真实 `JointPositionForcePID` (`Kp=8000/Ki=6000/Kd=1000`)、二进制 INSIM 串口协议、Mode0↔Mode3 切换、三观测锚定退出、100 ms IMU 新鲜度与 ±50 N / 1500 mA / `[200,1800]` 步保护 |
| **原工程桥接与估计器** | `mode3_process_bridge.py`、`stage_g/estimator.py`、`dynamic_experiments/collect_dynamic.py` | **100% 原样复用** | ROS2 关节反馈桥接、解析 FK、`QuantizedHoldVelocity` 稳态判定、双 IMU+FK 只读状态估计与遥测采集 |
| **原工程姿态控制** | `MeasuredMountAttitude`（`mode3_dual_imu.yaml`） | **100% 原样复用** | 原 Force 三轴 LADRC + Base SO(3) 前馈，增益原样保留 |
| **共享部署算法层** | `stage_sim3/deploy_core.py`、`stage_sim3/deploy_plan.py` | **SIL 与真机共享** | `DecoupledXYZController` 与 `StageSim3DeployPlan` / `SafeDeployCoordinator`，仅消费因果 ROS2 `/pus6/stage_d/task_state` |
| **真机部署适配层** | `stage_real0/bootstrap_real0.py`、`profiles.py`、`preflight_check.py`、`preflight_real0.sh`、`run_real_deploy.py` | **Stage Real-0 新增** | 独立 Fail-Closed 启动入口、保守分步参数包、硬件安全上限校核与只读启动前检查 |
| **仅仿真硬件替代层** | `stage_sim3/sim_plant_physics.py`、`sim_uart_emulator.py`、`sim_hardware_daemon.py`、`run_deploy.py` | **仅 SIL 使用** | 仅替代物理 6PUS 机构、LAF50 电机固件与 H30 IMU 硬件；真机路径完全不导入 |

**零真值泄漏审计结果**：`preflight_check.py` 对 `deploy_core.py`、`deploy_plan.py`、`profiles.py`、`run_real_deploy.py` 执行 AST 导入检查，确认**零导入** `sim_plant_physics`、`sim_uart_emulator`、`sim_hardware_daemon`、`pyrealsense2`、`apriltag`、`cv2`，控制器输入严格限定为因果 ROS2 传感器话题。

---

## 二、NUC13 真机运行环境实地核查

对当前目标宿主机 `lyapunov-NUC13ANKi5` 执行只读核查并对照历史真机日志 `Stage_G22_active_20261129_203507`，实测结果如下：

| 检查维度 | 实测状态 | 风险评估与处置要求 |
| :--- | :--- | :--- |
| **OS / 内核 / CPU** | Ubuntu 24.04 (`7.0.0-44-generic PREEMPT_DYNAMIC`)，Intel i5-1340P（12 核 16 线程，最高 4.6 GHz） | 算力充足，但存在 P/E 混合核迁移风险 |
| **CPU 调频策略** | `scaling_governor = powersave`（当前频率缩放 37%） | **高风险告警**：易触发 338–580 ms 偶发卡顿与 IMU stale；真机前必须切换为 `performance` |
| **后台重负载进程** | `camera_server.py` 常驻 52.3% CPU；远程 `ToDesk_Session` 突发近 100% CPU | **阻塞项**：真机测试前必须停止 `camera_server.py` 与无关视频会话 |
| **实时权限与句柄** | `ulimit -r = 0`（普通 CFS 调度），`ulimit -n = 1048576`，用户 `lyapunov` 已在 `dialout` 组 | 串口权限完备；`SafeDeployCoordinator` 需维持 <2 ms 节拍冗余 |
| **ROS2 与依赖** | ROS2 Jazzy，默认 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`；`h30_imu_node`、`pus6_*` 全部就位；`numpy 1.26.4 / scipy 1.11.4 / pyserial 3.5` | 启动脚本强制锁定 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 与单线程 BLAS (`=1`) |
| **持久化串口与锁** | Motor `usb-1a86_USB_Serial-if00-port0 → ttyUSB0 (ch341-uart)`；Base IMU `5B32028000 → ttyACM0 (cdc_acm)`；Platform IMU `5B0B029000 → ttyACM1 (cdc_acm)`；`/var/lock/LCK*` 无残留，三口 `fuser` 均空闲 | 串口映射与历史真机一致，杜绝按 `/dev/ttyUSB*` 序号猜测 |
| **历史真机传感与日志 I/O** | 历史真机 H30 双 IMU 实测 **208.5 Hz**（最大间隔 16.2 ms），关节反馈 **50.2 Hz**（最大间隔 35.1 ms）；`estimator_state.jsonl` 54 s 写入 **97.89 MB（~1.8 MB/s）**；NVMe 剩余 312 GB，`/dev/shm` 仅占 1% | 20–30 s 真机实验磁盘余量充足，但须防止桌面重负载引发刷盘抖动 |
| **Parent 计算耗时改善** | 历史 `Stage_G22_active`（SLSQP）Parent `p50=6.59 ms / max=54.64 ms / missed=219`，Child IMU 龄期高达 `83.5 ms`；当前 `SafeDeployCoordinator` 降至 `p50=1.2–1.8 ms / missed=0`，Child IMU 最大龄期 `16.6–33.4 ms` | 实时余量提升约 5 倍，显著降低 100 ms IMU stale 触发概率 |

---

## 三、端到端真机安全审查（保护机制零放宽）

逐行核查 `mode3_process_runtime.py`、`mode3_process_child.py`、`mode3_process_bridge.py`、`mode3_process_policy.py`、`force_lifecycle.py`、`deploy_plan.py` 与 `run_real_deploy.py`，确认全部原生保护完好且未被放宽：

| 安全保护项 | 实现位置 | 审查约束与阈值 | 核查结论 |
| :--- | :--- | :--- | :---: |
| **启动单所有权与串口占用检查** | `run_real_deploy.py`、`mode3_dual_imu.py` | 仅认 `/dev/serial/by-id/*`；`fuser` 检查三串口空闲；ROS 校验 `joint_feedback=0`、`imu=1`、`task_state=1` | **PASS** |
| **默认 Fail-Closed 与 Stage Real-0 硬锁** | `run_real_deploy.py` (`REAL_HARDWARE_EXECUTION_UNLOCKED = False`) | 默认仅 `dry-run-plan`；Stage Real-0 下任何 `--transport real-hardware` 请求均以退出码 3 拦截且零串口打开；虚拟 PTY 路径硬限制 `/dev/pts/*` | **PASS** |
| **禁止自动 HOME / 自动重试** | `run_real_deploy.py`、`force_lifecycle.py` | 全程 `automatic_home=False`；失 ACK 写帧绝不自动重试 | **PASS** |
| **Mode 0 → Mode 3 无扰切换** | `mode3_process_child.py` (`_enter`) | 逐轴读保持力偏置 `hold_forces_g`，逐轴切 Mode 3 后回读 `0x25==3` 且 `0x27==hold`；任意轴切换位移 `> 6 步` 立即熔断 | **PASS** |
| **六轴完整反馈与故障/电流保护** | `mode3_process_child.py` (`_ingest`) | 强制 6 轴状态全齐、200 ms 反馈新鲜度、电机故障码非零熔断、主机电流限幅 `1500 mA`、轴向力限幅 `±50 N` (`RATED_AXIAL_FORCE_N=50.0`)、在线周期回读 `0x25/0x27` | **PASS** |
| **位置 / 速度 / 加速度 / 姿态优先约束** | `deploy_plan.py` (`SafeDeployCoordinator`) + `mode3_process_child.py` | 双重校验 `[200, 1800]` 步与设备 `0x23/0x24` 限位；`SafeDeployCoordinator` 严格满足 `_bounds(dt)` 制动距离、`vmax`、`amax`，且姿态优先；`profiles.py` 额外设定真机参数硬上限 | **PASS** |
| **100 ms 双 IMU 新鲜度保护** | `mode3_dual_imu.yaml`、`run_real.py` (`LiveSource.task`)、`mode3_process_child.py` (`validate_imu_timestamps`) | Parent 与 Child 双向强制 `max_base_imu_age_s = 0.1 s`、`max_platform_imu_age_s = 0.1 s`，且校验原始计算时间戳不被监控样本篡改 | **PASS** |
| **Runout 与 Final Hold 收尾** | `mode3_process_runtime.py`、`mode3_process_bridge.py` | `CommonPathStop`（+ 可选 `SmoothReturn`）平滑减速，超时 6 s 熔断；`final_hold` 保持 `2 步`、`0.05 mm/s`（`QuantizedHoldVelocity`）、连续 `4 s` 稳定（超时 `20 s`） | **PASS** |
| **Mode 0 锚定退出与串口关闭** | `force_lifecycle.py` (`finish_force_control`)、`mode3_process_child.py` (`close`) | 故障或正常结束均先回拉保持偏置，再逐轴切 Mode 0 并以当前测量位置为锚点，完成 3 次观测静止确认（`MODE0_ANCHORED_OBSERVED`）后关闭串口；未确认则报告 `exit_unconfirmed` | **PASS** |

---

## 四、真机部署架构图

```mermaid
flowchart TD
    OP["操作员终端 (Stage Real-0 Fail-Closed 入口: run_real_deploy.py)"] --> PF["只读启动前检查 (preflight_real0.sh / preflight_check.py)"]
    PF -->|"PASS + 显式解锁与确认 (Stage Real-1)"| IMU_B["Base H30 IMU (by-id 5B32028000 / 460800bps / 200Hz)"]
    PF -->|"PASS + 显式解锁与确认 (Stage Real-1)"| IMU_P["Platform H30 IMU (by-id 5B0B029000 / 460800bps / 200Hz)"]
    IMU_B -->|"/pus6/imu_base/data"| EST["只读双 IMU+FK 状态估计器 (stage_g/estimator.py)"]
    IMU_P -->|"/pus6/imu_platform/data"| EST
    IMU_B -->|"/pus6/imu_base/data"| PAR["Parent 50Hz 规划与协调 (StageSim3DeployPlan)"]
    IMU_P -->|"/pus6/imu_platform/data"| PAR
    EST -->|"/pus6/stage_d/task_state"| PAR
    PAR -->|"原生 LADRC 姿态 + DecoupledXYZController + SafeDeployCoordinator"| CHD["UART Child 50Hz (JointPositionForcePID + 保护联锁)"]
    CHD -->|"二进制 INSIM 0x55AA / 921600bps (by-id USB_Serial-if00)"| MOT["6× LAF50-024D 推杆 (Mode 0 ↔ Mode 3)"]
    MOT -->|"六轴编码器/电流/力/故障反馈"| CHD
    CHD -->|"IPC 反馈"| BRG["Feedback Bridge (解析 FK + QuantizedHoldVelocity)"]
    BRG -->|"/pus6/joint_feedback/timed (50Hz)"| EST
    BRG -->|"tracking.jsonl + hold_complete"| PAR
    BRG -->|"遥测汇总"| COL["动态数据采集器 (collect_dynamic.py)"]
    IMU_B --> COL
    IMU_P --> COL
```

> **架构隔离说明**：在 SIL 验证中，仅用 `sim_hardware_daemon.py` + `sim_uart_emulator.py`（`/dev/pts/N`）替代图中 `Base/Platform H30 IMU` 与 `6× LAF50-024D` 三个物理节点；`Estimator`、`Collector`、`Parent`、`UART Child` 与 `Feedback Bridge` 五个 ROS2/多进程节点与真机部署完全一致。

---

## 五、SIL 与真机参数对照表

真机首次实验**严禁**直接使用 SIL 全套基准增益；`stage_real0/profiles.py` 将保守初值与硬安全上限代码化固化：

| 参数类别 / 参数名 | Stage Sim-3 SIL 基准值 | 真机首次保守初值 (`Stage Real-0/1`) | 真机硬安全上限 (`profiles.py`) | 设计依据与保护说明 |
| :--- | :---: | :---: | :---: | :--- |
| **原生姿态 LADRC ($b_0/\omega_c/\omega_o/u_{\lim}$)** | 原样保留 | **原样保留** | 锁定不可改 | 完整保留 `mode3_dual_imu.yaml` 已验证姿态基线 |
| **原生关节力位 PID ($K_p/K_i/K_d$)** | `8000 / 6000 / 1000` | **原样保留** | 锁定不可改 | 与真机 `execution_model.json` 闭环动力学一致 |
| **前馈增益 `k_ff` (X, Y, Z)** | `(0.55, 0.55, 0.35)` | **`(0.35, 0.35, 0.20)`**（分轴启停） | `(0.60, 0.60, 0.40)` | Step 3 仅 Y=0.35；降低 36%–43% 防超调与 Axis-2 偏航耦合 |
| **相位超前 `tau_lead_s` (X, Y, Z)** | `(0.08, 0.08, 0.06) s` | **`(0.06, 0.06, 0.05) s`** | `(0.10, 0.10, 0.08) s` | 降低高频放大，留足真机相位裕度 |
| **天棚阻尼 `kd_skyhook` (X, Y, Z)** | `(0.012, 0.012, 0.008)` | **`(0.008, 0.008, 0.005)`** | `(0.020, 0.020, 0.015)` | 抑制反作用力耦合且不挤占速度包络 |
| **高通/谐振频率 `f_hp / f_n / zeta`** | `0.35 Hz / 0.65 Hz / 0.70` | **`0.35 Hz / 0.65 Hz / 0.70`** | 固定零直流增益 | 严格隔直，杜绝重力残差积分漂移 |
| **平移偏置限幅 `p_limit_m` (X, Y, Z)** | `(10, 10, 5) mm` | **`(6, 6, 4) mm`** | `(10, 10, 6) mm` | Step 3 严格限制 Y ≤ 6 mm（±240 步），优先保障姿态行程 |
| **加速度死区 `acc_deadband_m_s2`** | `0.025 m/s²` | **`0.030 m/s²`** | `≥ 0.025 m/s²` | 抬高 20% 死区，适应真机底座微振与 H30 实测底噪 |
| **参考速度/加速度上限 `vmax / amax`** | `0.025 m/s / 0.250 m/s²` | **`0.015 m/s / 0.120 m/s²`** | `0.025 m/s / 0.250 m/s²` | 仅为物理推杆 30 mm/s 限速的一半，柔和启动 |
| **基线/测试时长 `baseline / duration`** | `2.0 s / 6.0 s` | **`5.0 s / 20.0 s`** | `[1..10] s / [4..30] s` | 5 s 静态基线采集充分；20 s 覆盖完整稳态与手持观察 |
| **底层硬保护（力/电流/行程/IMU 龄期）** | `±50 N / 1500 mA / [200,1800] 步 / 100 ms` | **原样保留** | 严禁放宽 | 任何工况下由 UART Child 独立硬执行 |

---

## 六、真机启动前检查脚本与首次真机测试操作手册

### 1. 真机启动前只读检查脚本

每次通电与实验前，必须先运行只读启动前检查脚本（不打开任何物理串口、不触发任何电机或 IMU 驱动）：

```bash
bash agent_docs/stages/dual_imu_6pus_state_estimation/stage_real0/preflight_real0.sh \
  --json-out /tmp/preflight_latest.json
```

**放行门禁**：必须满足 `fails=0` 且 `warns=0`（即 `scaling_governor=performance`、无 ≥15% CPU 后台重负载进程、三持久化串口 `fuser` 均空闲、无残留控制进程、标定与安全常量哈希一致）。另外可在零硬件风险下随时演练参数计划：

```bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/stage_real0/run_real_deploy.py \
  --profile step1_shadow --transport dry-run-plan
```

### 2. 分阶段首次真机测试规程（Step 1 → Step 4）

> **前置人工安全检查（每步通用）**：① 急停电源开关触手可及；② 机构周围无干涉、六轴推杆初始位于 `[400, 1600]` 步附近（严禁自动 `HOME`）；③ 仅在未来 Stage Real-1 评审通过后，由人工显式解锁 `REAL_HARDWARE_EXECUTION_UNLOCKED` 并配合 `--transport real-hardware --arm-physical-hardware --operator-ack CONFIRM_NO_HOME_6PUS_REAL` 执行。

#### Step 1：原 Force 姿态控制 + XYZ Shadow Mode（`step1_shadow`，20 s）
- **进入条件**：`preflight_real0.sh` 全绿（`0 fails, 0 warns`）；操作员确认急停与空间净空；六轴处于 Mode 0。
- **操作流程**：启动 `step1_shadow`（`shadow_mode=True`，仅计算并记录 XYZ 偏置，零平移指令下发）。前 5 s 基座静止完成静态基线采集；后 20 s 先静止 10 s，再轻幅手持摆动基座 7 s，最后 3 s 保持静止等待 `runout → final_hold → Mode 0`。
- **退出与通过指标**：`outcome=motion_complete` 且 `all_mode0_exit_confirmed=true`；0 故障；Child 最大 IMU 龄期 `< 60 ms`；静止段 Shadow `p_offset` RMS `< 0.1 mm`；姿态残差与历史 Force 基线一致；`Imax < 400 mA`。
- **失败回退**：立即写入 `stop_request.json` 或按 `Ctrl+C`；核实 Mode 0 三观测退出后排查 IMU/估计器日志，**禁止进入 Step 2**。

#### Step 2：保守 XYZ 零扰动静止测试（`step2_zero_conservative`，20 s）
- **进入条件**：Step 1 全部通过；基座稳固静置于工作台面（零外部扰动）。
- **操作流程**：启动 `step2_zero_conservative`（`k_ff=(0.35,0.35,0.20)`、`p_limit=(6,6,4) mm`、`acc_deadband=0.030 m/s²`），全程 20 s 禁止触碰机构，观察编码器与电流。
- **退出与通过指标**：`motion_complete` + `Mode 0` 锚定确认；**六轴实际推杆峰峰值 `PTP < 5 步`（0.125 mm）**；无 0.20 Hz 低频自激振荡；`Imax < 300 mA`。
- **失败回退**：若出现自主爬行或 `PTP ≥ 5 步`，立即停机并退回 **Step 1 Shadow Mode**，排查底座静态加速度残差与死区阈值。

#### Step 3：单轴 Y 保守主动抑振测试（`step3_single_y`，20 s）
- **进入条件**：Step 2 通过（静止 `PTP < 5 步` 且无自激）。
- **操作流程**：启动 `step3_single_y`（**仅开放 Y 轴**，`active_axes=(1,)`，`k_ff=(0, 0.35, 0)`，`tau_lead=(0, 0.06, 0)`，`kd=(0, 0.008, 0)`，`p_limit=6 mm`）。5 s 静止基线后，手持基座沿 Y 轴施加小幅（±3~5 mm、1.0–2.0 Hz）平缓往复晃动 12 s；最后 3 s 停止晃动保持静止，等待 `runout → final_hold → Mode 0`。
- **退出与通过指标**：`motion_complete` + `Mode 0` 锚定确认；带内（0.8–2.5 Hz）Y 轴动平台/基座加速度 RMS 比值 `< 1.0`；姿态 RMS Roll/Pitch `< 0.3°`、Yaw `< 0.8°`；停止晃动后无“先右补后左反弹”迟滞回弹；`Imax < 600 mA`。
- **失败回退**：停止手持扰动并保持静止或触发软停机；若出现振荡、反相放大或姿态恶化 `> 0.5°`，立即退回 **Step 1 Shadow Mode** 并核查 Y 轴外参符号。

#### Step 4：单轴 X → 单轴 Z → XYZ 联合分步验证（`step4a` / `step4b` / `step4c`，各 20 s）
- **Step 4a (`step4a_single_x`)**：Step 3 通过后仅开放 X 轴（`k_ff=0.35, p_limit=6 mm`），轻幅 X 向晃动；要求 X 轴带内加速度比 `< 1.0`、Roll/Pitch `< 0.3°`、`Imax < 600 mA`。失败退回 Step 3。
- **Step 4b (`step4b_single_z`)**：Step 4a 通过且确认 Z 向静态重力残差 `< 0.05 m/s²` 后，仅开放 Z 轴（`k_ff=0.20, p_limit=4 mm`），轻幅 Z 向晃动；要求 Z 轴带内加速度比 `< 1.0`、Axis-2 慢速轴激发的 Yaw 耦合 `< 0.8°`、`Imax < 700 mA`。若 Z 轴激发偏航抖动或大电流，关闭 Z 轴退回 XY 平面。
- **Step 4c (`step4c_xyz_conservative`)**：Step 3/4a/4b 全部单轴通过后，开放三轴联合（`k_ff=(0.35,0.35,0.20)`、`p_limit=(6,6,4) mm`），进行轻幅三维平移及 6-DoF 组合晃动；要求三轴带内加速度比均 `< 1.0`、姿态稳定度不劣于基线、`Imax < 800 mA`、零限位触发。失败退回 Step 3 或 XY-only。

---

## 七、故障回退与安全退出说明

| 退出级别 | 触发方式 / 故障场景 | 系统自动响应链 | 人工核验与恢复要求 |
| :--- | :--- | :--- | :--- |
| **L1：正常收尾** | 达到预定 `duration` | `stabilize → runout (CommonPathStop) → final_hold (≤2 步, ≤0.05 mm/s 持续 4 s) → Mode 0 锚定（三观测）→ 关闭串口` | 检查 `experiment_report.json` 确认 `all_mode0_exit_confirmed=true` 与 `serial_closed=true` |
| **L2：操作员软停机** | 终端 `Ctrl+C`（`SIGINT`）或写入 `<out>/control/stop_request.json` | Parent 立即向 Child 下发 `operator_stopped`；Child 保持偏置回拉后执行 `finish_force_control` 锚定 Mode 0 并关闭串口 | **禁止**直接 `kill -9` UART Child；等待 `STAGE_REAL0_RUN_COMPLETE` 输出并确认 `mode0_exit=True` |
| **L3：软件自动熔断** | 100 ms IMU/状态超时、UART 失 ACK、单轴位移 >6 步、电流 >1500 mA、故障码非零、越 `[200,1800]` 步 | Child 立即锁存故障拒收新指令，执行 `recover_holding_bias` + `finish_force_control` 切 Mode 0 锚定并落盘 `fault_snapshot.json` | 若 `all_mode0_exit_confirmed=false`（输出 `exit_unconfirmed`），**严禁自动重连或重试**，按 L4 人工独立停机 |
| **L4：硬件急停** | USB 物理掉线、主机死机、机构异常响动或 `exit_unconfirmed` | 立即拍下独立硬件急停开关切断驱动电源 | 断电检查机械位置与接线；严禁在未查明 `fault_snapshot.json` 前再次通电进入 Mode 3 |

---

## 八、Stage Real-0 可执行测试结果、未解决问题与准入结论

### 1. 本阶段实测结果汇总（全过程 `physical_hardware_write_count = 0`）

1. **只读启动前检查（`preflight_real0.sh`）**：`PASS_WITH_WARNINGS (fails=0, warns=1)` —— 代码边界、标定/安全配置、安全不变量与 Fail-Closed 硬锁、三串口只读空闲、零残留进程、ROS2/Python 依赖均 **PASS**；唯一 **WARN** 精准捕获 NUC13 的 `powersave` 调频策略与 2 个高 CPU 后台进程（`camera_server.py` 52.3%、`ToDesk_Session` 突发 ~100%）。
2. **Fail-Closed 联锁与边界单元测试（`test_real0_safety.py`）**：**5/5 PASS**（验证默认拒绝执行、Stage Real-0 强制拦截 `--transport real-hardware` 返回码 3、虚拟 PTY 拒绝物理串口路径、Step 1–4 硬上限校验、零直流/死区/NaN 安全及协调器严格约束，全程物理串口 `mtime/ctime` 零变化）。
3. **新真机部署入口（`run_real_deploy.py`）全 6 组保守配置虚拟 PTY 闭环回归**：

| Stage Real-0 配置 | 激励工况 | 生命周期结果 | 位置抑振 X/Y/Z | 加速度抑振 X/Y/Z | 姿态 RMS R/P/Y [deg] | 最大 PTP [步] | Imax [mA] | Child IMU 最大龄期 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `step1_shadow` | `xyz_combined` | **PASS** (`motion_complete`, `mode0=True`) | `0.0 / 0.0 / 0.0%` | `0.0 / 0.0 / 0.0%` | `0.000 / 0.000 / 0.000` | **0** | 111 | 19.2 ms |
| `step2_zero_conservative` | `zero` | **PASS** (`motion_complete`, `mode0=True`) | `0.0 / 0.0 / 0.0%` | `0.0 / 0.0 / 0.0%` | `0.000 / 0.000 / 0.000` | **0** | 111 | 22.0 ms |
| `step3_single_y` (`k_ff=0.35, 6mm`) | `single_y` | **PASS** (`motion_complete`, `mode0=True`) | `0.0 / +12.4 / 0.0%` | `0.0 / +12.4 / 0.0%` | `0.036 / 0.020 / 0.151` | 25 | 176 | 17.8 ms |
| `step4a_single_x` (`k_ff=0.35, 6mm`) | `single_x` | **PASS** (`motion_complete`, `mode0=True`) | `+12.2 / 0.0 / 0.0%` | `+12.2 / 0.0 / 0.0%` | `0.033 / 0.029 / 0.076` | 17 | 162 | 33.4 ms |
| `step4b_single_z` (`k_ff=0.20, 4mm`) | `single_z` | **PASS** (`motion_complete`, `mode0=True`) | `0.0 / — / +6.7%` | `0.0 / 0.0 / +6.8%` | `0.029 / 0.102 / 0.246` | 44 | 216 | 28.3 ms |
| `step4c_xyz_conservative` | `xyz_combined` | **PASS** (`motion_complete`, `mode0=True`) | **`+14.2 / +12.5 / +6.4%`** | **`+14.4 / +12.8 / +6.6%`** | `0.034 / 0.086 / 0.236` | 54 | 233 | 16.6 ms |

### 2. 未解决问题与明确准入结论

**最终结论：当前软件架构、控制算法与安全机制已准备就绪，但宿主机存在 2 项明确的环境运行阻塞项——在清除阻塞项前【暂不直接进入】通电真机测试；清除阻塞项且 `preflight_real0.sh` 全绿（`0 fails, 0 warns`）后，【具备进入第一次保守真机验证（Step 1 Shadow → Step 2 Zero → Step 3 Y-only）】的条件。**

| 编号 | 具体阻塞项 / 待解决问题 | 影响 | 明确解决方法 |
| :---: | :--- | :--- | :--- |
| **B1（硬阻塞）** | NUC13 当前 `scaling_governor=powersave` 且运行 `camera_server.py`（52% CPU）与 `ToDesk_Session`（~100% CPU） | 本阶段虚拟回归中再次观测到 2 次宿主抢占导致的 100 ms IMU/状态超时熔断（均安全退出 Mode 0），真机上会导致无故中断 | 1. 停止 `camera_server.py` 与无关视频/浏览器进程；2. 执行 `sudo cpupower frequency-set -g performance`；3. 复跑 `preflight_real0.sh` 确认 `0 fails, 0 warns` |
| **B2（硬阻塞）** | `run_real_deploy.py` 中 `REAL_HARDWARE_EXECUTION_UNLOCKED = False`（Stage Real-0 安全硬锁） | 按本阶段禁令阻断物理串口访问 | 仅在进入 Stage Real-1 且 B1 清除、操作员就位并确认急停后，按双人/显式评审流程解锁并从 Step 1 Shadow Mode 起步 |
| **W1（待优化）** | `stage_g/estimator.py` 以 200 Hz 持续写入含 3.5 KB 协方差的 JSONL（~1.8 MB/s） | 20–30 s 实验在空闲 NVMe 上可控，但高负载下加剧刷盘抖动 | 后续 Stage Real-1 视实测负载评估协方差降频落盘（当前遵守不修改已验证估计器约束，暂保持原样） |
| **W2（物理约束）** | 实测 2 号轴闭环速率偏慢（`1.97 s⁻¹`）导致 Z/XYZ 运动耦合约 `0.24°–0.49°` Yaw | 属真机物理执行器异构特性 | Step 4b/4c 保持低 Z 增益（`k_ff_z=0.20, p_limit_z=4 mm`），若真机 Yaw 耦合超 `0.8°` 则回退至 XY 平面控制 |
