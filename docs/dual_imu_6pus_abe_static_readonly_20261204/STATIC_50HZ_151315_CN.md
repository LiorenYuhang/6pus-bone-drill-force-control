# NUC13 双 H30 与六轴只读 50 Hz A/B/E 静态 Shadow

2026-12-04，ROS 域 77，本机 DDS，静态采集 **120.0003 秒**。Shadow 与编码器驱动退出码均为 **0**。A、B、E 各自有效及共同有效均为 **5,986 / 5,999（99.78%）**，有效帧的查询时刻和编码器批次逐一一致。原始 13 个共同无效查询保留，其中 2 个原因为 FK 尚不可用，10 个为陀螺或状态时序检查失败，1 个为陀螺过期或缺失。按共同有效帧排除首 5 秒后，统计样本为 5,735 帧，覆盖 114.90 秒。

## 数据来源与 Force 依赖

| 输入 | 实际唯一发布者 | DDS 接收消息 | 接收平均 Hz | 发布至 Shadow 回调 P95，ms |
| --- | --- | ---: | ---: | ---: |
| `/pus6/imu_base/data` | `/pus6/imu_base/abe_static_base` | 23,985 | 199.869 | 6.442 |
| `/pus6/imu_platform/data` | `/pus6/imu_platform/abe_static_platform` | 23,983 | 199.855 | 7.184 |
| `/pus6/joint_feedback/timed` | `/pus6_motor_driver_node` | 6,000 | 49.999 | 2.865 |

两路 H30 分别通过 `5B32028000` 与 `5B0B029000` 的 USB 串口标识绑定到 Base 和 Platform，使用已安装的 H30 节点和 460800 baud。六轴使用现有 `read_only_feedback` 源码入口并显式设置 `--poll-rate 50`、`--duration 135`，使驱动覆盖 Shadow 的整个 120 秒窗口。驱动配置为 `read_only`、`write_rate_hz=0`、`auto_configure=false`。采集中 `/dev/ttyUSB0` 仅由该进程持有，退出后释放。硬件审计在整个驱动窗口记录 40,500 条 `0x30` 状态读取请求，重试、超时、协议错误和电机寄存器写入均为 0。Shadow 使用 `hardware/legacy`，保留 A/B/E 估计器及 Force 参数。

原 Force 的入口为 `mode3_process_runtime.run`，它经 J14 `ProcessClient` 建立 Unix `SOCK_SEQPACKET` 并将文件描述符交给 `pus6_force_control.mode3_process_bridge`。桥接端依赖 UART 子进程提供包含 `motion` 的反馈包，才沿原路径发布 `TimedJointFeedback`。该包来自 Mode 3 交接后的控制周期，携带 `send_force_cycle` 的回包。单独运行这个 Bridge 没有可读取的硬件反馈源。此次实测覆盖同话题、同消息类型的独立只读轮询，其逐轴时序和原 Force 回包链路分别成立。独立驱动消息里的 `force_mode_confirmed` 和 `force_hold_valid` 由通用发布函数赋值，本次没有用这些字段判断实际电机模式。 [Force 启动入口](../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py#L27) · [IPC 启动](../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py#L1335) · [Bridge 发布条件](../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_bridge.py#L55) · [回包来源](../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py#L260) · [只读入口](../../bone_ws/src/pus6_state_estimation/pus6_state_estimation/read_only_feedback.py#L22)

## 时间与数据完整性

- H30 的 `header.stamp` 在主机解析帧后由节点调用 `now()` 赋值。编码器逐轴时间戳由主机在逐轴读回复返回后记录，扫描包头由 ROS 端发布时打戳。原始记录分别保存这些时间戳、订阅回调的 ROS 时间和单调时间。设备内部的实际采样时刻没有出现在本次消息中。 [H30 时间戳](../../bone_ws/src/h30_imu/src/h30_imu_node.cpp#L79) · [六轴扫描](../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/six_motor_controller.py#L332)
- 编码器 6,000 个批次连续，序号 180–6,179，缺号 0、非零故障码 0，全部批次的逐轴主机时间戳有序。六轴首末接收跨度 P50/P95 为 13.674/14.415 ms，完整扫描耗时 P50/P95 为 16.475/17.313 ms。扫描结束到 Shadow 回调 P95 为 2.983 ms。各轴位置峰峰值为 `[0, 2, 0, 1, 1, 1]` 步。
- 共同统计窗内，状态协方差时间到查询时刻的年龄 P50/P95 为 0.909/6.963 ms，FK 锚点年龄为 7.441/9.200 ms。轴 1 和轴 6 在查询时的反馈年龄 P95 分别为 23.685 和 10.131 ms，三分支一致。编码器批次连续性可由序号核对。H30 消息没有逐帧序号，无法用该记录单独判断 IMU 丢包。

## 同输入静态对比

位姿 P95 基于各分支自身统计窗首 5 秒的均值，姿态用 SO(3) 相对旋转范数。首末变化采用统计窗首尾各 5 秒。速度为三维速度向量 RMS。

| 分支 | 相对姿态 P95，° | 相对平移 P95，mm | 速度 RMS，mm/s | 姿态首末变化，° | 平移首末变化，mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| A，V5.1 | 0.019086 | 0.062529 | 0.602921 | 0.003238 | 0.002753 |
| B，因果端点拟合与联合位姿 | 0.019371 | 0.063863 | 0.624235 | 0.003039 | 0.002998 |
| E，运动加权比力 | 0.019370 | 0.063837 | 0.624304 | 0.003039 | 0.002998 |

A 的三项静态散布指标在本条记录中最低。B 的姿态首末变化略小，速度 RMS 比 A 高约 3.5%。B 与 E 在该静态工况下接近。三支共同有效帧均保存完整 18 × 18 协方差。排除首 5 秒后的共同统计窗中，三支最小协方差特征值均约为 `2.29e-10`，首末 5 秒的标准差均值变化小于 0.0012 mm（位置）、0.024 mm/s（速度）和 0.00010°（姿态）。结果衡量本次配置下的静态估计稳定性。绝对位姿精度、动态排序和原 Force 回包条件下的表现仍需对应数据。

## 产物和离线复算

- [本次运行目录](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/) · [三路原始消息](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/run/events.jsonl) · [查询、状态、协方差和创新](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/run/states.jsonl) · [UART 审计](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/driver/driver_report.json)
- [静态位姿与速度图](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/analysis/static_drift.png) · [协方差与数据年龄图](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/analysis/static_covariance_and_age.png) · [CSV](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/analysis/static_metrics.csv) · [JSON](../../results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315/analysis/static_summary.json)

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
stage=agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204
source "$stage/env.sh"
run=results/dual_imu_6pus_state_estimation/abe_readonly_live_20261204_151315
python3 "$stage/static_diagnostics.py" "$run" --out "$run/recomputed_$(date +%Y%m%d_%H%M%S)"
```
