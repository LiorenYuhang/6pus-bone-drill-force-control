# Dual Gyro 三轴姿态 PID 接入预检 · NUC13 · 2026-12-03

候选已在软件控制入口注入三轴反馈，并在 NUC13 完成真实双 IMU 与六轴编码器的只读并行对照。实际执行器影响为零。步骤五及真机 A/B 尚未开始。

## 工程与实际信号链

主机 NUC13ANKi5，Ubuntu 24.04.5，ROS 2 Jazzy，当前分支 `research/dual-imu-6pus-state-estimation`。开始时默认域无业务节点、无 IMU 或编码器话题，三串口均空闲且持久设备名存在。本次只读运行在本机 DDS 域 77 启动两路 H30，订阅 `/pus6/imu_base/data` 与 `/pus6/imu_platform/data`，类型为 `sensor_msgs/msg/Imu`，SensorDataQoS。结束时先停止在本次会话中新建的进程并关闭串口。H30 只读接收，编码器侧只发送 `0x31` 读寄存器请求。该诊断扫描不发布合成的 Mode 3 或 Force 交接消息。

A08.7 的现场链为外层 `MeasuredMountAttitude` LADRC 加内层关节 PID，原生 CCSV Shadow 不进入控制。这个版本使用工程内现有 `ForceActiveStabilizationNode` 的 Classical 三轴姿态 PID，沿用 `active_stabilization_joint_force_v2.yaml` 及其已有的差分 IK、关节 PID、Force 限幅、固定滞后和暂停策略。控制候选从正常 `/pus6/joint_feedback/timed` 接收 `pus6_msgs/msg/TimedJointFeedback`。通过原校验后使用每轴 RX、实测档位和故障码建立姿态锚点。配置与历史 Shadow 均保留。

## 坐标、有效性与模式

两路陀螺用各自固定 Bias 与实际标定旋转转到机械 \(B,P\)，从已到齐的闭链 FK 锚点推进 \(R_{BP}^+ = \exp(-[\omega_B]_\times\Delta t)R_{BP}\exp([\omega_P]_\times\Delta t)\)。每轴用历史 100 ms 接收戳拟合。取输入可用时间为本机接收时间，IMU 的源时间按同一回调的 ROS 时钟年龄换到单调时钟。H30 此戳是主机发布戳，UART RX 也为主机时刻。设备间硬件同步未获得。

PID 的世界基准以启用时基座姿态为参考。以 \(C_B\big(Q_{B,0}^{-1}Q_B(t_q)\big)C_B^T\) 得当前基座相对姿态，并以可用基座角速度短时推至控制读取时刻。消费时刻 \(R_{WP}=R_{WB}R_{BP}\)，世界角速度为 \(R_{WP}\omega_P\)。由原有平台四元数入口的逆变换构造等效四元数，使原 PID 得到该世界姿态。原 Base 前馈和 PID 的离散更新节拍仍走原固定滞后路径。该候选只替换平台姿态反馈，保持 XYZ 和关节执行接口原样。日志分别保留传播状态戳、消费戳、状态龄、锚点序号、两路 gyro 源戳、世界/相对姿态、世界角速度和有效标志。

| 启动参数 | 实际行为 |
|---|---|
| `pid` | 使用原平台姿态。软件对原 PID 输出逐元素一致 |
| `shadow` | 并行计算 Dual Gyro 与原反馈差，实际 PID 输入仍用原反馈 |
| `pid_dual_gyro` | 通过有效检查后，候选 PID 采用合成的世界姿态。当前启动器只开放 dry-run |

任一 gyro 在 25 ms 之外、源戳未来或回退、Base 姿态超时、六轴故障、编码器过期或 FK 不成立均排除候选反馈。软件测试曾复现坏 IMU 之后下一次编码器到达过早恢复候选的问题，现已使坏输入失效的通道必须等到新的有效样本。开始使用后，如消费发现失效，锁回原 PID，重新采集控制参考才会解除。若原 IMU 路也失效，沿用原节点的姿态暂停、关节保持或故障退出。将原反馈与替换反馈的单轴差与原三轴 PID 残差限幅比较，防止切换时把量级超过原修正预算的反馈直接交给 PID/D 项；当前配置为每轴 0.5°。这项约束影响 B 的可用率，未据回放调高。

## NUC 只读实时结果

最终 25 s 采集。模式读取前后均为六轴 Mode 0，首批档位 `[1001,1004,999,1001,1000,999]`。采集文件见 [summary.json](../results/dual_imu_6pus_state_estimation/dual_gyro_attitude_shadow_20261203_180743/summary.json) 和 [原始 JSONL](../results/dual_imu_6pus_state_estimation/dual_gyro_attitude_shadow_20261203_180743/comparison.jsonl)。

| 指标 | 实测 |
|---|---:|
| Base / Platform 陀螺与姿态 | 199.37 / 199.35 Hz |
| 每路陀螺主机 header 倒序 / 间隔大于 10 ms | 0 / 1 |
| 完成位置批次 / 有记录批次 | 1191 / 1189 |
| 编码器扫描频率 / 六轴 RX 跨度 P95 | 47.74 Hz / 16.40 ms |
| 对照任务频率 / 新有效对照 | 49.96 Hz / 1163 ÷ 1246 |
| 编码器 FK 回调 P99 / 最大 | 3.88 / 5.02 ms |
| 对照任务耗时 P99 / 最大 | 1.90 / 4.69 ms |
| 有效实时估计状态龄 P50 / P95 / P99 / 最大 | 2.23 / 4.36 / 4.86 / 17.63 ms |
| 两端 gyro 源戳差 P95 | 3.81 ms |
| 静止世界姿态两路差角 P95 / 最大 | 0.112° / 0.196° |
| 只读进程平均 CPU / 峰值 RSS | 单核 47.86% / 93,348 KiB |

83 个未形成新有效对照的时钟中，68 个没有新编码器查询时刻，9 个 FK 尚不可用，2 个初始化，2 个原 IMU 询问未取得双侧时间括区，2 个 gyro 不可用。编码器序列中间遗漏 1 批。无设备级序号，IMU 间隙作为观察项，无法量出真实丢包率。此吞吐、CPU 和耗时来自只读扫描及并行 PID 计算，真实 Force UART 命令与进程调度负载未测。

## 离线与回退验证

隔离目录用 colcon 完成 `pus6_force_control` 构建。11 项候选测试及 8 项既有 Joint PID 测试通过。候选测试覆盖两路 IMU 缺失、源戳倒退、未来、过期、编码器故障、坐标和 XYZ 不变、切换与锁回。在真实控制节点的 mock `TimedJointFeedback` 入口验证了含 B 的控制周期更新差分 IK 滑块目标，失去候选后恢复原反馈。输出话题为 dry-run，保留原死区和限幅。A/B 评分另用两份合成 ROS bag 验证预设 1°/0.5° 条件返回 50% RMSE 降幅，此数只验证计算。软件验证 `hardware_write_count=0`。

五场 A08.7 原始日志因果回放结果如下。差角比较的是消费时刻候选与 30 ms 旧入口的控制反馈，包含时间口径差及估计差异，不能解读为真实姿态误差。结果见 [复算 JSONL](../results/dual_imu_6pus_state_estimation/dual_gyro_attitude_replay_20261203_180834.jsonl)。

| 会话 | 有效比较周期 | 差角 P95 | 超过既有单轴修正预算 |
|---|---:|---:|---:|
| Static | 1199 | 0.181° | 0 |
| Dyn 1 | 1199 | 1.040° | 253 |
| Dyn 2 | 1199 | 1.131° | 280 |
| Dyn 3 | 1198 | 1.585° | 816 |
| Base Push | 1198 | 0.548° | 78 |

因此现有动态记录不支持直接切换。满激励下的实时世界姿态一致性仍需在无执行器写入的状态下以原生消息路径和同时间独立参考核实。机械行程和急停的实际有效性、空载条件下主动模式的限幅、通信中断及安全退出仍待现场确认。首次主动反馈必须等待操作者明确确认。

## 启动、退出与 A/B 操作

以下命令从研究工程根目录运行。真实静止旁路直接运行第一条。候选控制启动器默认以隔离本机 DDS 域、dry-run 和未使能启动，分别可选 A、旁路或 B 软件路径。候选若用于 Mock 控制周期，先准备同域 Mock 的有效 Mode 3 交接反馈，再显式调用原节点的 `~/enable`，只观察 dry-run 话题。两者均用 Ctrl-C 停止。旁路脚本只回收自己的两个 H30 进程，绝不发送模式或暂停指令。A/B 记录脚本只订阅话题，在该试验的同一 DDS 域运行。

```bash
bone_ws/scripts/run_dual_gyro_attitude_shadow.sh results/dual_imu_6pus_state_estimation/new_shadow 25
bone_ws/scripts/run_dual_gyro_attitude_candidate.sh pid
bone_ws/scripts/run_dual_gyro_attitude_candidate.sh shadow
bone_ws/scripts/run_dual_gyro_attitude_candidate.sh pid_dual_gyro
bone_ws/scripts/record_dual_gyro_attitude_ab.sh results/dual_imu_6pus_state_estimation/new_ab
```

首次获准试验只在空载且无人或动物参与的条件下进行。先确认 Mode 0、实际行程、控制限幅、急停和原所有者的停机回读。每组先用同一初始姿态、同一目标和同一冻结 PID 配置，分别做 Roll、Pitch、Yaw 单轴和低幅三轴组合。用同一外部施扰方式记录实际幅值、作用点、方向、起止和顺序。每场单独记录模式、工况、初始六轴及操作员确认。先用 A，随后在停止并重新采集相同参考后使用 B。若出现回退、饱和或异常，保留当场记录并单列；不得把全过程都标为 B。结束确认原控制所有者报告正常退出及各轴回读。

Bag 同步记录两路原始 IMU、实际六轴状态、指令话题及 diagnostics。每个周期的诊断包含三轴参考、实际采用的世界姿态、PID P/I/D 和关节增量、时刻、状态龄、有效性、回退与限幅事件。用同一原生平台姿态评估两模式，平台传感器同时也是 A 的输入，因此其指标为传感器参考。下面的起止窗从第一条可评分周期起算，阈值为角度，恢复驻留为秒。填入现场记录的配对区间。

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/analyze.py ab A_BAG B_BAG --onset 2 --end 8 --window 15 --threshold 0.2 --dwell 0.5
```

输出 SO(3) 总角 RMSE、最大误差、分轴 RMSE 和恢复时间。抑制率定义为 \(1-\mathrm{RMSE}_B/\mathrm{RMSE}_A\) 并以百分比输出。含 A 回退的 B 扰动段不给纯 B 抑制率。恢复需误差进入指定阈值并连续满足驻留；未恢复保留空值。

[候选控制入口](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/controller.py) · [反馈与因果传播](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/feedback.py) · [评分程序](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/analyze.py)
