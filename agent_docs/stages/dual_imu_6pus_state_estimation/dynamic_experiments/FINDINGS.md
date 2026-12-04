# 动态实验 V1：频率、数据与安全核查

## 已确认的频率与时序

用户已更正：50 Hz，以原生代码为准。不存在将 E0 的 10 Hz 推断成系统上限的依据。

| 证据 | 控制更新 Hz | 完整六轴更新 Hz | 行数 | RX 首末跨度 p50 / p95 ms |
|---|---:|---:|---:|---:|
| 当前副本 20261107_132820 | 50.00029 | 50.00127 | 599 | 2.41410 / 2.64975 |
| 原工程只读查阅 20261122_174652 | 50.00005 | 50.00004 | 3529 | 2.50718 / 2.69997 |
| 历史 combined_pose 20261106_143627 | 47.73326 | 47.73335 | 9027 | 2.34859 / 2.54572 |

绝对源路径、逐轴频率、分位数、控制及反馈间隔在 `outputs/timing_v2/timing.json` / `rates.csv`。频率按 (N−1)/(末次−首次) 算，未用日志总耗时或“1/cycle_ms”冒充控制频率。

关键源码：

- `bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py:57`：PERIOD_NS=20_000_000；1248–1291 按 deadline 调度完整 UART cycle，超周期会重置 deadline；不是每秒轮询总共 50 个单轴。
- `bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py:69`：Parent 生成完整六轴 IK 参考，约 20 ms 周期；它与 Child 不是严格锁步，同一参考可能被消费一次或多次，command_seq 可追踪。
- `bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml:32`：姿态控制标称 50 Hz。
- `bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py:206`：本周期 PID 消费**上一轮**位置及逐轴 RX，随后 `send_force_cycle` 写六轴 0x27，再 ingest 新一轮状态；必须用 pid_input_cycle_seq、pid_input_rx_ns 区分输入和本周期输出后反馈。
- `bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_six_axis_servo_transport.py:921`：通过 drain_motion_feedbacks 收集状态，单次 drain 返回多个轴时赋予**相同** host received_ns。逐轴记录保留了软件接收/解析批次，不是设备采样时刻。
- `bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_feedback_bridge.py:245`：TimedJointFeedback 转发原始逐轴 RX、同周期 raw_steps/current/fault/force/temp；258 仅非 Mode3 发布 TimedJointCommand。
- `bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_feedback_bridge.py:40` 与 `j14_process_uart.py:843`：完整 force/current/temp 来源转发；缺失 legacy 字段不应被解释为有效零。
- `bone_ws/src/pus6_msgs/msg/TimedJointFeedback.msg`：snapshot、逐轴 RX、事务序号的明确语义；位置和力来自同一个状态响应。它不是独立力传感器采样时间。

50 Hz 是**每轮完整六轴**，每轴约 50 次/s；不能再除以六当作每轴 8.33 Hz。约 300 个轴反馈/s 是吞吐总数，不是 300 Hz 六轴更新。

最新真实日志每轮工作时间 p50=7.06045 ms，p95=9.89881 ms，max=12.47158 ms；TX 六轴起始跨度 p50=3.41044 ms。它们是软件事务耗时，**不是采样周期，也不是闭环带宽**。每组六轴 RX 通常只有 2 个独立时间值（最多 3 个），因此不能把 2.507 ms 的软件 drain 跨度等同于设备真采样同步性。初始化或旧只读串行扫描曾达到约 15 ms，最新日志 PID 输入跨度最大也为 14.01989 ms；新分析保留每轴跨度，不通过插值消除。

## 多速率同步

以同一 NUC CLOCK_MONOTONIC 为共同接收时间轴：两路 IMU 各 5 ms，六轴约 20 ms，保留各轴 RX、整轮 snapshot、Bridge ROS header、Collector 接收时间、Parent publish、Child target/PID、TX、batch_complete 和事务序号。文件尾读可能晚几个周期，只能用行内原始时间，不用文件可见时间重定时控制。

最新历史日志 IMU 最新接收年龄：Base p50=2.46095/p95=5.36569/max=6.16245 ms；Platform p50=2.69149/p95=5.44757/max=6.29180 ms。两 IMU “最近一帧”的接收时差中位 0.37943 ms，范围 −4.28603 到 6.16249 ms，随相位/调度变化。**它不是已辨识的设备时钟偏差**。ROS header 是 wall/ROS epoch，直接减 monotonic 得到约 1.795e12 ms 的时钟原点差，不能当成通信延迟。设备 TID/设备采样时间不在接口内，固定传感延迟尚未辨识。

- 在线对照：Base IMU 时间轴上逐轴 causal ZOH，要求样本 RX 和 ROS 可用时间均不晚于查询，记录数据年龄，默认动态 max age/gap=50 ms。
- 离线评价：逐轴双侧插值，明确 noncausal；保存左右源时间、序号、权重、扫描跨度。扫描中心仅为简化 FK 对照，轴事件仍是异步观测。
- 后续以 M1 的 FK 速度/角速度与经外参转换的 IMU 数据估计延迟，分窗口检查稳定性；运动幅值/频率/信噪比不足时不得硬拟合单个常数补偿。当前 E0 静态不能辨识动态时延。

## 只读安全状态（查询时刻有效，不承诺未来状态）

`outputs/current_readonly_snapshot.json`：本次 30 次 **0x31 读取**全部成功，白名单仅 0x25/0x2A/0x2B/0x2C/0x2F，重试 0。开始前 fuser 未发现 UART owner，使用现有 ReadOnlyDiagnosticSession 的独占锁；结束只关连接，没有 Pause/恢复/模式写。

| ID | raw_steps | mode | current mA | force signed g | fault |
|---|---:|---:|---:|---:|---:|
| 1 | 1000 | 0 | 0 | −68 | 0 |
| 2 | 999 | 0 | 0 | 311 | 0 |
| 3 | 1002 | 0 | 0 | 273 | 0 |
| 4 | 1000 | 0 | 0 | 1115 | 0 |
| 5 | 999 | 0 | 0 | −72 | 0 |
| 6 | 1001 | 0 | 0 | 21 | 0 |

不是六轴同步采样，不从单次结果推断静止精度。查询前没有发现已知 Mode3/H30/电机控制进程或串口 owner；本轮未启动这些驱动。不能仅凭进程名排查证明所有物理状态。

软件正常范围 200..1800 steps，绝对 0..2000，raw→q = 0.05+(raw−1000)×0.000025 m，轴序固定 ID1..6，不再添加 25 mm。当前 snapshot 均在范围内。2026-11-22 现有 Child 读取过硬件限位均 0..2000、过流 1500 mA；**只是历史值，不是本次重读**，只读诊断白名单不包含限位寄存器，未绕过白名单/修改参数。当前几何 YAML 仍标明 CAD/软件名义、最终装配/限位/外参待确认；本次不擅自改其状态。

机械碰撞、球铰摆角、线缆干涉、安装载荷、急停位置/有效性必须现场确认；未运行急停动作或故障注入。软件当前停止路径可用 `stop_request.json` 或原控制终端 Ctrl+C 触发现有退出逻辑：回到捕获的承载偏置、position_reanchor/Mode0 等既有操作可能发生，**不等价于电气急停**，不能杀 UART Child 当成已验证安全停止。本轮没有触发任何停止动作或自动 HOME。具体既有退出见 `mode3_process_runtime.py` / `mode3_process_child.py` 与实际 `force_shutdown.json`，保留原行为。

## 动态惯性对照的约束

FK 在 Base 机械系输出 r_BP、R_BP，离线位置局部三次拟合（150 ms 中心窗）给 rdot/rddot；`Log(R[i+1] R[i−1]^T)/Δt` 给 Base 系空间相对角速度，再局部拟合角加速度。边界/缺测/超过 30 ms 时间轴断点处分段，不跨缺口求导；中心窗非因果，2 Hz 数据会有窗长相关幅相失真，应报告窗长并以合成信号或多窗检查，不拿该导数估计闭环带宽。

`analyze_dynamic.py` 保留每个 Base 原始消息有效性，以最近当前 Platform 消息（最多 15 ms，保留年龄）比较 gyro/accel，gyro-only、accel-only 不丢。厂家融合姿态单独由基线有界 SLERP 对齐，输出明确标注 **uncalibrated_sensor_relative** 的相对姿态和 gyro proxy，不冒充机械 B/P 观测。

只有在确认加速度含重力/比力语义、厂家世界轴和安装旋转后，才可用 a_WI=R_WI f_I+g_W。传感器杠杆臂需减去 α×ell 和 ω×(ω×ell)。相对坐标 r_BP 的二阶导数还含：

`rddot_BP = R_BW(a_WP − a_WB) − 2 ω_B×rdot_BP − α_B×r_BP − ω_B×(ω_B×r_BP)`。

因此 Platform IMU 加速度不能直接与 FK rddot 相减，也不能简单积分当绝对位置真值。当前安装旋转、杠杆臂、共同世界/重力方向未标定，机械惯性一致性指标保持 unavailable；不通过静态 bias 拟合把真实差异消掉。CAD 名义与实物标定分开，FK 数值闭链残差只代表求解一致，不代表机构精度。
