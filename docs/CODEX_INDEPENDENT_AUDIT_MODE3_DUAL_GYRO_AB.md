# 6PUS 原始 Force 与 Dual Gyro Mode 3 A/B 独立审查

审查日期 2026-12-03。范围为当前工作树、两个本地仓库中的指定 Git 对象、Mock 三进程和注入串口测试。本轮物理电机写入数为 **0**，未启动 H30 或电机硬件，未施加扰动。

## 一、八项结论

| 问题 | 审查结论 |
| --- | --- |
| 1. A 是否是真正的原始 Force 基线 | **控制算法、参数、名义频率和轨迹与 Tag 一致。** 当前 A 使用原生双姿态输入和原版控制器。当前工作树的实体 UART 收包、启动、退出及诊断实现相对 Tag 有差异，整套实体执行行为不能按 Tag 原件声明。 |
| 2. B 是否真正只增加 Dual Gyro | **共享 Force 控制和执行链。** B 改变外环的两路姿态输入、它们的时标和估计失效后的选择。方案 2 同时改变平台反馈和 Base 前馈输入，因此实验效应属于整套 Dual Gyro 姿态输入方案。 |
| 3. 时间对齐是否正确 | **修复后，软件同一时刻计算成立。** `R_WP` 和 `R_WB` 都在本轮 `now` 计算，原 LADRC 单次消费。修复了启动重置世界框架、并发时序及回退时间倒退。物理采样时间的同步精度仍未验证。 |
| 4. 两组控制参数是否完全一致 | **相同轴选择、启动位置与设备边界下，控制参数一致。** Tag、A、B 的实际生效 PID、LADRC、限幅和相位计划均已比较。实际积分步长随各自输入时标变化。 |
| 5. 六轴硬件执行链路是否一致 | **当前 A/B 一致。** 各自运行一个 UART Child，只有这个进程写六轴。启动、周期力写入、异常停止与 Mode 0 确认共用实现。实体 50 Hz 达成和物理退出结果未由本轮测量。 |
| 6. 数据是否足以支持论文评价 | **修复后的字段足以复算共同量测上的指标。** 独立姿态真值、实际扰动时标及跨组扰动可比性需要实验数据。现有 Mock 和历史数据不能支持论文中的实机性能结论。 |
| 7. 发现和修复了哪些问题 | 修复 B 的时序、世界坐标与回退问题，补全 A/B 原始 IMU、B 的编码器输入与估计时标、六轴应答和记录健康状态。修复默认 Mock B 缺少融合输入，以及活动入口对非有限时长和测试源注入的校验缺口。 |
| 8. 是否具备正式真机 A/B 条件 | **尚不能按正式论文 A/B 开始。** 软件路径和 Mock 条件已验证。仍缺本入口的实体链路与源时标证据、两组共同的扰动起止记录及重复试验方案。若研究结论针对真实姿态误差，还需共同的独立姿态量测。 |

## 二、Git 基线与实际入口

两个仓库的 `mode3-native-capacity-20261107^{commit}` 均解析为 `46081f59b1a01705e9fb9780fd647e64a2352177`，HEAD 均解析为 `22184a949e93fe757c9b0a05c4fc8ac0927fe7c2`。Tag 到 HEAD 的三笔提交为 `dfa26be`、`92e43bf`、`22184a9`，`git diff 46081f59 HEAD -- bone_ws` 为空。A/B 入口与集成在当前未提交的工作树中。另一个 Force checkout 自身也有修改，例如其 `mode3_process_runtime.py::run` 允许 `duration=None`。基线测试因此直接从指定 Git 对象提取，另一个工作树仅用于读取历史测试数据。

以 `git diff 46081f59 -- <path>` 逐项核对，`mode3_dual_imu.py`、`dual_imu_attitude.py`、`position_ladrc.py`、`position_attitude_math.py`、`z_position_motion.py`、`joint_position_force_pid.py`、`mode3_process_policy.py`、`mode3_dual_imu.yaml` 与 Tag 相同。安装目录实际加载的姿态 YAML 与源码 `cmp` 一致。A/B 的父进程、Bridge 和 Child、J7 RX 与 terminal lifecycle 存在工作树差异。历史目录 `results/mode3_dual_imu/run_20261107_132820_919946` 的报告记录 599 个周期、`tracking_error` 故障及 Mode 0 确认，保存的 `joint_max_tracking_error_m=0.0025` 与 Tag 实际执行的 `None` 有差异。

### A 的算法调用与轨迹

- `run_mode3_dual_gyro_ab.sh` 启动 `mode3_ab.py::run_ab`。A 让 `mode3_process_runtime.py::run` 选择默认 `DualImuPlan`，原生姿态仍经 `RosDualImuSource.receive` 和 `DualQuaternionBuffer.snapshot`。同步依据两路姿态的较早最新接收时刻，按 bracket 做 Slerp。A 不导入 B 的融合模块。 [A/B 入口](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/mode3_ab.py#L187) · [A 姿态同步](../bone_ws/src/pus6_force_control/pus6_force_control/dual_imu_attitude.py#L33)
- `DualImuPlan.__init__/target/constrain_pose` 用初始六轴实际步数做 FK，固定 XYZ，保留轴掩码、1 s 初始保持、所选时长的稳定阶段及末姿态保持。活动阶段调用 `PositionLadrcAttitude.update`，以 Base 的机械旋转执行 `R_B^T R_0` 前馈，以平台世界姿态误差经 `ThreeAxisLadrc.step` 产生残差，再求六轴精确 IK。不可达目标在力写之前拒绝。真实运行入口按 20 ms 周期计算参考，轨迹来自闭环输入。A/B 的实机目标矢量会随各自反馈变化。 [轨迹与 IK](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_dual_imu.py#L40) · [Base 前馈与 LADRC](../bone_ws/src/pus6_force_control/pus6_force_control/dual_imu_attitude.py#L123) · [三轴观测器](../bone_ws/src/pus6_force_control/pus6_force_control/position_ladrc.py#L390)

### 参数与限幅

| 生效项目 | Tag、当前 A、当前 B |
| --- | --- |
| LADRC `b0`、`omega_c`、`omega_o` | roll/pitch/yaw 依次为 `[20,10,6]`、`[0.8,1.0,0.25]`、`[2.5,4.0,1.2]`。每轴残差限幅 0.5°。原始 `min_dt=1 ms`、`max_dt=100 ms`。 |
| 六轴 PI-D | 每轴 `Kp=8000 N/m`、`Ki=6000 N/(m·s)`、`Kd=1000 N·s/m`。速度窗口 80 ms，导数滤波时间常数 40 ms，位置死区 25 µm。保留测量误差积分、移动时积分和制动。 |
| 力与运动边界 | 每轴绝对目标力 ±50 N，在主机限幅后量化为有符号 g。正常路径的积分限幅、增量限幅、跟踪误差退出阈值、参考限速和力斜率均为 `None`。异常恢复斜率 5000 g/s，运行电流保护上限 1500 mA。机械、设备行程和 IK 余量仍生效。 |
| 调度 | Parent 名义 50 Hz，Child 周期 20 ms。A 的实际 LADRC `dt` 来自原生共同姿态时标。B 有效时来自 `now`。 |

`z_position_motion.py::pid_config` 从代码构建内环参数，应用 `DualImuPlan.pid_overrides` 和 `mode3_process_policy.py::PID_OVERRIDES`。当前 `active_stabilization_joint_force_v2.yaml` 的 `20000/10000/1000` 属于另一入口，本 A/B 的实际 `effective_pid` 和 Child 报告均未使用该 YAML。±50 N 是主机策略，设备保护寄存器另行读取，报告没有证明固件具有同值的 50 N 限幅。 [参数装配](../bone_ws/src/pus6_force_control/pus6_force_control/z_position_motion.py#L133) · [三进程策略](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_policy.py#L12) · [姿态参数](../bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml)

## 三、B 的输入、坐标系与时间对齐

1. **两路 IMU。** `RosDualImuSource.__init__` 订阅 `/pus6/imu_base/data` 和 `/pus6/imu_platform/data`。`DualGyroImuSource.receive` 将它们映射至 `B` 和 `P`，经 `feed_imu` 检查 ROS 字段有效性，保留双方陀螺及 Base 姿态作为融合输入。H30 发布端转为 rad/s，四元数字段按 ROS `xyzw` 读取，陀螺-only 包不会刷新原生姿态。Platform 原生四元数仍用于捕获、共同评价及回退。 [H30 发布](../bone_ws/src/h30_imu/src/h30_imu_node.cpp#L84) · [IMU 输入](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/controller.py#L18) · [B 回调](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/mode3_ab.py#L43)
2. **编码器 FK。** `MotionFeedbackBridge._process_feedback_packet` 转发 Child 的实际六轴步数、逐轴 RX 时标和故障位。Parent 只消费递增的最新 UART 周期，`DualGyroMode3Plan.ingest_joint_feedback` 在收到数据、取得与 IMU 回调共用的锁后取主机单调时刻。`DualGyro.joint` 验证六轴时标因果、时效及故障，再由 `GeometryStream.ingest` 用逐轴历史做因果外推和 FK。B 的锚点来自实际编码器，Bridge 异步生成的 FK 仍用于日志和保持判据。Parent 按 latest-value 消费，有跳号时需按记录覆盖率解释。 [Bridge 状态](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_bridge.py#L55) · [Parent 接收](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py#L55) · [FK 锚定](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_c/estimation.py#L33)
3. **SO(3) 和四元数。** W 取启动参考的机械 Base 坐标 B0，`R_BP` 将 P 中向量映射至当前 B。`C_B_IB` 和 `C_P_IP` 将扣除各自偏置后的 body gyro 转到对应机械坐标。相对姿态按 `Exp(-ωB Δt) R_BP Exp(ωP Δt)` 推进。`R_WB = C_B_IB R(qb0⁻¹⊗qb) C_B_IBᵀ` 再以 Base body gyro 右乘推进至 `now`，`R_WP = R_WB R_BP`。原控制器内部使用 `C=Rz(+90°)`。B 注入的虚拟 Base 相对矩阵为 `Cᵀ R_WB C`，Platform 相对矩阵为 `Cᵀ R0ᵀ R_WP C`，分别左乘各自参考四元数。原控制器解包后还原这一对旋转，再按原逻辑做轴选择、Base 前馈和 LADRC。首个有效样本无需重新归零。 [估计式](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/feedback.py#L140) · [B 适配](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/mode3_ab.py#L103) · [原 quaternion 约定](../bone_ws/src/pus6_force_control/pus6_force_control/position_attitude_math.py#L33)
4. **软件因果与物理时钟边界。** `stamp_from_ros` 将 ROS header 相对接收端 ROS 时钟的年龄映射进主机单调域。H30 header 在主机解析后生成。编码器时标是主机逐帧读完的时间。估计检查陀螺和状态 25 ms 窗口、编码器 150 ms 窗口及 future/rollback，`estimate()` 以只读方式从最后状态外推。`estimate_ns` 是结果时刻，`state_ns` 是相对姿态状态时刻，原生共同姿态时标和 brackets 单独保留。预测后的姿态直接交给 LADRC 一次，原 Base 前馈没有独立的第二次预测。校准文件中的 Base→FK −16.82 ms 和 Platform→FK −16.04 ms 是历史数据的有效主机偏移，本入口没有应用。外推是以最新角速度近似该短区间，硬件采样同步误差和延迟补偿效果仍待物理验证。 [时标换算及估计](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/feedback.py#L25)
5. **故障回退。** B 的估计无效时锁存原因，用原生共同姿态继续控制。若原生 `sample_ns` 尚未超过上一预测更新时刻，则先保持上一目标，不更新 LADRC。恢复原生时间后，已有的 0.5°/更新平台反馈过渡仍生效，Base 前馈恢复原生计算。该过渡只限平台反馈量，Base 前馈没有无扰切换保证。原生双姿态也失效时，snapshot 异常进入共享终止流程。即使估计器重新有效，本次试验也不会自动切回 B。日志给出 `used`、`fallback`、`observer_updated` 和估计有效性。 [选择与回退](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/mode3_ab.py#L120)

## 四、三进程与实际六轴写入

调用顺序为 `mode3_process_runtime.run → ProcessClient → child_run → JointPositionServoCore.cycle`。Parent 只下发带序号/发布时间的整组六轴 IK 参考。Feedback Bridge 发布状态并记录经 FK 解算的跟踪数据。UART Child 是唯一电机命令所有者，`ServoCore.__init__` 在 active 分支以串口 exclusive 模式和 `SerialPortLock` 打开端口。外层脚本的 `fuser` 仅是预检查。H30 节点读取各自端口，Bridge 不打开电机串口。A/B 需要作为两次独立会话运行。 [启动脚本](../bone_ws/scripts/run_mode3_dual_gyro_ab.sh) · [进程创建](../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py#L1314) · [串口所有者](../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py#L247)

`JointPositionServoCore._enter` 确认 6 轴 Mode 3 和保持力后建立内环，首个正常周期要求进入后新发布的参考。`JointPositionServoCore.cycle` 用六轴实际编码器和逐轴时标调用 `JointPositionForcePID.update`，在保持力上叠加 PI-D 增量，经 `SixAxisForceDrive` 形成目标 g，交给 `J7SixAxisServoTransport.send_force_cycle` 写 `0x27`。随后回收六轴状态响应并用限幅后的输出更新 PI-D 反算。正常环节没有位置目标寄存器 `0x29` 写入。退出流程另含恢复保持力和按条件位置重锚、Mode 0 读回或 Pause 路径，其结果由终止报告确认。 [Child 交接与周期](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py#L146) · [PI-D](../bone_ws/src/pus6_force_control/pus6_force_control/joint_position_force_pid.py#L57) · [写事务](../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_six_axis_servo_transport.py#L792) · [退出](../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py#L853)

相对 Tag，当前真实串口的 `begin_force_feedback_batch/collect_force_feedback_batch` 将六个 `0x32/0x27` 状态响应归入当前事务，20 ms 是周期收包 deadline，4 ms 是单次读事件等待片段。Tag 使用旧的 RX drain 逻辑。当前版还增加首参考等待时的真实只读轮询、启动/退出记录和部分退出轴的只读复核。正常批次无重写；超时、重复 ID、残留帧和不确定应答经已有终止路径处理。协议无事务 ID，证据来自单批在途、按 ID 匹配和超时锁存。软件 FakeSerial 测试覆盖分片、延迟、重复、缺包和禁止用下一批重试，测试不测物理 UART 延迟或 USB 抖动。 [当前批接收](../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_real_uart_adapter.py#L668) · [退出复核](../bone_ws/src/pus6_motor_driver/pus6_motor_driver/force_lifecycle.py#L14)

## 五、数据记录和可复算口径

| 需求 | 写入位置与字段 |
| --- | --- |
| 两路原始 IMU | 实机入口两组均写 `raw_imu.jsonl`，包括传感器名、frame_id、ROS header、接收端 ROS 时钟和接收单调时钟、原始 gyro/accel/quaternion 与 covariance。这里的原始数据指 H30 发布的 ROS `Imu`，其设备串口字节和硬件采样时钟本入口没有记录。 |
| B 融合输入与输出 | `dual_gyro_joint_input.jsonl` 记录 B 消费的六轴向量、RX 时标和故障位。`parent_reference_details.jsonl` 的 `attitude_feedback` 记录实际选择、原生姿态、`r_wp/r_wb/r_bp`、锚点、时标与失效原因。 |
| 三轴参考、反馈、LADRC | 共同参考从 `motion_parent_configuration.json::plan.imu_reference` 和 `initial_pose_m_rad` 得到。Parent 全诊断含 `imu`、世界误差、Base 前馈矩阵、实际 LADRC 残差及 LESO。用 `command_seq` 与 `tracking.jsonl` 连接，只对 Child 实际接受的参考做控制周期评价。 |
| 六轴位置、力和应答 | `tracking.jsonl` 包含 IK 目标步、实际步、FK、PI-D 诊断、`target_force_g`、六轴应答 ID、逐轴 `feedback_rx_ns`、`force_2c_g`。其中目标 m 在 Parent 全记录的 `target_m`。实机附带串口 TX/RX 字节及帧。`0x32/0x27` 是写后状态响应，`force_2c_g` 是测得的力，`register_monitor` 是轮询读回的 `0x25/0x27`，三者含义各异。 |
| 周期、异常与退出 | `parent_cycles.jsonl`、`child_perf_cycles.jsonl`、`tracking.jsonl` 记录阶段和周期时标。`parent_fault.json`、`fault_snapshot.json`、`child_lifecycle.jsonl`、`force_shutdown.json` 和最终报告区分估计回退、控制故障和终止确认。Mock 没有实体串口原始字节。 |
| 生效配置与缺失检测 | `ab_meta.json` 保存模式、轴、时长、运行方式及 B 的标定/几何输入。`motion_parent_configuration.json` 写实际装配的 PID、LADRC、运动设置和有效几何，Child 报告保存模式、限幅和设备保护。在比较时核对 Parent/Bridge/Child/IMU recorder 健康、硬件响应、试次窗口样本和序号覆盖。ROS Sensor QoS 与 IPC 均可丢数据，无落盘丢弃只说明 recorder 自身。 |

[原始 IMU recorder](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/mode3_ab.py#L20) · [参考与配置持久化](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py#L40) · [六轴应答记录](../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py#L264)

两组使用同一原生 Platform IMU 或共同的外部角度量测作评价，分别由各自捕获时刻定义增量参考。在线控制误差、原生共同量测误差、编码器 FK 跟踪误差应各自报告。直接将 A 的原生误差与 B 的融合误差对比，会把不同估计器本身的差异纳入评分。原版 `dual_imu_analysis.py::analyze_run` 找完整嵌套 `tracking.attitude`，当前 A/B 用 compact IPC。旧 `dual_gyro_attitude_feedback/analyze.py::score` 读的是另一套 PID owner 或 bag 格式，二者无法直接给本入口产出有效 A/B 分数。

复算时用 `qp0` 与共同测量求 `R_WP`，以 `Log(R0 R_WPᵀ)` 的世界轴分量计算逐轴 RMSE、最大绝对误差和标准差。用对应量测的时间轴、共同带宽和规则采样计算 Welch 带内功率，记录缺口、采样覆盖和重采样规则。恢复时间从可核实的扰动结束时刻算到误差首次连续满足约定阈值和驻留时间。正式试次需记录刺激类型、幅值、起止时标、起始姿态和运行顺序。手施扰动没有共同记录时，只能作为演示。 [原 Mode 3 分析读取方式](../bone_ws/src/pus6_force_control/pus6_force_control/dual_imu_analysis.py#L9) · [旧 PID 评分入口](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/analyze.py#L134)

## 六、确认问题与最小修复

| 类型 | 原因与修复 |
| --- | --- |
| B 世界坐标错误 | `DualGyroMode3Plan.target` 首次有效时用 `R0 R_WP(first)ᵀ` 单独旋转平台。首个活动周期的真实偏差因此被抵消，且与未同样变换的 `R_WB` 失去组合恒等式。移除该额外对齐，使用已在 B0 坐标的估计。 |
| B 竞争与未来时标 | Parent 原先用 IPC 接收之前的 `begin` 锚定。另有 ROS callback 和 Parent 并发读写估计器，会误拒新反馈或读到半更新状态。接收后在同一锁内取时，串行化回调、FK 注入及估计。Base quaternion-only 更新也推进最后事件时标。 |
| B 故障回退倒时 | 一次 B 有效周期把 LADRC 时标推进到 `now`，随后原生共同帧可能更早，原 `update` 会抛出 rollback。用等待周期和上一输出跨过切换时刻，待原生时标前进后按原生控制。保留回退锁存并记录实际用到的分支。 |
| B 默认 Mock 无输入 | 原默认 `SyntheticImuSource` 无 `dual`，B 在稳定阶段会访问不存在的对象。B 的合成源复用原曲线并生成对应的合成陀螺，继续走真实三进程的 Mock 分支。A 直接使用原方案。 |
| 配置与记录不完整 | 原入口没有记录逐包原始 IMU、B 的实际 FK 事件及生效几何，完整性汇总也漏 Parent；已补齐，两个 ROS 源共用 recorder。成功周期显式记六轴响应 ID，保留 RX 时标并补进故障现场。入口在初始化前检查轴和正有限时长，活动入口禁止直接注入测试源。 |

上述修改集中在 A/B 入口、共用估计器的时标与日志，以及共享 runtime/Child 的配置和记录字段。调节器、逆解、控制增益、力限幅、UART 协议及既有工作树中的 UART 改动均保留。

## 七、离线复核结果

- 使用 `git archive 46081f59` 提取基线，再校验 Python 实际 import 位置。基线三进程及限幅定向测试 **19 passed**。当前工作树的 A/B、估计器、原 Mode 3、关节 PI-D、FakeSerial 批接收和启动/退出 **90 passed**。初次试跑两项老测试缺少 `results/z_position_motion/20261106_133122_655194/z_position_report.json`，只读引用另一个原始 Force checkout 的同名历史产物后通过，未复制到当前仓库。最后调整 B 的延迟导入后，A/B 定向复测 **5 passed**，并验证 A 单独导入时不加载 B 融合模块。测试源包括 [A/B 定向测试](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/test_mode3_ab.py) 和 [三进程测试](../bone_ws/src/pus6_force_control/test/test_mode3_three_process.py)。
- Tag、A、B 均跑了 combined、2.4 s 稳定阶段的三进程 Mock。每组 375 个已完成并可在 `tracking.jsonl` 找到的正常周期，按跟踪记录的首尾平均频率均约 50.0 Hz。活动跟踪记录 Tag 121、A 121、B 120。A/B 的 241 条活动跟踪均找到对应 Parent 全诊断和六轴响应 ID，实际 PID 参数、限幅策略、姿态 YAML 值、输入起点及相位计划一致。该次 B 的 120 条活动跟踪均选择 Dual Gyro。三组均 `motion_complete`、六轴 Mode 0 确认、`hardware_write_count=0`。
- 非零初始 FK、非共轴 Base/Platform 角速度及 18 ms 原生姿态延迟的确定性计算，验证首周期 `R_WP=R_WB R_BP`、两路同一时刻及 `estimate()` 不改变内部状态。另用两种 ROS 源回调和注入 `Imu` 验证原生姿态包及 gyro-only 包的路由与异步落盘。没有启动 H30 实体节点。
- 三进程 B 的陀螺故障注入使用 22 ms 原生姿态滞后。Parent 记录 5 次 Dual Gyro、1 次等待原生时间、18 次原生反馈，随后完整退出。原生姿态丢失注入在 56 个完成控制周期后以 `platform IMU orientation stale` 终止。两次均 `all_mode0_exit_confirmed=true`、`hardware_write_count=0`。
- 从上述 A/B 的共同原生 Platform 量测复算。对每个 Child 已消费参考去重后各有 120 个不同活动样本，演示窗口 0.15–1.60 s 各用 72 个。Welch 带宽 0.5–5 Hz，恢复时间示例采用 SO(3) 误差范数 0.03° 与连续 0.10 s 驻留。此窗口按 Child 已消费参考的 `phase_elapsed_s` 取样，仅用于验证计算，未施加实体扰动。

| 复算项，轴序 roll / pitch / yaw | A Mock | B Mock |
| --- | --- | --- |
| RMSE，° | 0.08686 / 0.10661 / 0.10465 | 0.08690 / 0.10661 / 0.10454 |
| 最大绝对误差，° | 0.12988 / 0.17389 / 0.18730 | 0.12988 / 0.17385 / 0.18730 |
| 标准差，° | 0.08167 / 0.10661 / 0.10357 | 0.08177 / 0.10661 / 0.10346 |
| 频带功率，deg² | 0.0026852 / 0.0080103 / 0.0116205 | 0.0026937 / 0.0080269 / 0.0116335 |
| 示例恢复，s | 0.5553 | 0.5560 |

本轮临时 Mock 产物位于 `/tmp/codex-mode3-audit.HusPZZ`，其中 `tag-A`、`current-A`、`current-B` 可复查上述对照，`soft-fallback` 和 `native-imu-loss` 对应两条故障注入，`final-B` 为最终版本的 B 入口复测。历史实验文件未改写，无 Git 提交或推送。
