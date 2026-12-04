# 双 IMU + 6PUS 状态估计部署前源码与数据链路审计

审计日期：2026-11-26（Asia/Shanghai）  
工程：`/home/lyapunov/6pus_bone_drill_force_control_state_estimation`  
分支：`research/dual-imu-6pus-state-estimation`  
源码提交：`22184a949e93fe757c9b0a05c4fc8ac0927fe7c2`

## 1. 范围、证据边界与结论

本次只读取源码、配置、文档和已有实验文件。唯一新增资产为本报告；未修改源码、配置、协议、脚本或实验数据，未编译、未运行测试、未启动 ROS、未打开串口或访问设备。本次 `hardware_write_count = 0` 是本次操作范围的事实，不是新做了一次硬件试验的计数结果。未访问原 Force 工程。

**研究报告输入缺失：**本次未收到《双 IMU 与 6PUS 闭链运动学融合的六自由度状态估计研究报告.pdf》。对本工程、当前工作目录、Documents、Downloads 及 `/home/lyapunov` 可见 PDF 的文件名检索均未找到该文件；已请求其绝对路径。因此未阅读指定第 7—12、24—27、45—49 页，不能宣称完成报告公式、附录 C 和 E0—E11 的逐项对照。第 10 节明确保留此缺口，不用其他项目的 E 编号替代。源码审计结论不依赖该 PDF；实验编号映射仍待补充。

结论：

1. H30 驱动已经向 ROS 发布加速度、角速度和设备融合四元数，但它们可以来自不同内容的协议帧；Mode3 只接收有效四元数，控制日志不是完整 IMU 原始记录。[S01–S04]
2. TID 在协议解析时存在，发布时丢弃；协议手册定义了设备采样/Dataready 时间 TLV，当前解析器未处理。独立 ROS 订阅器无法恢复已丢失的字段，也不能把 ROS header 当设备采样时间。[S01–S02、D01]
3. Mode3 正常六轴反馈来自 `0x27` 力写指令的状态应答；逐轴时间是主机 drain/接收完成代理。Child 包中的 snapshot 起止时间并非原 UART 事务起止时间。[S06、S08–S11]
4. **不必启动 Mode3 就能连续读取位置：已有 legacy 单进程 `read_only + full_state` 路径。**必须显式关闭 J7 Servo，避免误用默认三进程入口。它有米制坐标和元数据语义缺陷，不能原样作为估计器真值接口。[S12–S16]
5. 独立订阅 `/pus6/imu_base/data`、`/pus6/imu_platform/data` 和 `/pus6/joint_feedback/timed` 是最小采集架构；估计、同步及磁盘记录放在控制进程之外。没有电机 publisher 时，订阅本身不会使电机主动上报。[S02、S04、S09、S12–S15]
6. 当前 Mode3 FK 与历史 fixed-lag FK 不同；直接混用反馈中的 `positions_meters` 还会引入 **25 mm** 坐标偏置。完整装配几何、双 IMU 外参、杆臂和独立六自由度真值尚无足够可核实证据。[S17–S23、R03]

本文 `CONFIRMED` 指当前源码/现存文件可确认，`UNVERIFIED` 指未做本次现场验证或证据不足，`UNAVAILABLE` 指当前所审接口/材料没有该数据；不把源码能力写成实机性能。

## 2. 当前真实链路与调用关系

以下是当前源码能够启动的 Mode3 三进程链路，不表示本次有这些进程运行。

```mermaid
flowchart TD
    HB[Base H30 串口] --> PB[H30 ProtocolParser]
    HP[Platform H30 串口] --> PP[H30 ProtocolParser]
    PB --> NB[H30Node: ROS 主机时间戳和 SI 发布]
    PP --> NP[H30Node: ROS 主机时间戳和 SI 发布]
    NB --> TB[/pus6/imu_base/data: sensor_msgs/Imu]
    NP --> TP[/pus6/imu_platform/data: sensor_msgs/Imu]
    TB --> P[Parent: RosDualImuSource 仅取 q]
    TP --> P
    P --> A[共同接收时间 SLERP / SO3 / LADRC / IK]
    A --> C[UART Child: 最新参考 / PI-D / 六轴 0x27]
    C <-->|唯一电机 UART owner| M[ID1 至 ID6 电动缸]
    C -->|反馈 SOCK_SEQPACKET| B[Feedback Bridge]
    B --> T[/pus6/joint_feedback/timed]
    B --> J[/joint_states]
    B --> Q[有界 AsyncRecords 工作线程: FK 和 tracking.jsonl]
    B -->|motion_status 经 Child 转发| P
    C --> Q2[Child 独立 AsyncRecords: 串口字节及帧]
    TB -.可新增只读订阅.-> R[独立采集程序]
    TP -.可新增只读订阅.-> R
    T -.可新增只读订阅.-> R
```

启动调用链：[S24] `run_mode3_dual_imu_three_process.sh` → `run_mode3_dual_imu.sh` → `run_mode3_dual_imu.py` → `mode3_dual_imu.main()` → `mode3_process_runtime.run()` → `ProcessClient`。

`ProcessClient` 创建 socketpair，派生 `j14_uart_child_main.py` 和 `pus6_force_control.mode3_process_bridge`；Child 在 `joint_position_pid` 配置下选择 `JointPositionServoCore`。Parent→Child 传递完整六轴位置参考及姿态诊断，不是每轴力指令队列。[S05–S08]

| 单元 | 实际职责 | 新估计器应避开的任务 |
|---|---|---|
| Parent | ROS IMU 订阅线程；捕获实际初始 FK；共同 q 样本、SO3/LADRC、IK；参考发布、阶段和退出管理 | 不在其主循环添加 EKF、文件写入或阻塞回调；不改变参考或反馈控制 |
| UART Child | 独占电机 UART；模式交接；位置 PI-D；50 Hz 标称调度；六轴力写入、应答、原有保护和退出 | 不新增 IMU 订阅、FK、矩阵估计或同步大文件写入；不并行开启第二个 UART 读取者 |
| Feedback Bridge | 唯一消费反馈 socket；发布 ROS 反馈；将 motion 数据交给异步记录/FK；发回健康和阶段状态 | 不让新程序直接读其 socket fd；不把其 FK 工作线程误认为设备采样线程 |
| 双 H30 驱动 | 两个独立串口 reader，ROS SensorDataQoS 发布，额外温度/Euler/TF | 不重复打开 H30 串口；不另起发布同名 data 话题的节点 |

IPC 为非阻塞 `AF_UNIX/SOCK_SEQPACKET`，消息上限 16384 B，每次最多 drain 64 包；拥塞发送可返回 False，不提供无损录包保证。[S08:57–100] 这些是现有控制通道，不是新估计器的公共订阅 API。

## 3. 双 IMU 数据链路和字段

### 3.1 线协议 → C++ Sample → ROS

H30 `ProtocolParser::feed()` 按 `59 53` 帧头、1 byte payload 长度和双字节累加校验恢复帧。多字节小端；新建每帧 `Sample`，各 TLV 填充 optional 字段，不跨帧补齐。校验失败的帧不输出，只增加内部计数；未知 TLV 跳过；TLV 越界会退出内部循环，但该帧已解析的部分仍可输出。[S01]

| 数据 | 协议与解析 | ROS 传递 | Mode3 / 现有日志处理 |
|---|---|---|---|
| 加速度 | `0x10,len=12`，3×int32×1e-6，m/s² | `Imu.linear_acceleration`，不去重力、不做外参旋转；缺失时对应 covariance[0]=-1 | `RosDualImuSource` 不读取；tracking 无原始加速度 |
| 角速度 | `0x20,len=12`，3×int32×1e-6，原单位 deg/s | `deg_to_rad()` 后为 rad/s；缺失 covariance[0]=-1 | 不读取、不记录 gyro 序列 |
| 四元数 | `0x41,len=16`，qw/qx/qy/qz×1e-6 | 归一化后发布 x/y/z/w；缺失或 norm≤1e-9 标记无效 | 只读 orientation covariance[0]≥0 的消息，再验证 q，保存 q 和两种主机时间 |
| Euler | `0x40`，pitch/roll/yaw×1e-6，deg | 可选 `imu/euler`，转 rad | 当前 Mode3 不订阅 |
| 温度 | `0x01`，int16×0.01 | `imu/temperature`，°C | 不进入姿态 buffer |
| 磁场 | `0x30` 三分量可解析 | 当前节点无磁场 publisher | 发布层丢弃；设备内部姿态是否受磁场影响不能从此判断 |
| TID | 帧头中的 uint16；手册称帧号，范围 1–60000 | `Sample.tid` 未写进 ROS 消息、日志或诊断 | 已丢弃；接收器本地 seq 不能替代设备 TID |
| 设备采样时间 | 手册 `0x51` uint32，µs | 当前 parser 不解析，Sample 无字段 | UNAVAILABLE；不能断言当前设备已开启输出 |
| Dataready 时间 | 手册 `0x52` uint32，µs；另有 UTC `0x50` | 均未解析/发布 | UNAVAILABLE；设备支持协议不等于现场已具备同步 |
| 协议校验/字段有效性 | 校验计数在 parser 内，optional 表示 TLV 存在 | 无完整原始帧/校验计数/设备健康标记；仅三组 covariance 缺失哨兵 | 控制保留 q 有效性和新鲜度，不能还原原始帧完整性 |

依据：[S01–S04]；设备时间及 TID 语义额外核对本地厂家手册 [D01]。

这里的“原始 gyro/accel”是设备输出、经量纲缩放的测量，不是 ADC 原码；四元数是 H30 内部融合输出，也不是上位机直接由 gyro 得到的独立原始观测。`orientation_covariance` 等默认零数组表示驱动未给出协方差估计，不能当零测量噪声。[S02]

### 3.2 IMU 时间与同步

| 时间字段 | 产生点/时钟 | 精确含义与边界 |
|---|---|---|
| `Imu.header.stamp` | H30Node `publish()` 内 `now()`，ROS 节点时钟 | 完整字节 read、parser 处理后的发布时间；不是设备采样/USB 字节到达时间 |
| Mode3 `rx_ns` / `latest_rx_ns` | Python 订阅 callback 内 `time.monotonic_ns()` | ROS 订阅处理时间；含串口缓冲、发布、DDS 和调度延迟 |
| `header_ns` / `latest_header_ns` | header sec/nanosec 转 int64 | 保存原 ROS header，仅诊断；不同于 monotonic，不应直接相减求延迟 |
| `sample_ns` | 两路最新 q 接收时间取 min | 双 q 共同的主机接收时间查询点，不是两台 IMU 同步采样时刻 |
| `bracket_rx_ns`、`interpolation_alpha` | `DualQuaternionBuffer.snapshot()` | 每路围绕 sample_ns 的 q 左右包络和 SLERP 权重；无外推 |
| `bracket_header_ns` | 对应左右 q 原 header | 诊断关联；不改变当前控制按接收时间同步的事实 |

H30 每 2 ms poll，一次 read 可取多帧，每帧在循环内调用 `publish()`。不能依据相邻 header 间距证明设备内部采样间距。q buffer 每路最多 200 条，最少两条；既有龄期/插值 gap 为 100 ms；gyro-only/accel-only 消息不会刷新 q。控制 q 共同时间与六轴 motor 时间**没有进一步统一重采样**。[S02–S04]

## 4. 六轴数据链路和时间语义

### 4.1 来源和解析

协议 `StatusFeedback` 包含 12 byte 数据：目标位置 int16、实际位置 int16、电流 uint16、有符号力 int16、ADC uint16、温度 int8、故障 uint8。`0x30` 读状态及正常 `0x32` 写寄存器应答可用同一解包函数；校验帧头、长度、校验和后，再按事务检查 ID/命令。[S10–S11、S16]

Mode3 的 `send_force_cycle()` 对 ID1→ID6 写 `0x27`，不在每轴写后等待，再 drain 应答。`ingest_cycle_feedback()` 得到每轴反馈，Child 更新 cache 并检查六轴完整性、fault/current/位置/新鲜度。模式和目标力读回另以约 12 次/s 每轮一个寄存器轮询，不能把其缓存当同一时刻六轴模式观测。[S06、S10–S11]

| 字段 | 当前来源 | 单位/有效性/传播 |
|---|---|---|
| `raw_steps` / `positions` / `actual_positions_steps` | 状态中的 `current_position`，对应实际位置 `0x2A` | 带符号编码器 steps，ID1..6 顺序；不是目标值，不做测量钳位 |
| `positions_meters` | 发布器转换 | **不同发布器存在坐标偏置差异，见 4.3** |
| `currents_ma` | 状态 `current_mA` / `0x2B` | uint16 mA；不能当有符号力矩，也没有测得的关节速度字段 |
| `forces_g_raw` / `force_2c_g` | 同一状态 `force_g` / `0x2C` | signed g；名义 1 g=0.00980665 N，不代表绝对力已标定 |
| `force_adc_raw` | 状态 `force_adc` / `0x2D` | raw counts；Mode3 有 0..4095 合法性检查 |
| `temperatures_c` | 状态 `temperature` / `0x2E` | °C；ROS timed 有，Mode3 tracking 行本身未列温度 |
| `fault_codes` | 状态 `error_code` / `0x2F` | 原始 uint8 位码，不是 transport 异常代码 |
| `force_valid` | scheduler/bridge 由字段范围、source、fault 和时间等计算 | 线协议及软件有效性，不是物理标定通过，也不是通用 position_valid |
| `source` | Child config 或 legacy hardware_mode | UNKNOWN/MOCK/HARDWARE=0/1/2；不能仅由数值非零推断真机 |
| `force_mode_confirmed` | Mode3 来自 mode_3_active；legacy 是常量 True | 两条路径含义不一致，legacy 不能用它确认模式 |
| `force_hold_g` 与 reference 时间 | Mode3 模式交接捕获的保持力；legacy 首次 snapshot 的力缓存 | 保持力参考不是传感器 Tare；legacy 不构成 Mode3 确认 |
| `uart_cycle_sequence` | Mode3 `normal_cycles-1`；legacy 每发布 snapshot 递增 | 主机局部事务/发布序号，无设备序号；重启可归零 |
| `command_seq`、`reference_timestamp_ns` | Parent IK 参考 | 可与多个 UART 周期关联；不可代替反馈时间 |
| `pid_input_cycle_seq`、`pid_input_rx_ns` | 计算本轮 PI-D 时使用的上一反馈 | 首次 seq=-1；与本轮反馈 `feedback_rx_ns` 必须分开 |

源依据：[S06、S09–S16]；消息定义 [S15]。TimedJointFeedback 没有独立 `position_valid[6]`、逐轴模式、原始应答帧、逐轴请求开始时间或 epoch 字段。ROS `/joint_states` 也不携带上述完整字段。

### 4.2 时间表与重要局限

| 字段/位置 | 实际产生方式 | 适用范围 |
|---|---|---|
| Mode3 `feedback_rx_ns[i]` → `per_axis_rx_done_monotonic_ns[i]` | `drain_motion_feedbacks()` 返回后统一取 received_ns，同次返回的各 ID 共享该值 | 主机批量 drain 完成代理，不是每帧独立字节到达或电机采样时间 |
| 初始化/维护 `_read_positions()` | 每次 `Motor.read_status()` 返回后取 monotonic | 顺序每轴事务完成时间，比批量 drain 分辨率不同，仍非设备采样时间 |
| legacy `snapshot_start/end_monotonic_ns` | 六轴顺序 scan 开始/结束 | 真正覆盖本轮扫描区间；失败时可能不发布完整帧 |
| legacy `per_axis_rx_done...` | `read_state_snapshot()` 中每轴 `read_status()` 返回后 | 保留逐轴接收完成代理，逐轴 start 已在内部 snapshot 但没有发进消息 |
| **Mode3 `snapshot_start/end...`** | `JointPositionServoCore._packet()` 两者都置为打包时 now | **不能用差值计算 UART 事务时长**；不是底层 audit 的 cycle_start/end |
| Mode3 `tx_start_ns/tx_end_ns`、`batch_complete_ns` | 底层六轴 force audit，写入 tracking.motion 行 | serial.write 主机调用区间及批次完成，不是设备接受/执行时刻；顶层反馈包占位 TX 是零 |
| motor ROS `header.stamp` | Bridge/legacy 构造 ROS 消息时取节点时钟 | 发布时刻，不能覆盖或替代上述单调时间 |
| tracking `ns` | 本轮 force 写反馈和 monitor 后取 monotonic | 本轮记录时刻；不是 FK 对应六轴的同步查询时间 |
| 新采集器 callback 时间（拟新增） | callback 入口的 monotonic、wall、ROS time | 记录额外订阅延迟/间隔；不能冒充设备时间或用于跨主机直接比较 monotonic |

Mode3 故障路径 `cycle()` 返回的 fault 包通常只有 epoch 和错误文本，没有完整六轴数组；通用 Bridge 的 `_publish_fault_feedback()` 只有收到完整数组时才发缓存无效力反馈。因此不能假定本入口所有 fault 都会在 timed topic 留下一帧完整末态；需结合原有 fault_snapshot，未来采集器也应保留消息缺口。[S06:253–264、S09:185–203]

### 4.3 米制位置并非同一坐标

由当前代码直接得到：

```text
raw 步数伸出量：s_i = raw_steps_i × 0.000025 m
运动学滑块坐标：q_i = 0.050 + (raw_steps_i - 1000) × 0.000025 m
因此：q_i = s_i + 0.025 m
```

Mode3 Bridge 的 TimedJointFeedback `positions_meters` 使用 q；其 `/joint_states.position` 使用 s。legacy `read_state_snapshot()` 和 timed 发布器均使用 s。[S09:234–250、S13:365–389、S14:1565–1575、S17:25–29]

**估计器应保存原消息不变，并以 raw_steps + 当前几何配置独立生成 q；同时标注 publisher 路径。**不要对原发布器改名/改偏置，也不要对已是 q 的数据再加 25 mm。1000 steps 对应 s=0.025 m、q=0.050 m。若把 legacy `positions_meters` 直接输入历史 FK，纯公共 Z 偏移可能仍得到很小闭链残差；小残差不能检查出该坐标错误。[S18 的约束式也支持这一推论]

## 5. 不启动力控能否连续获取六轴反馈

**源码层面可以。当前默认三进程模式不可以直接这样使用。**

### 5.1 已有非运动读取路径

`production_driver.validate_configuration()` 明确只允许三进程 mock/active，read_only 应选择 `legacy_single_process`；factory 此时创建 `Pus6MotorDriverNode`。[S12:23–40、124–131]

未来实施 E0 时可使用以下参数组合；本次没有执行，也未确认新副本有可运行的安装产物：

| 参数 | 建议值 | 源码理由 |
|---|---|---|
| `driver_architecture` | `legacy_single_process` | 默认 three_process 拒绝 read_only |
| `hardware_mode` | `read_only` | controller 和 bus 阻止寄存器写入；命令/配置/Pause 回调拒绝 |
| `use_j7_servo` | `false` | 避开 J7 另一路串口 backend；启用普通 controller 和背景 poll |
| `write_rate_hz` | `0.0` | 不启动高频 command worker，E0 仅保留读反馈定时器 |
| `auto_connect` | `true` | 只建立本次唯一读取 owner 的连接 |
| `auto_configure` | `false` | 不做任何模式/速度等配置写入 |
| `read_mode` | `full_state` | `position_only` 分支仅发 JointState/raw，不发 timed 完整反馈 |
| `poll_rate_hz` | 先用现有 `10.0` | 静态采集够用；这是配置值，不保证实测 10 Hz |
| `telemetry_publish_mode` | `inline` | 普通 poll 直接发布，不需要启动 async_latest 线程 |

调用链：背景 timer → `_background_poll_and_publish()` → `SixMotorController.read_state_snapshot()` → ID1..6 `Motor.read_status()` → `UartBus.request(0x30)` → timed publisher。连接创建 Motor handles，不 configure；退出 `destroy_node()` 仅 ACTIVE 才 Pause，READ_ONLY 只 close。bus 在 `request_frames()` 发串口前拒绝 `0x32`。[S13–S16]

这里“零写”指**零电机寄存器写/运动或力指令**。读请求仍通过 serial.write 发送 `0x30/0x31` 字节。若要求物理 TX 字节也必须为零，现有电机应答式协议无法在没有现成 owner 发布数据时主动获取连续位置。

直接启动默认 `read_only` 而保持 `use_j7_servo=true` 不作为推荐：该 J7 分支使用另一适配器，普通 controller 未连接，背景 poll 还取决于 `use_j7_servo=false`。不能靠单个 hardware_mode 字符串推断已得到目标链路。[S14:411–434、480–483、489–562]

### 5.2 已有读取路径的缺口

- legacy `UartBus` 开串口没有采用 `exclusive=True`/项目 SerialPortLock；不能与现有控制 owner 同开。若控制已在运行，只订阅已有 timed topic，不启动此 reader。[S16:130–145；对比 S08:1596–1613]
- timed legacy `force_mode_confirmed=True`、`force_hold_valid=True` 没有相应模式读回；`frame_id` 未填；force_valid 检查弱于 Mode3。采集时完整保存，但估计器不能用这些标记证明模式或外参。[S14:1565–1609]
- `read_state_snapshot()` 对 fault、过流或位置越界会抛异常，整轮 snapshot 不发布；上层只警告。因而它不是“无条件持续记录所有故障原码”的采集接口。[S13:348–361、S14:1547–1548、S16 的 validate_status_feedback]
- 没有单独 position_valid；无法从这个 ROS topic 得到逐轴 query-start/raw-response/重试次数。当前 seq 是成功 snapshot 的发布计数，不能单靠 seq 缺口识别失败 scan。
- 当前新副本 `bone_ws/install/setup.bash` 不存在；本次禁止构建，所以仅确认源码支持，不声称该副本现在可以直接启动。

另一条 `ReadOnlyDiagnosticSession` 支持 `0x31` 白名单、独占锁、读 TX/RX 时间和原始帧，退出不 Pause；但默认只读 `0x25/0x2C` 两轮，**没有连续位置 ROS publisher**。调用 `read_register(0x2A)` 能复用读取原语，不能把现有 CLI 说成完整采集器。[S08:1560–1695、1755–1856] 若后续确实需要逐轴失败/原帧全记录，可新增一个独立、带锁的只读 owner 复用该原语；这是备选新增工作，不是本次已存在的接口，也不能与另一个 owner 同时运行。

## 6. 正逆运动学、零位与时间同步

### 6.1 不变约定与尚未标定的部分

当前 YAML：基座半径 0.040 m、平台半径 0.0275 m、杆长 0.084 m，lambda=30°、mu=60°，名义高度 0.13261226796206452 m；base/platform anchors 的数组顺序为 actuator ID1..6。`OPERATING_HOME=[1000]*6`，`STORAGE_PARK=[0]*6`；q_HOME=0.050 m。原始行程与几何 q 的偏置必须保留。[S19]

`geometry_config._candidate_paths()` 按显式 path、`PUS6_GEOMETRY_CONFIG`、源码配置和安装 share 查找。未来运行时应记录实际选中的配置路径/值；本次未加载 ROS 环境，未证明任何安装包与此 checkout 相同。[S20:91–128]

配置自带 `pending_final_assembly_confirmation`、anchors/长度/零位 pending；IMU 两组旋转、平移、base-platform lever-arm 全为 null。它们是**现有软件模型及待确认标记**，不能推断机器人现在尚未装配，也不能推断已经完成精密几何或外参标定。[S19:1–13、46–50、74–86]

姿态为 `[x,y,z,roll,pitch,yaw]`，SI m/rad，`R=Rz(yaw)Ry(pitch)Rx(roll)`；腿 i 的约束为 `||p+Rb_i-[a_ix,a_iy,q_i]||=L`。不能把 q 当斜杆长度。IK 用 `q_i=pz_i-sqrt(L²-dx²-dy²)`，实际分支保持不变。[S18:117–182、248–250、310–318]

Mode3 直接在进程内调用 IK/FK，没有走历史 Cartesian PoseStamped→IK ROS 节点。历史 `kinematics_node` 不检查/转换输入 frame_id；其 frame 字符串不能代替外参变换。Bridge timed 标 `pus6_base`，历史 FK 输出标 `base_link`，H30 TF 标 world→IMU link；本次未找到可证明它们已通过测量外参全部连通的依据。[S02、S09、S21:255–269、S23:191–201]

`apply_z90_transform()` 是保留的相对旋转共轭变换 `C R(q0⁻¹q) Cᵀ`；它没有给出传感器安装平移，不处理杆臂加速度，不能当作完整刚体外参标定。两台 IMU 捕获各自 q0 也不保证绝对航向共享同一个世界参考。[S03、S22]

### 6.2 当前 Mode3 FK 与历史独立节点

| 项目 | 当前 Mode3 | 历史独立 FK |
|---|---|---|
| 起点 | `DualImuPlan` 用初始化实际六轴 raw → q → FK；建立差分 IK | 持续订阅 timed |
| 运行 FK | `MotionFeedbackBridge.with_fk()`，在 AsyncRecords worker 内 | `Pus6FkNode.process_query()` |
| 同步 | 直接把该批六轴位置送 FK，不用各轴 RX 插值 | 每轴 buffer，严格左右包络、线性插值、禁止外推 |
| 查询时刻 | tracking 行 `ns` 不是共同 motor/IMU 查询点 | `now_monotonic-fixed_lag_delay`，默认 50 ms，可参数覆盖 |
| 解算 | shared `forward_kinematics_with_metrics`，warm start 上次 pose | 同求解器，max_iter=25，加 residual 与分支跳变检查 |
| 输出 | tracking `actual_pose_m_rad/fk_converged`，异步 fk_status 返回 Parent | `/pus6/fk/state`、`/pus6/fk/pose`，FkStateStamped |
| 额外检查 | converged 且 finite；不沿用独立节点整套 jump 检查 | residual、平移/SO3 跳变，未满足同步不发 FK |

依据：[S04–S07、S18、S21、S25]。独立节点默认 200 Hz 查询不表示编码器 200 Hz 采样；50 ms fixed lag 也不自动适合 10 Hz 顺序扫描，应依据未来记录的实际包络选择查询延迟/有效公共区间，不规定新的运动门槛。

公共 FK 是六约束阻尼 Gauss-Newton/LM 迭代，默认 30 次、tol=1e-10；代码注释写 Armijo，但实际只取 `x_k+dx`，没有真正回溯线搜索。没有证明全局唯一解或所有构型可观测。小几何残差、FK 收敛和同模型 IK/FK 一致都不是外部精度真值。[S18:239–355]

状态同步器可复用逐轴 buffer、包络和插值权重，但它不统一 IMU，且 push_feedback 默认信任发布器的米制语义、未将 cycle/epoch 保存进内部历史。对 legacy 数据应先在估计器侧由 raw 重建 q，并保留源消息和采集会话边界。[S25:62–126、128–248]

## 7. 现有记录与测试：能复用什么

| 资产 | 可复用能力 | 不能直接照搬的原因 |
|---|---|---|
| `j9_1_dual_imu_translation_recorder.py` | 两路 topic 订阅，wall/monotonic/header、q/gyro/accel 列；pairing 统计 | runner 默认启动 IMU，先单独访问 motor；仅初始电机/FK，不连续采编码器；callback 同步写文件；不保存 covariance/TID；每条消息无条件 `Rotation.from_quat`，部分帧可异常或无效值混入 |
| `j9_1_platform_imu_recorder.py` | q 校验、q0、单路 gyro 与主机时间参考 | 丢弃无 q 帧；不记录 accel；同帧 gyro 无独立 validity；不适合完整原始双 IMU 采集 |
| `DualQuaternionBuffer` | q SLERP、包络/新鲜度诊断 | 仅 q、短历史；构造上层 source 会运行 ROS；不能作为全量原始 recorder |
| `AsyncRecords` | Queue(8192)、put_nowait、异步 JSONL、dropped/error/close | 通用 append 可能复用旧文件；worker 异常退出后无自动恢复；不是无损记录保证；新增采集需独立新目录和会话元数据 |
| `AsyncSerialTrace` | 既有 owner 内记录 TX/RX 字节、解帧、host ns | 当前只包电机 serial，不含 H30；已有 ROS sidecar 无法获取这些字节；不可为录包另开串口 |
| `TimedJointFeedback` | 原 steps、六轴 host RX、力/电流/故障、source/seq | 见第 4–5 节的发布器差异、故障缺帧和字段缺口 |
| `FixedLagJointSynchronizer` 与纯 FK | 可供新增离线统一时刻重建使用 | 当前 Mode3 未使用该同步链；输入 q 语义与 frame 必须先明确 |
| J9 杆臂分析 | 既有可辨识性、噪声和数据缺失分析参考 | moving-average+numpy.gradient 是离线中央差分，不能作为因果在线角加速度器；现有报告未接受杆臂估计 |

来源：[S03–S04、S07、S15、S21、S25–S28]。J9 translation runner 的 `start_nodes=False` 只禁用 IMU spawn，不能禁用其最初 motor audit；不能把这个选项解释为“完全只订阅”。

### 7.1 本副本实际存在的数据

- [R01] `run_20261107_132820_919946` 包含 tracking、serial_bytes、rx_frames、fault_snapshot、child/bridge report。此次**只读遍历已有 tracking**得到 599 行，与报告 control_cycles=599 一致；source=REAL_HARDWARE、outcome=fault、历史 hardware_write_count=3612、recording_complete=true。上述历史 3612 次写与本次审计 0 次写严格分开。
- R01 第一行保存双 q 的共同样本/左右包络时间、PI-D 输入及本轮 encoder RX。其 `feedback_rx_ns` 前四轴同为 `187754211522565`，后两轴同为 `187754213941764`，直接支持“批量 drain 时间”的解释；不支持六轴同时采样。tracking 没有原始 IMU gyro/accel/TID/设备时间。
- [R02] J9 dual_imu_baseline CSV 确实含两路原始 q/gyro/accel 及主机、header 时间；metadata 保存 `preflight_motor_steps` 和 `fk_relative_pose`，没有连续六轴 timed 流，没有 covariance/设备 TID。可用于历史数据格式与静态噪声探索，不能补齐同一时刻编码器动态记录。
- [R03] 杆臂分析 `lever_arm_estimates_mm` 的 roll/pitch/yaw/combined 均 null，结论 `NOT_RELIABLY_IDENTIFIABLE`，原因包括历史姿态数据缺平台 accel、可靠平台原点加速度不足。不能把矩阵 rank=3 或先前做过分析视为杆臂已标定。
- [D03] 文档提到后续 `run_20261107_144031_951372`、`...152400_172980`、`...161516_844033`；这三个目录在当前 Clone 中不存在。因此这里只能称文档叙述，不能当本副本可复查的原始证据。缺失不代表那些实验未发生。

### 7.2 已有测试覆盖边界（本次均未运行）

| 测试源码 | 所见覆盖 | 仍不能证明 |
|---|---|---|
| H30 `test_h30_protocol.cpp:14–20` | 分帧恢复、单位缩放、TID 解析、坏校验恢复 | ROS 发布保留 TID、设备时间支持、现场频率和同步 |
| Force `test_mode3_three_process.py:37–63,66–142,162–182` | 参考 seq/epoch、超时；异步队列不阻塞且计丢失；Mock 故障/退出 | 原始 IMU 全记录和新估计器性能 |
| `test_force_feedback_chain.py` 与 `test_state_synchronizer.py` | 力字段链路、逐轴同步相关软件用例 | 外部标定、硬件采样时间和真实精度 |
| motor `test_motor_driver_node.py:47–92` | FakeBus 注入后 READ_ONLY 轮询/命令/配置/Pause/销毁零寄存器写 | 指定 legacy+关闭 J7 的真实启动到退出全路径、实际设备连续反馈 |
| `test_six_motor_controller.py:283–315` | READ_ONLY 允许读、拒绝写 | 真实端口占用互斥和现场异常完整记录 |
| `test_j14_a2_p1_production.py` | factory/三进程与 legacy 选择、参数约束等 | 不能因 legacy Mock factory 测试而宣布 read_only 真机已通过 |
| J9 dual recorder test:16–85 | 合成完整 Imu 的重力移除、统计和配对 | partial Imu/covariance 缺失、TID 丢失、持续编码器记录 |

测试是可复用的用例依据，不报告新的 PASS/FAIL。

## 8. 最小新增只读采集架构

```mermaid
flowchart LR
    I1[唯一 Base H30 driver] --> A[/pus6/imu_base/data]
    I2[唯一 Platform H30 driver] --> B[/pus6/imu_platform/data]
    U[已有控制 owner 或独立 legacy read_only owner 二选一] --> C[/pus6/joint_feedback/timed]
    A --> R[新增独立 ROS2 订阅采集程序]
    B --> R
    C --> R
    R --> W[独立记录 worker]
    W --> F[新 results 会话: 三路未同步原始流和元数据]
    F --> S[离线 q 映射 / 逐轴包络 / IMU 对齐 / FK / 估计]
```

**新增部分是方案，尚未实现。**先保留异步原始事件，后做共同时间重建，不为了凑成“完整一行”丢掉 gyro-only 或 accel-only 消息。记录程序无控制 publisher、不调用 motor service、不 spawn 传感器/控制程序、不导入会运行硬件初始化的 runner，不消费控制 IPC。

拟记录字段：

| 流 | 必须保存 | 明确不可获得/额外处理 |
|---|---|---|
| 每路 Imu 每条消息 | topic、来源标识、header sec/nanosec/frame_id，q/gyro/accel 全字段，三组 covariance 原数组，本地 sequence，callback monotonic/wall/ROS time | 每组依据 covariance[0]、finite、q norm 分别判有效；不自动填上次有效值冒充同帧；TID/device_sample_time 标 unavailable |
| 每条 timed feedback | 完整消息全部字段、六轴 raw_steps、各轴 RX、snapshot 区间、seq、source、fault/force flags，callback 三类时间和本地序号 | 原 `positions_meters` 原样保留；另派生 `q_geometry_m`；标注 legacy/Mode3，legacy force_mode 标记不被当已验证 |
| 会话元数据 | commit、分支、实际模型路径/值、publisher 标识、ROS_DOMAIN_ID、use_sim_time、QoS、采集起止、软件/硬件来源、队列 drop/error、单位与外参状态 | 有意义的时间点成对记录 ROS/wall 与 monotonic，保留时钟跳变；不杜撰固定 offset 或硬件时间 |
| 派生同步/FK | 共同查询 ns、各源/各轴左右包络 ns、权重、原事件序号、FK 收敛/残差/迭代和原 q | 保留原始时间；失败/不满足包络时标记不可用，不外推、不用目标代替反馈 |

订阅使用与现有 best-effort `qos_profile_sensor_data` 相容的 QoS。可靠订阅不能假定能连接 best-effort publisher。磁盘写与同步/FK移到独立采集进程的 worker，队列有界并记录丢失，不向控制链增加新 watchdog。需在新采集器中保存每个订阅事件，不照搬控制器 latest-value 策略导致研究数据被静默覆盖。

若需要**完整设备级原始信息**，只有 ROS sidecar 不够：后续必须另行授权对 H30 publisher 做向后兼容的元数据旁路，保留 TID、可选 0x51/0x52、接收/解帧单调时间、presence/error 状态；先确认设备实际输出字段和时钟语义。不能在不改 publisher 的限制下声称 sidecar 已满足这一要求。当前已有接口可先支持主机时间版本的静态采集，不必先等待该增强，也不能将其结果写成设备同步结果。

## 9. E0 静态采集实施建议（方案，未执行）

这里仅使用用户明确的“E0 静态采集”含义；采集时长、姿态、数据率和验收数值尚未从研究 PDF 核对。

1. 在安全静止、机构能保持支撑的实际状态采集；不为满足软件参考而移动到 HOME、不 Tare、不切模式、不写保持力。只读查询不会使既有危险运动停止；若现场仍在运动/实验运行，应由操作者处理实际状态，采集程序不能通过“零指令”宣称静止安全。
2. 有既有 IMU/motor publisher 时只订阅，不启动第二 reader。没有 motor source 时，在后续明确硬件读取授权下使用第 5.1 节现有 read_only owner；不启动 Mode3 替代读取。没有 IMU publisher 时也需要另行启动唯一 H30 驱动，本次不做。
3. 建议先记录一个约 60 s 静止片段作为**工程建议**，无需运动。以真实 header 和 callback 间隔统计各类 gyro/accel/q 的有效数与频率，不能把“Imu 消息频率”当作三种测量各自频率。电机先用现有 10 Hz 背景 full_state；不足时针对研究需求再决定调整，不能冒充 50 Hz。
4. 所有消息先按第 8 节保存，raw steps 不改；显式生成 q 并计算离线 FK。静态各轴时间不同的影响可以量化，但不能因此把六轴时间设成一样。新采集文件放 `results/dual_imu_6pus_state_estimation/e0_<唯一会话>/`，不复用已有文件；这是拟定位置，本次没有创建数据目录。
5. 静态片段可检查 gyro 偏置/噪声、accel 模长与重力一致性、q 漂移、编码器静态变化、消息间隔/丢失/时钟跳变及 FK 求解一致性。单一姿态的静态 accel 不能独立识别完整三轴 scale/bias/misalignment，也不能验证动态杆臂或世界平移精度。
6. 如报告要求 Allan 方差/长期温漂，需据其目标重新选择足够时长；60 s 不作为已满足此类识别的承诺。H30 temperature 单独 topic 可额外记录，但不与当前 Imu 帧号强行关联。
7. 结束时只停采集和本次拥有的 read_only reader，关闭文件/端口，不自动 HOME/Pause/Mode0/恢复力。记录实际寄存器写次数与读 TX 次数的区别；这些是将来实现需核对的结果，不是本次已有真机结论。

## 10. 研究报告 E0—E11 对照状态与缺失条件

### 10.1 编号对照状态

| 编号 | 当前可合法确认 | 状态 |
|---|---|---|
| E0 | 用户称静态采集；源码能力与建议见第 5、8、9 节；具体 PDF 定义未取得 | PARTIAL / REPORT_UNAVAILABLE |
| E1 | 未取得报告的目标、输入、工况及指标，不能映射旧实验 | REPORT_UNAVAILABLE |
| E2 | 同上 | REPORT_UNAVAILABLE |
| E3 | 同上 | REPORT_UNAVAILABLE |
| E4 | 同上 | REPORT_UNAVAILABLE |
| E5 | 同上 | REPORT_UNAVAILABLE |
| E6 | 同上 | REPORT_UNAVAILABLE |
| E7 | 同上 | REPORT_UNAVAILABLE |
| E8 | 同上 | REPORT_UNAVAILABLE |
| E9 | 同上 | REPORT_UNAVAILABLE |
| E10 | 同上 | REPORT_UNAVAILABLE |
| E11 | 同上 | REPORT_UNAVAILABLE |

仓库旧 J13 的 E0 和历史审计的 E11 是不同编号体系，不冒充本报告实验。取得 PDF 后应补齐“页码/实验原义→所需观测→当前接口/现有证据→缺口”，而不是给上述编号猜一个实验名。

### 10.2 可确认的数据条件（尚未按研究报告编号归类）

| 研究条件 | 当前具备 | 缺失/待核实条件 |
|---|---|---|
| 双 IMU q、gyro、specific force | 现有 H30 parser/ROS topic 支持，J9 CSV 有历史例子 | 当前现场配置/各字段频率、partial message 分布、协方差与原始有效性完整保存 |
| 六轴编码器连续反馈 | 只读 full_state 或现有 Mode3 timed；原 steps 和 host RX | 现场只读持续运行未验证；不能用 Mode3 默认入口当无运动采集 |
| 统一时间 | 同 NUC 主机单调时钟可关联，已有逐轴包络工具 | TID/device time 当前丢弃；USB/串口/DDS延迟与两 IMU时钟 offset/drift 无实测；触发/同步线是否有接口未知 |
| 闭链约束与相对六自由度 FK | 已有 nominal anchors、SI 模型、FK/IK | 实机几何修正、真实支链编号核对、编码器零偏/尺度/回差误差；本次不可凭配置 pending 推断物理现况 |
| 双 IMU 外参和杆臂 | 既有相对姿态 Z90 约定与历史分析 | YAML 的两个旋转/平移及 lever-arm null，R03 无可靠估计；需实测、标定、不覆盖旧控制外参 |
| 在线惯性/运动学融合 | 可复用数学和数据工具 | 在当前 Mode3 主链未见本课题融合状态、bias/covariance 传播和更新接口；新增独立估计程序仍需实现，不能把 LADRC LESO 当六自由度状态估计器 |
| 独立真值 | 当前已查看记录主要是 encoder FK、IMU 和目标 | 未见该课题可追溯、同步的外部 6DoF pose 真值数据；相机/mocap/光学跟踪器及其精度、时间、外参/遮挡状态均 UNVERIFIED |
| 精度评价与可观测性 | 可做同模型一致性和静态噪声统计 | FK 不是其融合算法的独立真值；指令不是实际位姿；世界位置/速度及 IMU bias 的可观测性需按 PDF 状态定义、激励和辅助观测分析 |

最后一行是由当前数据来源推得的研究边界：FK 给的是相对基座几何位姿，双 IMU 及闭链约束不能仅凭已有代码就证明世界绝对位置可观测；本次不替代缺失报告中的理论推导。

## 11. 风险与后续实现顺序

优先处理的数据语义问题是：**raw→q 偏置、IMU partial validity、host time 与 device time 区分、legacy 模式标记失真、Mode3 snapshot 时间占位、现有日志不是完整原始数据**。它们会直接使融合数据解释错误，应在独立采集/估计层显式处理；本次不改现有驱动。

真实硬件风险限于：重复 owner 争串口、启动默认 active/Mode3 产生力或运动、已有机构在非安全状态下无人停止、误用历史 runner 隐式启动设备。不把日志队列丢失、FK 计算失败等研究质量问题额外升级为新的控制运动阻断条件。

建议顺序：

1. 取得指定研究 PDF，完成第 10 节编号/附录接口对照，确认状态、frame/units 和真值需求；保留本报告源码结论。
2. 新增独立只读 ROS 采集程序：三路原事件、covariance/flags、时间与 seq；不改控制算法，不改底层协议。
3. 新增离线读取/同步适配：从 raw 重建 q；同 NUC host 时间包络；派生 FK 和数据可用性。先用现有文件核查格式与数学实现，明确历史样本缺哪些输入。
4. 若需要本报告第 5.1 节读取链，后续只对该启动/关闭路径做针对性的无设备写验证；再在另行授权后做最小 E0 静态采集。不要先运行 Mode3，不为采集改模式或 HOME。
5. 根据 E0 和研究报告需求，再决定 H30 元数据旁路、几何/外参/杆臂标定、独立真值设备。TID/设备时间增强保持原 data topic 向后兼容，须另行实现授权。
6. 先独立离线融合，再独立在线 shadow 估计；实验 E1—E11 按 PDF 定义及真实所需条件安排。估计输出不接管现有控制链，除非后续明确要求。

本步骤结束于审计与方案，没有实施以上新增代码或执行任何硬件采集。

## 12. 关键源码与证据索引

所有行号基于上述 commit；链接相对于本报告目录。正文 `[Sxx]` 指本表，数字范围为对应关键段，非全文逐字引用。

| ID | 文件 | 关键行/调用 |
|---|---|---|
| S01 | [h30_protocol.cpp](../../../bone_ws/src/h30_imu/src/h30_protocol.cpp)、[h30_protocol.hpp](../../../bone_ws/src/h30_imu/include/h30_imu/h30_protocol.hpp) | cpp 18–48；hpp 7–23：帧、optional、TID、校验 |
| S02 | [h30_imu_node.cpp](../../../bone_ws/src/h30_imu/src/h30_imu_node.cpp) | 40–51 QoS；56–82串口；84–108 发布 |
| S03 | [dual_imu_attitude.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/dual_imu_attitude.py) | 33–82 buffer；111–158 相对姿态/控制 |
| S04 | [mode3_dual_imu.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_dual_imu.py) | 48–87 初始 FK；105–143 IK；235–324 ROS；327–419 CLI |
| S05 | [mode3_process_runtime.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py) | 15–80 Parent；89–111 报告 |
| S06 | [mode3_process_child.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py) | 61–79 初始化；101–159读取/模式；161–252 周期/包；253–283故障 |
| S07 | [mode3_process_bridge.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_bridge.py) | 20–60 ROS Bridge、异步 FK 与 status |
| S08 | [j14_process_uart.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py) | 57–100 IPC；449–517 初始化；843–851 force字段；1141–1267 Child；1304–1378派生；1560–1856诊断 |
| S09 | [j14_feedback_bridge.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_feedback_bridge.py) | 40–65 force有效性；82–91话题；185–203故障；205–291 timed/JS |
| S10 | [j7_six_axis_servo_transport.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_six_axis_servo_transport.py) | 784–984 六轴0x27、drain计时 |
| S11 | [j7_real_uart_adapter.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_real_uart_adapter.py)、[j7_servo_feedback_scheduler.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_servo_feedback_scheduler.py) | adapter 405–472、617–641；scheduler 366–515、650–665 |
| S12 | [production_driver.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/production_driver.py) | 14–40参数约束；124–151 factory/main |
| S13 | [six_motor_controller.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/six_motor_controller.py) | 257–279连接；332–392 snapshot；394–432位置；859–867退出 |
| S14 | [motor_driver_node.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/motor_driver_node.py) | 150–168默认；247–284话题；411–483后端/timer；489–562 J7；564–592拒绝命令；1490–1609读取发布；1721–1796退出/入口 |
| S15 | [TimedJointFeedback.msg](../../../bone_ws/src/pus6_msgs/msg/TimedJointFeedback.msg)、[FkStateStamped.msg](../../../bone_ws/src/pus6_msgs/msg/FkStateStamped.msg) | 全文消息字段与时间注释 |
| S16 | [protocol.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/protocol.py)、[motor.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/motor.py)、[uart_bus.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/uart_bus.py)、[safety.py](../../../bone_ws/src/pus6_motor_driver/pus6_motor_driver/safety.py) | protocol 150–212、260–300；motor 54–85；bus 130–145、250–330；safety 220–222、366–400 |
| S17 | [force_pipeline.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/force_pipeline.py) | 25–29 raw→q |
| S18 | [analytical_6pus.py](../../../bone_ws/src/pus6_kinematics/pus6_kinematics/analytical_6pus.py) | 56–115模型；117–182 IK；239–355 FK |
| S19 | [6pus_geometry.yaml](../../../bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml) | 1–86 参数、腿序、零位、pending外参 |
| S20 | [geometry_config.py](../../../bone_ws/src/pus6_kinematics/pus6_kinematics/geometry_config.py) | 91–128 路径优先级 |
| S21 | [fk_node.py](../../../bone_ws/src/pus6_kinematics/pus6_kinematics/fk_node.py) | 61–143默认/话题；173–285 fixed lag/FK发布 |
| S22 | [position_attitude_math.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/position_attitude_math.py) | 33–41 相对旋转/Z90 |
| S23 | [kinematics_node.py](../../../bone_ws/src/pus6_kinematics/pus6_kinematics/kinematics_node.py) | 97–125接口；165–207 IK/忽略frame |
| S24 | [three-process shell](../../../bone_ws/scripts/run_mode3_dual_imu_three_process.sh)、[shell](../../../bone_ws/scripts/run_mode3_dual_imu.sh)、[Python入口](../../../bone_ws/scripts/run_mode3_dual_imu.py) | 全文：3层入口；未执行 |
| S25 | [state_synchronizer.py](../../../bone_ws/src/pus6_kinematics/pus6_kinematics/state_synchronizer.py) | 62–126 入库；128–248包络/插值 |
| S26 | [process_recording.py](../../../bone_ws/src/pus6_force_control/pus6_force_control/process_recording.py) | 11–42有界队列；45–69串口记录 |
| S27 | [J9 dual recorder](../../../bone_ws/src/h30_imu/scripts/j9_1_dual_imu_translation_recorder.py)、[platform recorder](../../../bone_ws/src/h30_imu/scripts/j9_1_platform_imu_recorder.py) | dual 62–109、112–258、363–469；platform 29–46、222–290 |
| S28 | [j9_1_platform_lever_arm_analysis.py](../../../bone_ws/src/h30_imu/scripts/j9_1_platform_lever_arm_analysis.py) | 213–240、360–363：离线滤波差分 |
| D01 | [YIS通讯协议.pdf](../../../hardware/功能模块/WHEELTEC_H30惯导产品资料/WHEELTEC_H30惯导产品资料/1.用户手册/4.YIS通讯协议.pdf) | §2.1.1–2.1.2 帧号、TLV、单位和采样/Dataready时间；本次用 pdftotext 读取相关文本 |
| D02 | [当前控制方法](../../../docs/control/dual_imu_position_force.md)、[三进程说明](../../../docs/architecture/three_process.md) | 与当前源码交叉核查；不能替代源码 |
| D03 | [实验索引](../../../docs/experiments/README.md) | 后续运行目录引用与本地缺失的边界 |
| R01 | [Mode3历史运行](../../../results/mode3_dual_imu/run_20261107_132820_919946/) | tracking.jsonl、dual_imu_report.json、fault_snapshot.json；本次只读 |
| R02 | [J9历史静态数据](../../../results/j9_1/dual_imu_baseline/) | 20260903_195448 CSV 与 metadata；本次只读 |
| R03 | [杆臂分析](../../../results/j9_1/platform_lever_arm_analysis/j9_1_4f_platform_lever_arm_identifiability.json) | 1072–1117：未接受估计、不可辨识结论 |

## 13. README 与实际入口的差异（仅记录）

1. 根目录中英文 README 和 long_running.md 引用 `run_force_dual_imu_native_pid.sh`，当前源码不存在该文件；实际存在 S24 的有时限 Mode3 三进程入口。
2. 当前 `mode3_dual_imu.main()` parser 没有 `--software-check`、`--continuous`、`--auto-home`；默认 hardware duration=60 s。不能据 README 宣称现有入口默认持续运行、Ctrl+C 自动 Servo Home。
3. README 的构建/运行绝对路径仍指向原工程；本副本未构建，没有 install/setup.bash。禁止为验证文档而执行这些启动命令。
4. 本次只记录上述差异，没有补脚本、改 CLI、修路径或复刻历史功能。

本报告状态：**源码及当前文件的数据链路审计完成；研究 PDF 指定页和 E0—E11 原定义对照待输入。无真机操作，硬件写入 0。**
