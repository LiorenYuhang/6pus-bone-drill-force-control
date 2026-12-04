# 两阶段双 IMU 外参自标定 V1：实现与实际执行状态

2026-11-27，Asia/Shanghai。**数学模型、两个估计器、逐轴时间/FK/连续导数、第一阶段六自由度原生参考适配器及第二阶段只订阅入口已实现并运行软件验证。用户“继续”后实际尝试第一阶段启动，但在进入力控阶段触发原生调度保护，control_cycles=0，组合轨迹未执行。终态STOP_UNCONFIRMED，已停止且未重试；仍无已接受的实物外参。**

软件配置没有球副安装轴或绝对摆角限值，无法从电机寄存器判断干涉。用户继续指令后按选定方案接入唯一原生控制链。本次失败后新的必要现场信息是**独立停止确认**：第4轴锚定确认失败，不能只凭Mode0读回宣布物理安全。已明确通知用户并请求现场处理，尚未收到该次独立停止确认。不再访问电机，也不自动重启。

## 1. 本轮实际硬件动作

在首次启动前执行一次已有 `dynamic_experiments/read_state_once.py` 白名单查询：0x31 READ，6轴×5个寄存器，全部成功，没有重试或初始化/切模式/运动。该次查询记录：

`results/dual_imu_6pus_state_estimation/extrinsic_calibration/current_readonly_20261127.json`

- ID1..6 raw_steps：`[982,1006,998,1000,1007,983]`。
- 6轴 Mode0，fault=0，电流读回均为0（仅当次快照）。
- 查询前没有其他原生运动、IMU driver 或采集进程运行；查询独占 UART 后关闭。
- **这次只读查询motor_register_write_count=0**，不能沿用为后续原生启动的写次数。
- 用户继续后另有一次真实启动，详细如下；未连接视觉、未HOME，未自行增加恢复命令。

真实启动目录：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_real_20261127_193432/`。

- H30两路真实驱动及独立采集器启动，各保存664条IMU消息，异步队列丢失0；缺少六轴反馈和control_tracking，recording_complete=false，不能标定。
- 原生报错：`enter_force_mode_failure: ... Servo scheduler deadline exceeded: gap 1147.5ms > 1000.0ms; recovered_mode0`。
- control_cycles=0，all_mode3_confirmed=false，serial_closed=true。不能把0控制周期等同于零物理位移证明。
- **硬件寄存器写入8次**，逐帧TX日志与原生report一致：0x25模式写2次、0x1A原生Pause6次；没有0x27/0x29运行控制写。原生退出动作计入这8次，不是采集器写入。
- 终态 `outcome=exit_unconfirmed`、`STOP_UNCONFIRMED`。六轴观察模式均0，但第4轴 `anchor_confirmed=false`，原生报告 `independent_stop_required=true`。已通知操作者独立停止，不能用其它五轴成功或三次观察覆盖该故障。
- 本次创建的驱动/采集器/Child/Bridge已退出，未启动第二次硬件实验。

根因与最小修复（只改本阶段适配器）：原生 `ProcessClient` 完成握手即启动scheduler；新 `CalibrationPlan.__init__` 却执行完整100s轨迹预测、Jacobian和CSV保存，直到首次参考发布才返回。真实servo_start至首次参考 **927.556ms**（Parent握手完成后922.228ms），加后续力控配置时间触发既有1s保护。不是IMU数据本身过期，也不是ESKF离线优化在实时环运行。

已移除该处长计算和文件IO：启动工厂只做0.1s采样现有IK的轻量边界核查，每个在线目标继续精确IK/原生限位检查；完整200Hz预测和CSV推迟到原生owner、source和collector均关闭后。预先离线的完整名义轨迹/机械检查仍保留。没有修改1s scheduler保护、100ms IMU保护、PID或UART。

修复后完整100s构造的纯软件实测 **33.154ms**，没有创建ProcessClient或UART。2s原生Mock正常完成，首参考延迟 **15.893ms**，hardware_write_count=0；路径为 `native_adapter_mock_startup_fix_20261127/`。新增回归测试禁止工厂调用全预测/保存函数。**尚未真机复测**，不能把Mock结果写成故障已在硬件消失。详细机读证据见 `startup_failure_analysis.json`、`full_duration_construction_after_fix.json`。

原始 E0/M1、ESKF V1、离线基线、视觉代码、机构配置、PID、UART/原生控制均未修改。原工作区已有的 README/源码修改及历史文档删除保留，没有 commit/push。

## 2. 实现

详细推导见 MODEL.md，命令和调用见 README.md。

- A：16维联合参数，Platform安装SO(3)、杆臂、gyro/accel bias、B系重力、主机有效时间偏移。实际 FK 作为参考，soft-L1 非线性最小二乘，独立时间段验证；不使用 Base 未标定安装作为真值。
- B：刚体双IMU相对变换，A阶段Platform偏置锚下估计Base偏置；没有锚的相对-only模式保留三维加计偏置规范自由度，不输出假的单端bias。
- `T_B_IB=T_B_P T_P_IP inv(T_IB_IP)`。传播A偏置锚引入的A/B交叉协方差，给出复合Base旋转/杆臂/有效偏移的条件协方差。
- 复用现有逐轴raw_steps映射、对齐和FK；记录每轴RX、来源、插值、扫描跨度、舍弃原因。固定结点五次样条及SO(3)右Jacobian解析导数，不对量化FK直接二次差分。
- A遇反馈长间断按连续段处理；B遇IMU通道缺测块先求共同连续支持，不平滑填过缺失块。B真实程序检查**未平滑的逐帧FK**及原始轴波动，内部构型变化时不导出有效刚体变换。
- 真实安装候选导出为 `candidate_not_measured_do_not_enable_full_eskf`，没有改ESKF配置或把候选自动改称measured。设备采样时钟仍unavailable，优化得到的是主机记录链路的有效偏移。

## 3. 软件与已知真值结果

启动修复前单元及结果测试：11 passed，18.94 s，无skip，见 `tests_delivery_20261127.txt`；修复后另含禁止启动工厂长计算/文件IO的回归项，最终 **12 passed，18.94 s，无skip**，原始输出见 `results/dual_imu_6pus_state_estimation/extrinsic_calibration/tests_after_startup_fix_20261127.txt`。

覆盖SE(3)复合、SO(3)连续导数/符号、安装/杆臂/时差/偏置联合辨识、PSD与共享锚不确定度、静态退化、部分IMU通道、缺失块、平滑轨迹边界及串行异步量化全数据链路。全部Python文件通过AST语法解析。

独立世界三角运动生成器的最终结果：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/synthetic_20261127_final/`。A/B使用独立噪声会话，B锚使用A估计出的偏置及协方差，不把已知真值偏置悄悄输入成拟合结果。下表为**合成已知真值误差，仅软件证据**：

|场景|A安装旋转误差|A杆臂误差|A偏移误差|B相对旋转误差|B相对杆臂误差|B相对偏移误差|
|---|---:|---:|---:|---:|---:|---:|
|低噪声，加计σ=0.002m/s²|0.000658°|0.0518mm|0.00147ms|0.000844°|0.0533mm|0.000339ms|
|较高噪声，加计σ=0.015m/s²|0.00483°|0.397mm|0.0111ms|0.00608°|0.403mm|0.000281ms|

低噪声A gyro bias向量误差约9.93e-6rad/s、accel bias误差0.000620m/s²；B Base gyro bias误差1.63e-5rad/s、Base accel bias误差0.000676m/s²。较高噪声对应bias误差见JSON，不将其当H30设备标定性能。

最终复合Base外参误差：低噪声旋转约0.00132°、杆臂0.103mm；较高噪声旋转约0.00949°、杆臂0.784mm。完整共享锚协方差和参数相关性已保存。

A有丰富旋转的条件data-only rank=16/16；固定姿态静态rank=6/16，安装、杆臂和偏移正式字段为null。静态优化器仍可能给出任意数值候选，但这些不会作为可辨识安装输出。B有锚场景rank=13/13；无锚的相对-only演示单端加计bias均为null。

另执行**已知世界运动→50Hz逐轴串行反馈（跨度12.5ms）→25µm steps量化→原始partial IMU JSONL→现有逐轴对齐/FK→连续拟合→A标定**：

`results/dual_imu_6pus_state_estimation/extrinsic_calibration/synthetic_pipeline_20261127/`

- 旋转误差0.00514°，杆臂误差0.286mm，有效偏移误差0.0258ms；accel bias向量误差0.00258m/s²。
- 原始gyro-only/accel-only分别有效，来源/未来样本明确标为非因果；不是将整组原始扫描视为同时采样。
- 仿真几何和生成器一致；这些很小误差不能迁移为真实机构安装精度。

第一阶段原生参考适配器实际进行了2s Mock：`native_adapter_mock_20261127_v2/`。Parent→Child→Bridge正常，initial_hold/stabilize/final_hold均走现有路径，outcome=motion_complete、all_mode0_exit_confirmed=true、hardware_write_count=0。Mock无真实IMU数据，不能称为真机采集或真实实时性通过。

首次Mock因新预测summary含NumPy数组导致原生JSON序列化失败；仅修复新适配器将summary转为JSON类型，未改原生控制。失败记录仍在 `native_adapter_mock_20261127/`，不计为成功。

## 4. 第一阶段轨迹与约束计算

选定路径：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/stage_A_two_tone_plan_20261127/`。

- spec.json：原生适配器直接读取的参数。
- reference_prediction.csv：200Hz名义pose、每轴q/raw_steps、速度、加速度预测。
- prediction.json：按本次实测起点计算的机械与Jacobian结果。
- design_information.json：两个**假设性**杆臂设计情景的联合Fisher/协方差；不是安装外参。
- reference.png：名义期望曲线，没有冒充实际运动。

100s，总幅值XYZ±[0.5,0.5,0.3]mm，RPY各±3°上界；前后5s静止，8s渐入/渐出。XYZ频率[0.19,0.23,0.29]Hz；旋转75%主频[0.17,0.37,0.53]Hz+25%副频[0.71,0.83,0.97]Hz，独立相位。二频幅值权重和为1。

|轴ID|raw最小/最大steps|峰速mm/s|峰加速度mm/s²|距原软件边界最小余量steps|
|---|---|---:|---:|---:|
|1|901.714 / 1063.423|5.235|15.588|701.714|
|2|937.169 / 1075.881|5.290|18.323|724.119|
|3|906.369 / 1080.748|4.374|16.293|706.369|
|4|923.192 / 1073.662|4.117|15.750|723.192|
|5|935.414 / 1076.014|5.450|18.166|723.986|
|6|908.229 / 1058.465|4.731|15.793|708.229|

最大轴速5.450mm/s、最大轴加速度18.323mm/s²，低于此前M1-Z参考的6.283/19.928名义预测；这只是同类参考的数值比较，不是额定能力或机械安全认证。软件范围200–1800steps、名义最小余量约17.54mm。活体device limits尚未由运行owner读取，启动时沿用现有原生读取与交集，不假称当前已经核实。

无量纲Jacobian条件数11.3883–11.4526。下端连杆在B系相对起点最大方向变化1.460°，上端在P系最大5.249°。这不是绝对球副摆角：安装轴、偏置和允许角未知，现场实际干涉范围仍待确认。

单频±1°候选对应10mm杆臂加速度RMS约1–2mm/s²，且与重力/偏置相关。初始3/3/4°单频联合条件杆臂σ约[10.6,7.3,16.9]mm；频率分离和二频后约[3.89,3.53,4.65]mm（假定50Hz独立样本、固定工程残差尺度0.004rad/s和0.08m/s²）。二频的收益主要是降低参数相关性，不是简单增加所有加速度RMS。

**规划σ仍达数毫米，不能保证第一次实测就得到可用杆臂。** 实际跟踪幅比/相位、原始噪声、几何误差和相关性可能进一步降低信息。按反馈重新计算实际Fisher并用留出段检验，若仍不可辨识则正式字段保持不可用，不扩大角度/速度来强行获得数值。

## 5. 已有真实M1的诊断回放

新程序已实际读取 `M1_regression_20261127_123150/`，没有改动源数据。最终诊断输出：

`results/dual_imu_6pus_state_estimation/extrinsic_calibration/historical_M1_diagnostic_20261127_final/`

实际逐轴插值/FK→0.15s结点连续曲线→50Hz有效IMU拟合/验证：

- 独立验证段gyro向量RMSE **0.0582rad/s**，accel **0.182m/s²**；训练段分别0.0922rad/s、0.185m/s²。
- 条件data-only rank=16/16、归一化条件数约4587；然而杆臂标准差约 **[23.1,22.3,61.3]mm**，重力/加计bias标准差也很大。
- 数值候选l≈[-9.54,1.98,17.39]mm、主机偏移≈−26.1ms均只留在候选JSON中，**不是已获得的实物安装外参或设备时钟标定**。
- 代数满秩但联合参数实用可辨识性差，不能用该结果开启完整ESKF加计传播，也不能把它当作本次新六自由度真机标定已完成。

当前真实 `T_P_IP`：**无已接受值**；真实 `T_B_IB`、双IMU相对变换及独立Base accel bias：**本轮尚无新实验结果**。设备采样时钟：**接口不可用**。既有E0 gyro bias仍是静止均值候选，没有被本次候选覆盖。

## 6. 采集与下一步

先完成本次STOP_UNCONFIRMED所要求的现场独立停止确认；本轮不自动重试。之后按用户后续指令，用 README 中唯一 `stage_a_native.py --hardware --spec .../spec.json` 新建目录运行100s轨迹，默认开启Parent/Child性能记录。两路IMU预计各20000条、六轴约5000组，原生启动/保持/退出额外数据另计；不是当前已经采到的数量。复用独立有界异步采集器，保留原始IMU、逐轴RX、六轴电流/力/温度/fault、参考/实际/FK、控制/perf日志。

控制fault时不重启或继续试验，不改100ms IMU保护/PID/UART，不自动HOME；原生final_hold异常也如实保留。控制/记录关闭后再运行离线calibrate.py，不将优化计算放进实时线程。

A结果需检验实际旋转激励、样条尺度敏感性、偏置/重力/杆臂相关性、留出运动段及实物合理性。B程序和只订阅入口已准备，**没有自动启动手持实验**。B前必须真实固定相对构型并关闭世界主动稳定，不能用Mode0代替机械固定；通过两端旋转和加速度差分再复合Base外参，保留A锚误差及跨实验温漂限制。
