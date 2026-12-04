# 原生启动／退出修复与第一阶段执行结果（2026-11-27）

## 实际结论

两处限定软件修复已实现，相关软件回归通过。**真实静态回归成功进入六轴Mode3、运行1302个原生PID周期、最终六轴Mode0锚定全部确认，但整体回归未通过：原生final_hold在20秒内未满足连续稳定判据。** 因此遵守本次“静态回归失败即停止”的要求，没有启动100秒组合运动、没有重试，没有生成虚构Platform外参。本轮仅一次真实启动，无HOME，无第二阶段手持实验。

- 真实会话：[static_real_fix_20261127_203304](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_real_fix_20261127_203304)。
- 原始记录目录：[CAL_A_6DOF_20261127_203306_171440](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_real_fix_20261127_203304/raw/CAL_A_6DOF_20261127_203306_171440)。
- 离线计算：[static_real_fix_analysis_20261127_203304_v2](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_real_fix_analysis_20261127_203304_v2)；summary.json、timing_metrics.csv、startup_timeline.csv、hold_criteria.csv、fk_continuous.npz、fk_time_sources.json、static_hold.png、realtime.png。
- 新结果不覆盖旧A_real_20261127_193432、E0、M1及已有标定结果。原STARTUP_FAILURE_DIAGNOSIS.md、RESULTS.md保留历史事实。

## 1. 两处软件修复

### 已武装scheduler的等待窗口

`mode3_process_child.JointPositionServoCore.cycle()`在没有首参考时，每个既有50Hz周期执行`_read_positions()`，继续摄入真实六轴完整状态，之后才返回等待包。`j14_process_uart.child_run()`在三进程握手等待中也执行同一只读轮询。不会重置`_last_poll_completion_ns`，不修改scheduler实现或1000ms阈值。正式入模的逐轴verifier仍读六轴新反馈，既有100ms IMU检查和200ms参考检查保留。

原先已做的CalibrationPlan轻量化继续保留：不在工厂执行完整Jacobian/大CSV。异步记录新增UART初始化、初始反馈、Child初始化完成、等待期首次轮询、Parent握手、轨迹工厂、首发／接收及各轴Mode3开始／ACK／读回确认。Child ready/servo_start原字段继续记录在child_ready.jsonl与parent_lifecycle.jsonl。所有时间均为同一主机monotonic；UART初始化是构造阶段范围，初始六轴反馈事件还包括原生initialize的状态检查，并非纯UART线上时间。

### 未触碰Mode0轴的有限只读复核

`force_lifecycle.finish_force_control()`增加默认空的`untouched_mode0_ids`；未知历史默认不适用。原生owner只根据本次已知Mode0快照及持续保留的逐轴写历史提供候选。`j7_six_axis_servo_transport`在Mode3切换和位置锚写请求**发出前**记录attempted轴，丢ACK也排除，后续重建handover报告不会清除历史。核心帧编码和重试策略不变。

首次0x29不一致保留`initial_anchor_mismatch`和`initial_anchor_confirmed=false`。仅从未尝试Mode3、未写锚、无该轴未决/失败锚写、当前Mode0且没有reanchor/端点修复的轴，可以用现有三次完整状态窗口重新确认。三次均要求目标精确等于原锚、位置≤2steps、总波动≤1step、Mode0、fault0、电流不超过既有上限且不超过1500mA。任何一次异常不通过；不增加锚写。符合条件的轴先完成只读窗口，失败才走原有一次Pause fallback，避免读回瞬态额外触发Pause。

ID1已进入Mode3的回退和所有有写入不确定性的轴保持原路径。PID、保护参数、协议/uart_bus/motor.py、机构配置均未修改。

## 2. 软件构建与回归

必要的本地ROS2构建：`colcon build --symlink-install --packages-up-to pus6_force_control --executor sequential`，7包成功，15.8秒；未安装全局依赖。首次旧测试运行揭示本副本未安装force_control/research_msgs，构建后解决。

完整相关调用：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m pytest -q \
  agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration/tests \
  bone_ws/src/pus6_force_control/test/test_mode3_three_process.py \
  bone_ws/src/pus6_motor_driver/test/test_force_lifecycle.py \
  bone_ws/src/pus6_motor_driver/test/test_stage3b1_2_force_handover.py \
  -k 'not recorded_position_frames_preserve_signedness' --tb=short
```

该次结果**77 passed, 1 deselected，38.37s**。排除的单项依赖本副本没有的历史`results/stage5_position_force_v2/20261104_175411_axes456_decoupled/register_reads.csv`，不是把失败保护测试隐藏成PASS。

随后增加原生owner部分入模集成用例，并检查静态预测元数据；最终`tests/test_startup_exit.py`为**16 passed，0.72s**。这16项包含原调用已覆盖的15项及新增1项，不与77相加冒充93个独立测试。覆盖：>1s等待且持续轮询后正常进入原生PID；正式周期后真实>1000ms仍触发scheduler；1000→1001→三次1000；后续目标/位置/波动/电流/fault/Mode异常拒绝；未知、已切换、已写锚、未决轴拒绝；ID1回退；丢ACK历史；原生partial-entry上下文；无额外0x32；静态零参考及2steps停止。

独立三进程静态Mock：`static_mock_fix_20261127_203235`，outcome=motion_complete，354周期，六轴入模/退出确认、记录完整，真实hardware_write_count=0。软件测试均使用Mock UART/Fake Clock，不打开真实串口。Mock不代表真机最终保持通过。

## 3. 静态真机启动与退出

执行命令（**本次已执行一次，不是自动重试命令**）：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration/stage_a_native.py \
  --hardware \
  --spec results/dual_imu_6pus_state_estimation/extrinsic_calibration/stage_A_two_tone_plan_20261127/spec.json \
  --static-hold-seconds 5 \
  --out results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_real_fix_20261127_203304
```

起始原始位置：[982,1006,998,1001,1007,983]。六个参考幅值均为0；所有phase保持捕获起始参考，不调用世界稳定或HOME。专用静态检查按原2steps保持容差观察偏移。实际ID4/6各出现1step范围变化，其他轴不变；未触发2steps静态检查。原始电流读回最大0mA、fault均0；这仅代表设备记录字段，不是独立测量的物理电流真值。

|事件|实测|
|---|---|
|UART构造初始化|0.949ms|
|原生初始反馈／检查范围|63.571ms|
|轻量轨迹工厂|14.016ms|
|Parent握手完成→首参考发布|15.679ms|
|首参考发布→Child接收|0.635ms|
|首参考接收时间|116974873333427ns|
|六轴入模完成，等待新参考|116975119872660ns|
|入模后首个正式参考/PID|116975140257782ns|

各轴Mode3写ACK、模式/保持力读回、逐轴验证均有startup_timing/serial原始证据。首次等待期实际执行了17.391ms六轴只读轮询，没有发生scheduler超时。

结束：原生终态`MODE0_ANCHORED_OBSERVED`，六轴最终位置锚[982,1006,998,1000,1007,983]，每轴三次Mode0/目标/实际位置/电流/fault观察均通过。**本次六轴都进入过Mode3，因此退出走普通回退，未使用“未触碰Mode0”例外；该特定瞬态复核仅有Mock验证。** `serial_closed=true`，本次创建的IMU、采集器、Child、Bridge均关闭；随后fuser和相关进程检查为空。没有再打开硬件。

## 4. 本次未通过的确切判据

原生`z_position_motion.hold_sample_settled()`要求位置误差≤2steps、速度≤0.00005m/s、FK高度误差≤0.0001m，且连续保持`settle_seconds+hold_seconds=4s`；Parent的final_hold超时20s。本次1001个final_hold样本：

- 位置失败0，FK高度失败0（最大高度误差4.909μm）。
- 速度失败411；ID4最大0.291312mm/s、ID6最大0.171594mm/s。
- 最长连续稳定**0.680711s**，未达到4s。
- 因此`RuntimeError: final_hold did not settle/hold within timeout`触发原生故障退出。

这是持续保持判据失败，**不是再次发生首参考scheduler超时、ID4锚定失败或STOP_UNCONFIRMED**。记录中仅1step位置波动却出现上述速度估计；不能仅凭此认定真实机械速度异常，也不能断言全是编码器噪声。实际微动、量化与既有速度估计/时间戳影响缺少独立速度真值分离，故未改PID、速度估计或判据，也未绕过final_hold。

## 5. 实际数据与实时性

|流|条数|采集回调收到频率Hz|
|---|---:|---:|
|base_imu|5748|200.164|
|platform_imu|5747|200.144|
|joint_feedback|1281|49.998|
|control_tracking|1302|49.133|

原生实际控制/反馈时间戳约50Hz；control_tracking回调接收频率受异步尾读和终止冲刷影响，不能当控制频率。joint_feedback记录UART序号21—1301连续，中间缺失0；起始0—20共21个周期没有进入ROS订阅文件，具体DDS发现/首发时序未分段证明。原生tracking保留0—1301全部1302周期，serial TX/RX还保留完整状态原帧，可追溯起始阶段；不能把“异步队列丢失0”说成端到端毫无缺帧。

六轴RX跨度P50=2.442ms，最大3.967ms。这是原生批写响应的主机接收/drain完成代理，多个轴可以共用一次drain时间；不是设备同步采样，也不是以前逐次0x30轮询的约15ms扫描。离线FK继续逐轴处理这些原始RX时间，不改原始JSONL。

单位均为ms；>20/>40/>100为严格大于的次数，IMU age行是年龄统计：

|指标|均值|P50|P95|P99|最大|>20|>40|>100|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|parent_publish_interval_ms|20.195|20.167|21.047|21.548|22.154|1000|0|0|
|parent_work_ms|2.181|1.971|3.547|4.151|6.631|0|0|0|
|child_start_interval_ms|20.000|20.000|20.137|20.257|20.410|650|0|0|
|child_callback_ms|8.876|8.257|11.305|11.930|12.558|0|0|0|
|feedback_rx_interval_ms|20.000|20.002|20.849|21.391|21.864|652|0|0|
|base_imu_age_ms|14.211|15.655|25.878|25.993|26.137|144|0|0|
|platform_imu_age_ms|14.180|14.930|21.577|25.556|25.649|407|0|0|

Parent参考实际均值约49.52Hz，Child约50Hz。无40/100ms长周期、无stale IMU，但大量参考间隔严格超过20ms，不能宣称硬实时完全通过。Parent/Child/Bridge异步记录dropped=0、error=null；采集器accepted=written、队列丢失0。低开销启动记录继续使用既有AsyncRecords。

真实0x32写请求帧**7830**，全部7830个写ACK错误码0：7812个0x27周期力目标、6个0x25入Mode3连续块、6个0x1A原生故障Pause、6个0x25回Mode0+当前锚连续块。这里按请求帧计数，连续块包含多个寄存器word，不能说只写7830个word。采集器summary中的motor_register_write_count=0仅指只读订阅进程，**不代表全系统0写**。

FK采用原名义几何和现有逐轴非因果离线对齐；保存fk_continuous.npz中的p/R及平滑v/a/omega/alpha，来源和每轴插值时间另存。静态波动、数值FK残差和导数不构成外参或绝对精度真值。

## 6. 第一阶段外参及第二阶段

**100秒轨迹未运行。T_P_IP、安装旋转、杆臂、联合bias/时差、参数协方差、Fisher与独立运动段验证均为NOT_ESTIMATED_STATIC_ONLY/null。** 不用静态量化波动强行拟合外参，不用旧M1候选冒充本次标定。原100秒两频spec、幅值、频率、几何及预测均保留，没有增大。

静态运行的`actual_start_prediction.json`来自当时通用模板，其中`all_six_axes_excited=true`和固定20000/5000条expected_counts是模板元数据错误，**不能作为本次六自由度执行证据**；run_request.json和实际全部零幅值参考是权威。已修正未来预测标签按spec幅值/时长计算，并加入测试；旧原始产物不回写。未来静态记录另标CAL_A_STATIC；本次旧CAL_A_6DOF目录名不改变真实静态性质。

下一步先围绕本次hold_criteria.csv和原速度估计链路定位1step反馈对应速度判据的影响，明确是否存在实际微动；由用户决定后续允许的最小处理，不擅改PID或放宽稳定条件。解决后才重新授权静态回归，正常完成后再执行既定100秒Stage A。不能在本轮失败后自动启动组合轨迹。

第二阶段程序stage_b_collect.py、stage_b.py和MODEL.md既有接口保留；必须在Stage A核验后，由操作者保持内部相对构型、关闭世界主动稳定并手持多轴转动，同时用六轴反馈检查构型稳定。该阶段本轮未启动，不把Mode0当机械锁。外参组合仍为T_B_IB=T_B_P T_P_IP inv(T_IB_IP)。

## 7. 复现离线分析与本次文件

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration/analyze_static_regression.py \
  results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_real_fix_20261127_203304 \
  --out /absolute/path/to/a/new/analysis_directory
```

新分析目录必须不存在。成功分析目录为上面的_v2；首次分析已保存数据和图，但打印NumPy数组时报序列化错误，修复后重跑到新目录成功，未覆盖首份输出或输入。

原生修改：mode3_process_child.py、mode3_process_runtime.py、force_lifecycle.py、j14_process_uart.py、j7_six_axis_servo_transport.py。阶段修改/新增：stage_a_native.py、trajectory.py（仅静态预测元数据）、tests/test_startup_exit.py、analyze_static_regression.py、README.md、本文、对应软件和真实结果。所有既有无关工作区修改/删除原样保留；没有修改原工程副本、PID/协议/几何/硬件保护配置、已有实验数据；未commit/push。
