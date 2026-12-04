# A_real_20261127_193432 启动失败定位

2026-11-27。仅离线读取本次真实日志与相关源码；本轮未连接硬件、启动ROS、打开串口、运行Mock/测试或执行修复。只新增本文，`hardware_write_count=0`（指本轮诊断；原失败实验有8个写请求帧）。

## 结论

**六轴通信均成功。启动失败和ID4锚定失败是先后发生的两件事：**

1. **启动直接原因：软件调度间隔超限。** ID1已成功进入Mode3，随后的六轴位置验证读取也全部返回；但摄入这些反馈时，scheduler检测距上次摄入间隔1147.5ms，超过现有1000ms保护，抛异常并中止剩余五轴进入Mode3。
2. **退出未确认直接原因：ID4两次目标寄存器读回不一致，且失败标志在后续观察中保持。** 第一次0x29=1000作为anchor，约6.377ms后0x29=1001；精确相等检查失败。随后三次完整状态均为目标1000、位置1000、Mode0、电流0、fault0，但代码仍要求先前的`anchor_confirmed=True`，所以最终维持`STOP_UNCONFIRMED`。

ID4不是最先阻止启动的轴，且从未被本次程序切入Mode3或写入位置锚点。没有证据判定ID4硬件损坏或串口未打开；但日志也不能解释设备为何短暂返回不同目标值，更不能据事后稳定样本追溯改写原终态为“已确认停止”。

## 1. 串口、通信和启动就绪的区别

六轴共用一个921600baud电机UART（唯一Child owner），不是六个独立Linux串口；另有两个IMU串口。打开成功只是第一层，以下真实数据证明电机总线已完成通信：

- `serial_bytes.jsonl`共352行：176个TX和176个RX，可逐对匹配ID、命令和寄存器；全部帧长度、校验和正确。请求为36个0x30、132个0x31、8个0x32。没有缺失响应或这些帧的校验错误。
- 各轴交易数ID1为36，其余各28；ID4请求—响应时间2.412–3.045ms，全局最大3.118ms。它没有表现为超时或掉线。
- 启动取得位置`[982,1006,998,1000,1007,983]`、六轴电流0/fault0、六轴Mode0、设备限位与保护寄存器。完整状态响应中的位置、目标、力、温度等实际返回，不能因ROS采集器没有joint_feedback文件而倒推UART通信失败。

证据：[原始TX/RX](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_real_20261127_193432/control/serial_bytes.jsonl:1)、[child_ready](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_real_20261127_193432/control/child_ready.jsonl:1)。串口创建及初始六轴反馈检查分别位于[j14_process_uart.py](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py:282)和[initialize()](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_motor_driver/pus6_motor_driver/j14_process_uart.py:463)。

**打开UART → 地址1–6通信成功 → 当前轴状态合法 → 全轴Mode3/保持力确认 → 收到入模后的新参考 → PID运行**是不同阶段。本次只完成到ID1入模后的验证，后续PID尚未创建，control_cycles=0。`PHASE: initial_hold`是Parent的`phase or 'initial_hold'`输出，不能替代Mode3确认；日志没有`MODE3_CONFIRMED`，`mode3_start_ns/reference_ready_ns`均为null。

## 2. 实际启动调用链和时间线

`stage_a_native.main → 原生run → ProcessClient/Child.initialize → 三进程握手/servo_start → CalibrationPlan构造 → Parent首参考 → Child.cycle/_enter → configure_force_mode(ID1) → axis_verifier/_read_positions → scheduler.ingest_cycle_feedback → 1s保护 → Pause/入模回退 → finish_force_control终态观察`。

以下均为同机monotonic ns，不是设备采样时间：

|事件|时间ns／证据|
|---|---|
|启动六轴状态再次读取完成，末轴接收时间|113462905299805，child_ready.rx_ns[-1]|
|Child ready|113463035559686，child_ready第1行|
|servo_start／Parent握手完成|113463067202117 / 113463072530244，parent_lifecycle第1行|
|Parent首参考发布／Child收到|113463994757864 / 113463995306913，parent_cycles第1行、fault_snapshot.reference|
|Child开始Mode3 handover|113464007348937，child_lifecycle的mode3_handover_begin|
|ID1 Mode3写成功响应／Mode3读回=3|113464028237948 / 113464031330699，serial第170/172行|
|进入ID1 verifier后，六轴0x30状态均返回|serial第175–186行；最后ID6响应113464052585389|
|保护后的Pause审计开始|113464052916799，stop_pause_audit.records[0].tx_start_ns；错误gap1147.5ms，非精确watchdog检查时刻|
|终态报告／串口关闭|113464678290118 / 113464679979483，child_lifecycle|

首参考比servo_start晚**927.556ms**，比Parent握手完成晚**922.228ms**；IPC发布至接收仅**0.549ms**。首参考IMU年龄约Base3.006ms、Platform2.801ms，不是原100ms IMU新鲜度故障。

直接抛错位置为[scheduler.ingest_cycle_feedback()](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_servo_feedback_scheduler.py:380)：先检查`now_ns-_last_poll_completion_ns > 1_000_000_000`，再接纳此次反馈。因此**当前新读取的六轴响应正常，也不能抵消已经发生的软件服务间隔超限**。调用者是[Child._enter()/verify](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py:121)，并非第4轴回调异常。

源码支持的促成路径：原生[run()](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_runtime.py:31)先完成ProcessClient握手，再构造plan；当时新适配器在构造中执行完整100s预测、Jacobian及CSV保存。此次motion_parent_configuration.plan.prediction仍保存完整预测结构；当前[stage_a_native.py](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration/stage_a_native.py:21)已是上轮移走该工作的版本，不能将当前代码误当失败时的版本。Child等待首参考时`cmd is None`仅返回包，不持续调用_read_positions；初始scheduler已在六轴读回后武装，初始化后续读设置和握手也消耗这段时间。

文件mtime旁证也落在该窗口内：actual_start_prediction.json为19:34:35.601，actual_start_reference.csv为35.889，motion_parent_configuration.json为35.903；它们是文件写入完成时间的线索，不是函数CPU计时。

**证据边界：**历史没有plan内各函数CPU/IO/调度分段耗时，也未完整持久化此次watchdog的精确`check_ns/last_poll_completion_ns`二元组；不能把922ms全部标成CPU计算或写盘耗时。确定的是软件启动等待窗口和已有1s调度判据失配，不是串口打不开。既有报告关于长构造的归因应按此边界理解。

## 3. 六轴分别走到了哪里

|轴|启动/入模阶段|终态anchor首次/复核0x29|后续3次完整状态：位置/目标|终态确认|
|---|---|---|---|---|
|1|初始Mode0；Mode3写及mode=3/保持力读回成功；verifier处全局scheduler报错；随后回退Mode0锚定982|982 / 982|982 / 982，三次一致|true|
|2|初始Mode0；未执行Mode3切换；收到Pause，保留原Mode0目标|1006 / 1006|1006 / 1006，三次一致|true|
|3|同轴2|998 / 998|998 / 998，三次一致|true|
|4|初始Mode0；未执行Mode3切换，也未写锚；收到Pause|**1000 / 1001**|**1000 / 1000，三次一致**|**false**|
|5|同轴2|1007 / 1007|1007 / 1007，三次一致|true|
|6|同轴2|983 / 983|983 / 983，三次一致|true|

所以“全轴最终Mode0”既包含从始至终未切换的轴2–6，也包含轴1从Mode3回退；初始Mode0在任何写操作前已逐轴直接读回，不只是Pause后的最终状态。唯一失败的ID4不是机械控制误差超限，而是退出目标读回的前后不一致。

## 4. ID4的具体判据及瞬态

源码[force_lifecycle.finish_force_control()](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_motor_driver/pus6_motor_driver/force_lifecycle.py:72)：Mode0且未要求reanchor时，读取**既有0x29目标**作为anchor，不写当前位置。本次记录如下：

|serial行／RX ns|读回／作用|
|---|---|
|8 / 113462836376018|启动0x30已为目标1001、实际1000；1step差异在Mode3/Pause前就存在|
|252 / 113464156910279|终态初次mode=0|
|254 / 113464160092448|0x2A实际位置=1000|
|256 / 113464163110500|0x29=1000，被赋予anchor_steps|
|258 / 113464166169954|再次mode=0|
|260 / 113464169487669|再次0x29=1001，相隔6.377169ms|
|318 / 113464462504042|0x30：实际1000、目标1000、电流0、fault0|
|322 / 113464489605043|同上|
|326 / 113464516525753|实际/目标仍1000、电流0、fault0；其后mode读回也均0|

第99–100行的精确判据：`anchor_confirmed=(final_mode==0 and target_position_steps==anchor_steps)`，本次为`0==0 and 1001==1000`，因此false。**它没有1step或2step目标容差。**2step是后续观察时“实际位置到anchor”的容差，与“目标寄存器是否精确等于anchor”是不同判据。

第132–138行又要求：此前anchor_confirmed为true、三次位置范围≤1step、各次位置合法、Mode0、目标精确等于anchor、实际距anchor≤2step、电流≤本次1500mA、无fault。ID4后三次样本的这些物理量条件均满足，**但最前面的旧anchor_confirmed=false仍然阻止成功**。观察阶段不会重新计算该标志，报告中的target_position_steps也仍保留早先1001，不能把它误当最后一次状态目标。

第141–146行`all(observation_confirmed)`因此为false，输出STOP_UNCONFIRMED。它表示**规定的全轴退出确认链没有全部通过**，不等于已证明电机仍在运动，也不等于串口失败。原生[Child.close()](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py:294)据此令all_mode0_exit_confirmed=false，Parent最终把outcome置为exit_unconfirmed。

ID4响应均在约3ms内，帧ID/命令/地址/校验正确，无异常应答。协议没有可用的设备采样时刻/事务TID，无法区分设备内部目标更新、0x29与0x30读取语义/缓存差异、Pause后的瞬态或其它设备侧时序。不能凭1step数值变化就判定机械移动、接线故障或某种确定的固件bug。主机也没有在此期间给ID4发送0x25/0x29目标写。

## 5. 8个写请求到底做了什么

均为0x32写命令，每个都有匹配的完整状态响应，fault字节0、无超时。serial行号为TX/RX：

|顺序|轴／写起址|数据word|TX ns|日志行|含义|
|---|---|---|---:|---|---|
|1|ID1 / 0x25|[3,0,65365]|113464025119523|169/170|Mode3、速度0、保持力−171g|
|2|ID1 / 0x1A|[1]|113464053041802|187/188|原生scheduler停止回调Pause|
|3|ID2 / 0x1A|[1]|113464056040597|189/190|同上|
|4|ID3 / 0x1A|[1]|113464059220029|191/192|同上|
|5|ID4 / 0x1A|[1]|113464062487351|193/194|同上，成功响应|
|6|ID5 / 0x1A|[1]|113464065647979|195/196|同上|
|7|ID6 / 0x1A|[1]|113464068655649|197/198|同上|
|8|ID1 / 0x25|[0,0,65365,0,982]|113464078809528|203/204|同一帧Mode0及位置982回退锚定|

**计数修正：**hardware_write_count=8是8个写请求帧，不是8个单独寄存器word。两个0x25起址的连续写分别含3/5个word，合计14个word；因此不能说“完全没写0x27/0x29”：第1帧含0x27保持力，第8帧还含0x29位置锚。准确说法是：**没有正常PID阶段的独立0x27/0x29周期写流**。

六轴Pause来自scheduler的`writer.stop → _transport_pause`回调，[stop_pause_audit](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_real_20261127_193432/control/stop_pause_audit.jsonl:1)记录success=true、callback_count=1。后续force_shutdown中的pause_requested=false只表示该层未再请求Pause，不代表全程没发过Pause；入模失败分支关闭再次Pause fallback，避免重复操作。`recovered_mode0`只说明configure_force_mode回退/模式盘点完成，也不等于更强的末端锚定观察通过。

## 6. 分类、最小方案和下次动作

|分类|有证据的判断|
|---|---|
|Root cause：启动中止|首轮入模验证摄入触发现有1s scheduler gap保护；不是ID4先失败|
|Root cause：STOP_UNCONFIRMED|ID4两次目标读回1000/1001不等，anchor_confirmed失败并锁存在最终观察判据中|
|Contributor|已武装scheduler窗口内的Parent长plan构造/CSV、初始化后续读配置及等待首参考；主机非原子分次目标读取遇到瞬态|
|Symptom|全局Mode0但ID4终态false；ROS无正常六轴反馈日志、PID未创建、0控制周期|
|Unknown|ID4目标值瞬态的设备侧原因；各CPU/IO/调度耗时分量；寄存器实际采样时刻及物理停止的独立真值|

**最小软件建议，仅建议，本轮未执行：**

1. 启动：保留上轮已存在的`CalibrationPlan.__init__`轻量化修复；完整预测和大CSV不进入握手窗口。保持1000ms scheduler与100ms IMU保护。该修复不改PID/UART，惠及全六轴启动；已有Mock只证明软件路径，不能保证下次硬件成功。增加/复用Fake时钟测试：长工厂须触发原保护，轻量工厂应及时首发，不靠重置旧时间戳制造通过。
2. 退出：在`force_lifecycle.finish_force_control()`中，为**确实未切换/未写锚且无未决写的Mode0轴**保留“初次目标复核不一致”的诊断，同时可设计有限的只读一致性确认：仅当随后三次新完整状态与Mode0读回均满足原有精确目标、位置稳定、电流/fault条件时，重新形成该轴的终态确认。不得全局将目标相等放宽为±1step，也不得补写1000、重试未确认写或把Mode3/丢ACK轴纳入此例外。其余已确认的五轴逻辑保持，ID1真实回退路径保持。
3. 退出修复的软件验证：Fake响应复现ID4的1000→1001→三次1000；验证无新增0x32且完整稳定窗口才可重新确认。任何一次后续目标不匹配、位置漂移/电流/fault异常、模式非0、未决写都应维持STOP_UNCONFIRMED。未确认设备0x29/0x30语义前，不仅凭本例把保护改为无条件通过。

**下次真机前：**先取得本次终态要求的现场独立停止确认；核对上述已有启动修复及目标测试。若另行授权只读现场检查，由唯一UART owner连续读取ID4的0x25/0x2A/0x29和0x30，逐次保留TX/RX与时间，查明静止/暂停后是否仍出现“单寄存器目标与完整状态目标不同”。出现超时、CRC/错误码或位置漂移再查供电、线束、设备状态；当前无证据要求更换ID4或重装串口驱动。禁止为消除报告而自动写锚、HOME或重试本次启动。

本轮不执行上述检查/修复；不修改源码、配置、原始数据或既有报告，不commit/push。
