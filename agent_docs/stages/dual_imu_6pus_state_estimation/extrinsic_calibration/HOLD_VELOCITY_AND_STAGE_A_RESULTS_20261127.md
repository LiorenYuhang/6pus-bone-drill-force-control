# final_hold量化感知修复与第一阶段执行结果（2026-11-27）

## 结论及本次停止位置

**已完成真实日志定位、独立保持速度判据、软件测试/原生三进程Mock及一次真机静态回归。静态回归在final_hold约1.015s时触发原有六轴反馈完整性保护，故未完成4s保持，未执行100s组合运动，未辨识Platform安装外参。** 没有自动重试，也没有手持实验。

新判据没有改变PID或硬件保护。旧静态回放的final_hold拒绝411→0，但新真机只能支持约1s连续保持记录，**不能宣称真机静态回归PASS或第一阶段完成**。新故障的直接证据是ID5/6完整状态在原有4ms反馈drain窗口之后才被读出/解析，详见下文。

- 真实会话：[static_quantized_20261127_215956](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_quantized_20261127_215956)。
- 实际数据与FK/连续导数/性能：[分析目录](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_quantized_analysis_20261127_v2)。
- 原静态和M1回放、合成时延、JUnit：[软件验证](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/hold_velocity_replay_20261127_v1)。
- 新静态回放、失败帧时间线、明确null标定字段：[执行汇总](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/hold_velocity_new_static_20261127_v1/execution_summary.json)。
- 原 `FIX_AND_STAGE_A_RESULTS_20261127.md` 与此前所有真实数据保留不变。

## 1. 原final_hold失败的真正原因

`raw_steps_to_slider_m()`采用`q=home_stroke+(raw-home_steps)*25e-6 m`，无比例错误，也没有再次添加25mm。常数零位不影响速度。原PID不是简单相邻差分：

1. 使用`pid_input_rx_ns[i]`与`pid.joint_measured_m[i]`，即本周期PID输入的上一组实际反馈；不能误用本行输出后的actual_positions/feedback_rx来复现它。
2. 逐轴保留约80ms历史（不足窗口时仍保留至少2个样本），对3个以上样本拟合`v_OLS=Σ(t-t̄)(q-q̄)/Σ(t-t̄)²`。
3. `joint_continuous_velocity=true`时，即使波动小于原`joint_velocity_noise_span_m=37.5μm`也继续拟合；该模式有意保留动态灵敏度。
4. 以逐轴实际RX间隔更新`α=1-exp(-Δt/0.04s)`，`v←v+α(v_OLS-v)`。重复且不变的源样本不推进滤波；逆序/重复时间戳却变值等情况仍拒绝。

来源：[joint_position_force_pid.py](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/joint_position_force_pid.py:92)。25μm/20ms=1.25mm/s只是单步一阶差分量级；原80ms拟合/40ms滤波把它降到较小脉冲，仍可超过50μm/s静止阈值。真实ID4/6的一步来回记录产生最大0.291/0.172mm/s估计，持续打断原4s保持。因此确认的是**编码器可分辨尺度、短窗连续速度估计和低速完成判据不匹配**，不是位置换算错误。亚刻度真实微动与量化/读数抖动无法凭这些日志完全区分。

`hold_sample_settled()`要求位置≤2steps、速度≤0.00005m/s、FK高度误差≤0.0001m；现有连续保持1+3=4s、超时20s不变。该函数在Z实验和Bridge实验完成判断使用；当前Child的PID、主动制动、位置/电流/fault、参考/IMU新鲜度、UART与scheduler保护不由Bridge的settled布尔值替代。本次只对Stage A实验显式启用新完成估计，通用函数与其他默认入口保持原样。

## 2. 最小修复与适用边界

新增`quantized_hold_velocity.QuantizedHoldVelocity`，放在Feedback Bridge原异步FK/记录线程中；每条原始反馈独立处理逐轴RX，不改变PID速度或六轴通信。

把整数编码q看作测量区间`[q-0.5,q+0.5]`steps。对因果尾随1s窗口，寻找全部与量化区间一致的常速度模型`x(t)=b+v t`。消去截距得到每对样本j>i：

```
(q[j]-q[i]-1)/(t[j]-t[i]) ≤ v_steps/s ≤ (q[j]-q[i]+1)/(t[j]-t[i])
v_lower = max(all lower bounds) * meters_per_step
v_upper = min(all upper bounds) * meters_per_step
speed_bound = max(abs(v_lower), abs(v_upper))
```

六轴区间都非空、有完整1s支持、新鲜且单调的源时间后，才将此**模型下的速度幅值上界**交给原50μm/s完成条件。固定编码仍保留约±25μm/s区间，而非把速度强行清零。一个编码元/1s=25μm/s，小于原阈值，1s窗口因而有分辨该完成条件的尺度依据。整段不相容、持续运动使速度界超限、缺失>100ms、源年龄>200ms、时间逆序/变值重复/未来样本均不能累计保持。

这不是新的硬件安全速度上限，也不是准确动态速度输出；它只回答“该窗口是否与足够低的常速度一致”。单刻度不可逆跳变或刻度内高频微动不一定可区分，保留原位置/FK条件和原生退出观察，不把模型相容说成物理严格静止。大于量化尺度的非恒速运动令区间不相容，保持计时归零，不平滑成静止。

日志新增`experiment_hold_velocity`（逐轴源时刻、上下界、OLS、跨度、净位移、有效性/原因）、`original_pid_hold_settled`、`experiment_hold_settled`。`pid.joint_velocity_m_s`及所有原字段原样保留。Stage A通过`experiment_hold_velocity=encoder_cell_velocity_interval_v1`显式启用；其他入口默认继续原判据。

本轮原生只改[mode3_process_bridge.py](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_bridge.py:27)，新增[quantized_hold_velocity.py](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/quantized_hold_velocity.py:1)；Stage A适配器仅设置此完成模式。`joint_position_force_pid.py`、`z_position_motion.py`、UART/协议/硬件保护/几何均无本轮改动。

## 3. 真实回放、合成测试及软件执行

独立按上述原公式回放原始量测/RX历史，不用记录的速度作为计算输入；初始reset完整历史未记录，以首输入初始化，1s之后的80ms窗口完全可重建。

|数据|完整样本|原PID速度重建最大误差（1s后）|UART逐轴位置核对|原/新final_hold拒绝|原/新最长final_hold|
|---|---:|---:|---|---|---|
|旧静态203304|1302|0m/s|7812/7812一致|411/0|0.681/20.000s|
|M1回归123150|10549|6.46e-14m/s|63294/63294一致|982/999|0.0427/0s|

原始OLS及滤波α复现误差均0；旧静态逐轴正间隔9.957—22.047ms，M1为10.421—57.823ms，均为主机RX代理，不是假定每轴绝对同时20ms采样。未发现需要修改时间戳才能复现这些速度。M1有9894个窗口实际跨度≥3steps，**新判据接受0个**；其最终未稳定的数据仍不能通过，未用时间平移或参数调节制造通过。该统计是编码器内部运动一致性，非外部速度真值。

合成测试覆盖：固定编码、1step往返、±80μm/s慢速、±2mm/s运动、0.5Hz动态、突然4steps、单step不可分辨例、40μm/s真速度被量化区间包含、缺帧/逆序/重复/未来/过期时间。已知运动从静止开始：80μm/s首次检测延迟0.48s、200μm/s为0.20s、4steps突变当个样本即拒绝；初次允许保持须先收集1s。延迟及亚刻度盲区明确保留，未冒充立即识别任意微动。

**30项相关测试全部通过，17.51s**，包括原生三进程Mock、完成估计器、原保护/故障退出等现有相关回归。新Mock通过六轴入模、PID、final_hold和六轴Mode0确认；硬件写入0。JUnit在`hold_velocity_replay_20261127_v1/software_tests.xml`。单包`colcon build --symlink-install --packages-select pus6_force_control --executor sequential`成功，1.74s，无依赖安装。

估计器离线单次执行P50=0.431ms、P95=0.617ms、P99=1.312ms（1059次），这是软件计算耗时，不是实机Bridge实时性或CPU根因证明。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
D="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m pytest -q \
  "$D/tests/test_hold_velocity.py" \
  bone_ws/src/pus6_force_control/test/test_mode3_three_process.py
# 新分析目录必须不存在；只读输入，无串口。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/replay_hold_velocity.py" \
  results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_real_fix_20261127_203304 \
  results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150 \
  --out /absolute/path/to/new/replay_output
```

## 4. 本次唯一静态真机尝试

用户明确确认基座固定、运动区域/线缆和急停条件满足。软件测试通过、三个串口空闲/无其他控制owner后，执行：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/stage_a_native.py" \
 --hardware \
 --spec results/dual_imu_6pus_state_estimation/extrinsic_calibration/stage_A_two_tone_plan_20261127/spec.json \
 --static-hold-seconds 5 \
 --out results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_quantized_20261127_215956
```

从[982,1006,998,1000,1007,983]开始，所有phase参考幅值0，无HOME。六轴Mode3成功。原生计数354次已发送批次，其中353次完整反馈/记录，另1次在反馈摄入阶段失败；不能把354全说成完整PID反馈周期。

final_hold已有51帧、1.004152s：位置/FK高度/原速度/新速度均无拒绝，新速度界最大约25.49μm/s；尚未取得4s保持。原始PID在这短段也满足速度条件，故本次不能声称已在真机重现并消除旧411帧量化误判。

### 新停止原因：ID5/6状态分包在drain窗口后补齐

故障`RuntimeError: incomplete six-axis status response`，pending为`feedback_ingest`，序号353，Parent的final_hold elapsed=1.015409s。源码[Child._ingest](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_force_control/pus6_force_control/mode3_process_child.py:102)要求完整ID1—6及时间集合；[send_force_cycle](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/src/pus6_motor_driver/pus6_motor_driver/j7_six_axis_servo_transport.py:939)按原`rx_drain_budget_s=.004`退出有限drain。没有调整该预算或重试写。

|证据|主机monotonic ns|
|---|---:|
|失败批次ID1/6的0x27 TX|122194902885571 / 122194907254643|
|首个RX块：完整ID1—4及ID5前16字节（共96字节）|122194907598161|
|ID1—4完整帧已解析|122194907653144—122194907682625|
|Child记录完整性故障|122194912610318|
|清理阶段读出ID5余4字节+ID6全帧（24字节）|122194913934088|
|ID5/6完整帧解析|122194914012355 / 122194914021079|
|原生首次Pause TX|122194914192587|

原始`serial_bytes.jsonl`第3400—3408行及`rx_frames.jsonl`第2401—2406行直接支持此顺序。ID5/6完整帧在故障之后约1.402/1.411ms才出现在解析记录。它们后来校验/状态均正常，**不是永久没有应答或电机fault**；但也不能倒推故障时已具备完整反馈。没有设备采样/USB到达时刻或该帧详细调度证据，不能断定是设备发送、USB聚包、主机调度或读循环的哪一项造成延后；不能仅因新增了估计器便认定它是根因。未修改UART或为完成实验放宽完整性保护。

原生故障退出已发送一次六轴Pause并切回Mode0；各轴三次终态观察和锚点均确认，`MODE0_ANCHORED_OBSERVED`、serial_closed=true。没有第二次硬件启动，后续进程/端口检查为空。

## 5. 数据和实时性

|流|条数|采集回调Hz|
|---|---:|---:|
|base_imu|2007|200.388|
|platform_imu|2006|200.355|
|joint_feedback|353|50.090|
|control_tracking|353|46.564|

六轴ROS序号0—352连续；失败周期353不伪装成有效数据。353条tracking与原始UART保留逐轴RX、实际位置、原PID/参考、force/current/temp/fault、全部IMU原字段和性能。`fk_continuous.npz`与`fk_time_sources.json`来自实际逐轴数据、名义几何的非因果离线重建，不以期望轨迹拟合运动，不当成外部真值。

|指标（ms）|P50|P95|P99|最大|>20|>40|>100|
|---|---:|---:|---:|---:|---:|---:|---:|
|parent_publish_interval_ms|20.295|25.164|28.284|31.862|226|0|0|
|parent_work_ms|3.481|9.809|14.456|17.743|0|0|0|
|child_start_interval_ms|19.999|20.395|21.244|23.356|175|0|0|
|child_callback_ms|10.190|15.016|17.141|20.442|1|0|0|
|feedback_rx_interval_ms|20.138|23.709|25.689|29.854|181|0|0|
|base_imu_age_ms|17.964|28.333|30.509|38.727|103|0|0|
|platform_imu_age_ms|15.280|25.438|31.454|35.747|115|0|0|

控制目标仍50Hz；已完成Child起点间隔均值20.002ms，回调有1次>20ms；不能称硬实时全PASS。无scheduler/stale IMU故障，但完整性故障真实存在。性能统计不包含没有产出完整perf row的失败批次。Parent在Child退出期间仍有日志，因此与353条Child数量不同。

异步记录/采集器队列丢失0、error=null。真实0x32写请求**2142帧**：2124个0x27（354×6）、6个入模0x25块、6个Pause、6个退Mode0+当前位置锚0x25块。最终2142个ACK错误码均0，**其中失败批次ID5/6是迟到确认，不能称全部按时成功**。连续块涉及多个寄存器word，此数不是word数。订阅采集器自身0写与整机2142帧明确区分。

## 6. 100s轨迹与外参状态

静态未通过，按任务边界没有执行100s或追加单轴实验。仅离线用最后确认的Mode0锚[982,1006,998,1000,1007,983]与本次设备限位重新计算原100s双频轨迹，保存在`stage_A_after_static_quantized_prediction_20261127/`。原spec、幅值和频率不变；六轴行程通过，最大轴速度5.450mm/s、加速度18.323mm/s²，无量纲Jacobian条件数11.388—11.453。该位置来源于本次终态，不能当未来重新启动时的实时位置；绝对球副安装轴/摆角缺失的既有局限仍在，不虚构机械测量。

`T_P_IP`、安装旋转、杆臂、联合bias/时间偏差、参数协方差、Fisher和独立运动段验证全部标为**NOT_IDENTIFIED_NO_STAGE_A_MOTION/null**。没有用这次短静态数据或旧候选强行产出外参。既有stage_a/calibrate数学和train/validation分离保留未改，等真实组合运动可用后再运行。

直接的下一步是围绕上述ID5/6分包、4ms窗口与主机读取时刻做窄范围通信时序定位；本轮不修改该路径、不放宽预算、不自动重启。静态完整退出与4s保持实际通过后，才可再次执行已备100s轨迹。

## 7. 第二阶段未来操作（本轮不启动）

必须先有核验过的Stage A结果，保持基座—平台相对构型，关闭世界主动稳定，由操作者平缓进行至少两个非共线方向、尽量三轴的整体转动。Mode0不是机械锁。此入口仅订阅已有双IMU/六轴publisher，不启动驱动、不打开UART、不切模式；六轴反馈用于事后确认内部构型稳定。

```bash
# 未来人工启动；当前Stage A未完成，不在本轮执行。
source /opt/ros/jazzy/setup.bash
source /home/lyapunov/6pus_bone_drill_force_control_state_estimation/bone_ws/install/setup.bash
D=/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration
R=/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration
python3 "$D/stage_b_collect.py" --ros-args \
 -p experiment:=CAL_B_rigid_pair -p data_source:=hardware \
 -p duration_s:=60.0 -p output_root:="$R/B_raw"
# 有真实且已核验A结果后，使用README中的calibrate.py --stage B --anchor入口。
```

第二阶段绝不自动让平台主动抵消手持动作，也不靠采集器“保持”机械构型。原有`T_B_IB=T_B_P T_P_IP inv(T_IB_IP)`接口保留。

## 本轮文件

新增：quantized_hold_velocity.py、tests/test_hold_velocity.py、replay_hold_velocity.py、本文；修改：mode3_process_bridge.py、stage_a_native.py（显式完成模式）、analyze_static_regression.py（实际故障标题/尝试与完成计数）、阶段README。新增数据均在上述独立results目录。PID/UART/几何/保护未改，所有旧数据和无关工作区改动保留；无commit/push。
