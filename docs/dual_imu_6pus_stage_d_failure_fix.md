# Stage D 首轮自主运动：时间线与最小修复（2026-11-28）

已修复外层参考接入和参考制动的确定性软件问题；未重新运行硬件。本轮 `hardware_write_count=0`，没有打开电机或IMU串口，没有修改原生PID、UART、保护阈值、外参或历史数据。

## 真实日志结论

问题并非“8秒之前完全静止，之后突然收到错误UART命令”。首次明显编码器变化发生在原姿态控制段；8秒处另有可准确复现的控制器切换不连续。日志可以分辨这两件事，不能据此断言此前共同IMU运动的物理来源。

原运行目录为 `results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_01`。表中时间统一为 tracking 的主机 monotonic 时间，t=0 为第一条 stabilize 反馈；轴号沿用ID1..6。IMU时间是订阅接收时间，电机逐轴RX是主机接收时间，不冒充设备采样时刻。

|事件|monotonic_ns|t / s|UART周期 / command_seq|证据|
|---|---:|---:|---|---|
|目标距启动位置首次超过1 step|185093775946692|4.042642|253 / 263|最大1.00396 steps，仍为 legacy_attitude|
|Base原始gyro模长首次超过0.02 rad/s|185094017382967|4.284078|IMU sequence 1231|[0.000234,-0.001945,0.024126] rad/s|
|Platform原始gyro也超过该值|185094018784440|4.285479|IMU sequence 1232|[0.003382,-0.006208,0.023674] rad/s|
|目标距启动位置超过2 steps|185094153373551|4.420068|272 / 282|2.27559 steps，编码器仍在启动值|
|下发参考偏离原始IK请求超过1 step|185094195969683|4.462665|274 / 284|最大1.75935 steps，制动不足开始明显影响参考|
|首次记录非零电流|185094293233417|4.559928|279 / 289|ID1=15、ID4=12 mA|
|编码器距启动值首次超过1 step|185094355864365|4.622559|282 / 292|ID4从999至1001，其余轴此帧仍为启动值|
|首次切换 six_dof|185097733090703|7.999786|451 / 460|Parent记录 phase_elapsed_s=8.010872826|

0.02 rad/s、1/2 steps只是便于定位的分析标记，不是新增保护阈值。第一条小参考变化早于gyro分析阈值；不能把阈值穿越当成物理运动的精确起点。

### 切换首帧：上游参考已跳变，IK与电机执行并未凭空造数

第451周期相对第450周期的原始IK请求差为：

`[-7.2042,-68.8105,-69.1212,20.1665,-4.8288,-39.8382] steps`。

实际下发参考差为：

`[0.0961,3.0137,-1.8077,-0.0956,-3.0137,0.8553] steps`。

因此69.12 steps是上游请求跳变，**不是单周期实际下发跳变**。当时Base有限频带估计为 p=[-1.4425,-0.2839,0.6884] mm、v=[-13.5287,-4.6438,0.2022] mm/s。旧代码直接把启用前已经积累的滤波历史接入XYZ控制，且世界目标仍用启动时相对FK位置，没有在当前实际位姿上衔接。与此同时，姿态从持续运行的 PositionLadrcAttitude 切换为另一套以geometry_gyro状态为输入的TaskPD；这不是原姿态环的连续延伸。

更直接的任务空间证据：原始XYZ请求首帧变化 **[-6.9882,-1.7022,-0.9832] mm**，RPY请求变化[-0.4022,0.4012,0.5249]°。其中X前馈为-5.9877 mm，位置P项-1.5701 mm，速度D项+0.5118 mm。单独替换XYZ、保持上一帧姿态做IK时，最大变化80.01 steps；单独替换姿态、保持XYZ时，最大变化11.68 steps（非线性结果不能直接相加）。因此本帧主要是**未经衔接的平移前馈/目标切换**，不能把69 steps跳变全归于姿态PD或静态速度零偏。Base已记录的约3°转角作用在约132 mm高度上，也会形成毫米级平移前馈；启用时直接补偿全部历史转角不满足无扰切换。详见 [首帧分解](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/switch_decomposition.json)。

按日志中的Base参考、相对状态和固定Kp=0.25、Kd=0.025 s逐帧重算 `TaskPD.reference()` 再做同一IK，和记录的原始IK请求最大差为 **0 m**（本次浮点重算）。第一个确定的切换错误在外层参考生成/初始化，不在UART解析、轴编号或软件零位。

### 为何随后仍大幅摆动

旧 ReferenceGovernor 只限制速度和逐周期速度差，未根据距目标的距离提前制动。目标反向或逼近时，会越过目标再折返，并让六轴具有不同相位。9..10秒原始请求的逐轴峰峰值约为[15.79,45.81,38.17,21.21,14.21,19.60] steps，而下发参考为[23.68,131.31,118.17,82.38,17.12,74.20] steps。它是有直接证据的振荡放大因素；单次日志不能分离其与姿态环替换、机械反作用和传感器误差各自的闭环贡献。

恒定零偏/重力投影残差能产生有限频带初始漂移；初期基本静态时也已有约毫米级估计。但4.28秒两颗IMU同时出现gyro变化，不能将整段异常都归为恒定静态偏置。其物理来源（机构反作用、基座运动、振动或其他因素）没有独立测量支持，保留为未知。后期Base角运动很小而Platform仍振荡，也不能用“外界持续大扰动”解释全部响应。

原实验最终 **fault**，1116个PID周期，原因是IK请求超出既有200..1800-step工作范围；不是正常完成25秒。原报告确认六轴Mode0退出、锚定确认和串口关闭，原实验实际写入6714次。该历史写入数与本轮离线写入0次分开。

## 修复内容

1. `stage_d/run_real.py`：姿态环在两个阶段使用同一对象连续更新，保留原参数和LESO状态；Stage C TaskPD姿态仅存shadow。XYZ仍使用原前馈/PD，未降低增益或关闭补偿。
2. `stage_d/live_core.py`：同一有限频带滤波器额外公开实际输入、内部状态和累计积分时间，不改变原始输出。
3. 新增 `stage_d/control_adapter.py`：XYZ启用时捕获当前实际位置形成局部世界目标；以相同初态、初始保持阶段实测DC输入的参考滤波解去除历史。令 x=[bias,z1,p]，原模型为 x_dot=A x+B a，则 delta_x=x-x_ref 满足 delta_x_dot=A delta_x+B(a-a_rest)、delta_x(0)=0。后续动态输入完整保留；不是反复置零、ZUPT或重新标定。原始估计在`base_raw`中继续记录。两端初态相同，但a变化时输出自然非零。
4. XYZ接入偏移用1秒五次函数衰减，首帧与上一条下发位置衔接；姿态和六轴参考速度状态不重置。总轨迹仍受原速度/加速度和行程限制。该平滑偏移不保证任意突变传感器输入的高阶连续性。
5. 制动参考速度按 e=v·dt+v²/(2a_max) 解算，再保留原速度/加速度约束。目标突然跳入已有制动距离时仍可能有不可避免的超调；不会通过重置速度、强制瞬移或扩大行程消除它。

## 实际软件验证

测试结果：**19 passed**。8项原适配测试及11项新增测试，覆盖静态、缺失/部分四元数、安装旋转、历史状态/恒定偏置、后续三轴动态信号、时钟回退、模式衔接、非零参考速度、IPC容量、行程/速度/加速度约束和静态噪声非零响应。

|软件实验|修复前|修复后|解释|
|---|---:|---:|---|
|从静止给1 mm关节参考阶跃，50 Hz|超调31.7408 steps（0.79352 mm）|超调0 steps|同一速度/加速度限制；旧算法最终也会收敛，不是恒目标永久振荡|
|恒定静态输入+非零启用前滤波历史|原始p/v仍有历史瞬态|增量p最大3.75e-14 m、v最大5.35e-14 m/s|数值模型误差，不是实物精度|
|启用后真实变化的合成三轴加速度|—|与原滤波器对(a-a_rest)响应一致，三轴位移峰峰值均>5 mm|未关闭XYZ，也未硬编码零输出|
|原生Parent/Child/Bridge Mock|—|motion_complete，265周期，50条姿态段及147条XYZ段参考，Mode0/关闭确认，硬件写入0|FakeBus不模拟真实机构，不能证明真机稳定|

同一组1048条真实原始IK请求还进行了新旧参考生成器的开环对照。逐轴参考跟随RMS由[40.22,60.44,78.46,113.68,87.87,57.72]降至[39.42,53.27,67.83,106.45,86.62,44.63] steps，均保持v≤6.283 mm/s、a≤19.928 mm/s²。记录中有8处command_seq不连续；该实验使用记录的发布间隔，不能复原缺失参考，也**不是修复后真实闭环结果**。不能把旧反馈当成新控制器产生的反馈来宣称稳定性通过。

## 数据、图表与复现

- [300周期原始tracking窗口](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/cycles_100_before_200_after.jsonl)：切换前100、切换后200周期。
- [同轴时间线CSV](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/switch_window.csv)：扰动、观测状态、原始请求、约束参考、编码器、PID误差及P/I/D、电流；完整1116周期另存timeline_all.csv。
- [全部执行链图](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/first_chain.png)、[状态与TaskPD分解](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/switch_state_controller.png)、[原始双IMU](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/switch_raw_imu.png)、[PID误差和电流](../results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_20261128_02/switch_pid_current.png)。同目录保留原始双IMU、六轴及估计器窗口JSONL，均为复制提取，不改原数据。
- [修复前后软件曲线](../results/dual_imu_6pus_state_estimation/Stage_D_fix_validation_20261128_01/synthetic_before_after.png)、[软件指标](../results/dual_imu_6pus_state_estimation/Stage_D_fix_validation_20261128_01/metrics.json)。
- [原生Mock报告](../results/dual_imu_6pus_state_estimation/Stage_D_fix_mock_20261128_01/stage_d_mock_report.json)。

环境使用现有ROS Jazzy/workspace，无新增系统依赖。设置与 `bone_ws/scripts/run_stage_d.sh` 相同的源码PYTHONPATH后执行：

```bash
python3 -m pytest -q agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/test_adapter.py agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/test_handover_regression.py
python3 agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/diagnose_switch.py --session results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_01 --out results/dual_imu_6pus_state_estimation/Stage_D_diagnosis_NEW
python3 agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/validate_fix.py --session results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_01 --out results/dual_imu_6pus_state_estimation/Stage_D_fix_validation_NEW
ROS_DOMAIN_ID=223 python3 agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/mock_regression.py --out results/dual_imu_6pus_state_estimation/Stage_D_fix_mock_NEW
```

下一次真机启动命令如下，本轮未执行。先保持基座静止，XYZ平滑接入完成并且未出现自主运动后，再按提示施加手持扰动；异常使用原生安全退出，不重试。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
bash bone_ws/scripts/run_stage_d.sh --hardware \
  --out "$PWD/results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_02" \
  --duration 25 --baseline-seconds 8
```

修改/新增代码为 `stage_d/{run_real.py,live_core.py,control_adapter.py,test_adapter.py,test_handover_regression.py,mock_regression.py,diagnose_switch.py,validate_fix.py}`；使用说明同步更新 `docs/dual_imu_6pus_stage_d.md`。本轮没有commit/push，其他历史工作区修改保留。
