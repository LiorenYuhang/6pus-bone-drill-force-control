# 六轴批次接收修复与 Stage A 实测结果（2026-11-27）

静态回归通过；既定100秒组合轨迹全部执行，但随后final_hold在7.3568秒发生批次接收超期，故障退出。六轴最终Mode0、锚定和串口关闭全部确认，没有重试。已得到真实六自由度运动数据及Platform外参候选；三维杆臂尚未可靠辨识，不能宣称第一阶段全部成功。

## 最小修复

上次 `static_quantized_20261127_215956` 的原始字节显示：一次RX96字节包含ID1—4完整帧和ID5前16字节；6.335927ms后RX24字节补齐ID5并包含ID6。原FrameStreamParser本来就保留半帧，问题在 `send_force_cycle()` 的4ms批量drain预算到期即返回部分字典，调用方随即触发完整性检查。不能从主机日志断定电机、USB或主机调度各自占用多少延迟。

- `j7_real_uart_adapter.py`：沿用唯一RX owner和原帧解析器，增加单个在途force批次。串口可读事件唤醒后继续拼帧，逐ID验证0x32/0x27、校验、重复、TX/RX时间边界。保留半帧及每帧主机read完成时间，合并读取的帧可以共享时间。
- `j7_six_axis_servo_transport.py::send_force_cycle()`：六轴写顺序及0.6ms间隔不变。4ms从“整个忙轮询寿命”改为“一次可读等待切片”；完整批次生命周期受当前50Hz周期的20ms绝对截止时间约束，**确实改变了接收预算语义，并非协议规定4ms响应时限**。位置Servo旧路径不变。
- 同一批次未完成/超时后锁止后续force批次；下一批开始前不得有残余完整帧或半帧。协议无设备TID，不能凭空识别任意重复报文；依赖单批在途且超时不续发，避免已超时反馈进入下一控制周期。
- `mode3_process_child.py`只追加故障快照的批次接收信息。六轴完整性检查、PID、协议、100ms IMU与1000ms scheduler保护不变。不完整、过期帧没有被接纳。

本次新增20ms批次接收截止是接收机制边界，不应称为原100ms/1000ms保护，也不是硬实时能力已经通过。任何后续接收策略调整必须保留帧归属及新鲜度，不能为完成实验放宽保护。

## 软件结果

无真实设备访问，hardware_write_count=0：

- `tests/test_force_feedback_batch.py` **12项通过**：连续4周期、ID5/6延迟、头/体分包及跨4ms窗口、真实96+24字节回放、不完整/缺失/迟到、校验/重复ID/错误寄存器、残留半帧拒绝，失败后无新写入。
- 接收专项及现有adapter/transport/scheduler/startup/native相关测试一组 **62项通过**（当时接收专项11项，随后新增真实字节回放也通过）。
- 原生三进程Mock及量化保持 **30项通过**；read observation和接收专项另一组 **22项通过**。这些集合有重叠，不相加作为唯一测试数。
- 较早扩展运行的115项中109通过、6失败；其中4项是本次新测试对FakeBus初值/读寄存器数量/不符合串行字节顺序的分包安排的错误假设，已修正并通过。其余2项旧 `test_j14_a1_9_process_uart.py` 仍失败：`test_H_local_motor_safety[fault]` 期望Pause success=true，但返回fault=1，现有严格确认给false；`test_E_actual_serial_factory_timeout_unchanged_and_shutdown` 配置hardware_write_enabled=false却期待反馈，实际被禁止写入。未放宽代码迎合这些断言，不能宣称所有旧测试通过。
- `colcon build --packages-select pus6_motor_driver pus6_force_control --symlink-install`：2包成功。

## 真实运行

实验目录名是会话标识；实际时间以原始记录时间戳为准。

| 项目 | 静态 | Stage A |
|---|---|---|
| 目录（results/.../extrinsic_calibration下） | static_rx_batch_20261127_223120 | A_rx_batch_real_20261127_223300 |
| 原生结果 | motion_complete | fault，组合轨迹之后final_hold超期 |
| 完整六轴/PID行 | 506 | 5420（另有1个已发送但拒绝的批次） |
| Base / Platform IMU | 2610 / 2610 | 22286 / 22285 |
| 频率 | IMU约200.28Hz，六轴约50Hz | 199.953 / 199.943Hz，六轴49.996Hz |
| 原始写盘丢失 | 0 | 0 |
| 电机寄存器写请求 | 3048 | 32544 |
| 最终Mode0/锚定/关闭 | 六轴全部确认 | 六轴全部确认 |

静态保持连续4.0609秒，位置、高度、原PID速度判据均无失败。Stage A沿用原100秒spec，幅值/频率未提高；从实测[982,1006,998,1000,1007,983]steps开始，完整预测范围901.71..1080.75steps，最大轴速度5.450mm/s、加速度18.323mm/s²、归一化Jacobian条件数11.388..11.453。球副绝对安装轴/限位缺失的既有说明保留，现场条件已由操作者确认。

Stage A stabilize记录覆盖0..99.982秒，随后进入final_hold，说明100秒轨迹阶段已完成。实际六轴范围[887,928,897,913,930,897]到[1076,1085,1085,1081,1084,1068]steps。实际FK峰峰XYZ=[3.684,3.386,0.964]mm，RPY=[6.578,7.313,9.012]deg，存在耦合/滞后，不能把参考幅值当成实际幅值。全会话跟踪RMSE XYZ=[0.392,0.410,0.0926]mm，RPY=[0.543,1.093,1.459]deg；无时间平移补偿，无外部真值。最大电流259mA，完整反馈内fault均0。

### 终止批次5420

基准begin_ns=124225598665652；截止=124225618674982。ID5实际TX记录在+3.807ms，ID6在+15.538ms（有11.73ms主机记录间隔）。首RX在+16.520ms含ID1—5，ID6的RX字节日志在+20.069ms；适配器read/parse完成时间再稍晚，超出约+20.009ms的批次边界，严格拒绝，随后暂停并正常完成Mode0锚定退出。

这次是**主机观测到的批次超期**；不能从TX日志间隔直接判定USB、GIL或调度的具体CPU根因。没有把ID6迟到帧归入下一批。原始原生结果必须保留fault，不按轨迹阶段完成改写为正常完成。

完成周期统计：Parent发布间隔P95/P99/max=25.465/29.346/68.315ms，>40ms两次；Child回调P95/P99/max=16.046/18.794/27.632ms，>20ms二十次。六轴RX间隔P99/max=26.238/31.344ms。IMU年龄最大Base71.419/Platform71.163ms，没有100ms stale IMU；这些完整行统计不包含最后失败回调。并未获得硬实时全通过。

写请求按原始serial_bytes重算：静态0x27=3036、0x25=12；Stage A 0x27=32526、0x25=12、0x1A=6。共35592次寄存器写请求，不是只读采集器summary中自己的0次。没有HOME和自动重启，所有当前串口owner已退出。

## Platform IMU候选及独立验证

`A_rx_batch_fit_20261127_223600/` 使用实际逐轴RX→非因果逐轴插值→原几何FK→0.15秒连续样条，未拟合期望轨迹。原始JSONL不变。T_P_IP把IMU坐标映射到平台机械坐标：

```text
C_P_IP = [-0.027468 -0.999495 -0.015989
           0.999296 -0.027864  0.025118
          -0.025550 -0.015288  0.999557]
l_P_mm = [-0.4233, 2.4236, 20.7317]
bg_rad_s = [0.001150, -0.001406, -0.002145]
ba_m_s2 = [-0.027278, -0.003893, 0.107385]
```

以上全部为名义FK模型候选。有效主机偏移=-16.038ms，定义t_FK=t_IMU_host+offset；不是设备时钟偏差。联合gravity_B=[0.25599,-0.20808,-9.70484]m/s²也只是候选，Base外参未当已知量。

拟合/留出段各2678/1232条每通道；gyro向量RMSE=0.07388/0.05511rad/s，accel=0.17889/0.15557m/s²。原留出段包含渐出及静止，因此另输出**独立持续运动80..90秒**（未参与拟合）每通道499条：gyro=0.06570rad/s，accel=0.19379m/s²。`heldout_active_*_residual.csv`保留全部原始、预测和残差。非因果样条仅由编码器建立；留出不等于独立位姿真值。

数据残差Jacobian数值秩16/16，归一化Jacobian条件数320.94（不是Fisher矩阵条件数）；这不等于实用可辨识。条件1σ：Rodrigues参数[0.256,0.258,0.308]deg，杆臂[15.07,14.66,34.71]mm，陀螺bias约0.000587rad/s，加计bias约0.28m/s²，有效时间偏移0.615ms。加计bias-z与gravity-z相关系数0.998727。白噪声/线性化协方差忽略样条、几何和相关样本误差，不能当安装精度。

0.12/0.15/0.20秒样条得到杆臂Z=27.10/20.73/11.41mm，旋转相对主解变化0.235/0/0.129deg，偏移=-11.24/-16.04/-14.90ms。**三维杆臂尚未可靠辨识**，不把数值满秩或优化器success当作校准成功；不自动应用候选，不作为已接受Stage B锚。

数据/图：
- 原始会话：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_rx_batch_real_20261127_223300/`（raw、control、启动/退出/性能/完整串口字节）
- 主拟合：`.../A_rx_batch_fit_20261127_223600/`（result.json、协方差、Fisher、FK/连续导数、残差和图）
- 对照：`.../A_rx_batch_fit_k012_20261127_223600/`、`.../A_rx_batch_fit_k020_20261127_223600/`
- 汇总：`.../A_rx_batch_summary_20261127_223600/`（summary.json、timing.csv、calibration_comparison.json、actual_trajectory.png、fk_derivatives.png）
- 静态：`.../static_rx_batch_analysis_20261127_223600/`

复现主拟合（NEW_OUTPUT必须不存在）：
```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
D="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration"
R="$PWD/results/dual_imu_6pus_state_estimation/extrinsic_calibration"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/calibrate.py" \
  "$R/A_rx_batch_real_20261127_223300" --stage A --knot-s .15 --stride 4 --out NEW_OUTPUT
python3 "$D/summarize_rx_run.py" "$R/A_rx_batch_real_20261127_223300" \
  --fit "$R/A_rx_batch_fit_20261127_223600" --out ANOTHER_NEW_OUTPUT
```

## 下一阶段操作

本轮不再连接硬件。先核验当前候选的实际安装方向与杆臂弱辨识，检查实际运动/导数误差及时间模型，不能把20ms边界失败或杆臂问题隐藏后直接宣布完成。无需重复本次100秒采集来获取同一段数据；本段可继续做纯离线分析。

手持B尚未启动，现阶段候选不是可接受的完整锚。未来确认A锚后：机械固定内部相对构型、关闭世界主动稳定；Mode0本身不提供机械固定。保持唯一现有双IMU和六轴只读publisher，先核对内部构型不变，再人工平稳带动整体，覆盖至少两个非共线旋转轴；不启动新的力控或重复UART owner。

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
python3 "$D/stage_b_collect.py" --ros-args \
  -p experiment:=CAL_B_rigid_pair -p data_source:=hardware \
  -p duration_s:=60.0 -p output_root:="$R/B_raw"
# 收集器只订阅已有publisher；不会负责启动驱动或锁定机构。
# A经核验后再离线执行：
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/calibrate.py" B_SESSION \
  --stage B --anchor ACCEPTED_A_RESULT_JSON --out NEW_B_FIT
```

本轮仅修改接收路径、故障快照及本阶段测试/分析/说明；保留此前工作区全部其他修改和历史数据，未commit/push。
