# Classical PID / Dual Gyro 真机 A/B 预检结果

**本轮状态为首次主动写入前停止。** 已收到操作者的现场安全确认。只读验证完成，实验 A 与 B 均未启动，也未安排施扰。

## 设备和代码

NUC13ANKi5，Ubuntu 24.04.5，ROS 2 Jazzy，分支 `research/dual-imu-6pus-state-estimation`。默认 ROS 域预检时没有业务节点、编码器主题或活动 Force 所有者。只读采集在本机隔离域启动两个 H30 传感器，分别为 199.98 Hz 和 199.93 Hz。六轴编码器扫描为 49.81 Hz，当前统计使用 50.00 Hz 的对照定时器。747 个定时器周期中有 734 个有效对照，状态龄 P99 为 3.35 ms。

六轴扫描前后均回读 Mode 0。随后独立读取 6 轴的模式、行程、位置、电流、力和错误寄存器，得到档位 `[1001,1003,999,1001,1000,998]`，各轴电流 0 mA、故障码 0。各轴设备行程为 `[0,2000]` 档，与软件范围相交为 `[200,1800]` 档。该检查仅验证静止回读和配置范围。急停实际触发和新入口在真实运动下的安全退出没有从本轮软件数据得到证明。两次硬件检查只发送读请求，且寄存器检查的总线审计记录为 42 条 `0x31`，写入计数为 0。结束后串口为空闲。

## 主动路径为何停止

[当前 A/B 启动器](../bone_ws/scripts/run_dual_gyro_attitude_candidate.sh) 与 [候选节点](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/controller.py) 强制 dry-run、禁用硬件写入并禁止自动启用。同一 Classical 配置中的硬件执行授权字段也保持关闭。原 J14 Force 所有者和 Stage 5 所有者内部的终止回读路径在源代码中存在，候选当前没有与这些所有者完成同一 A/B 入口的启动和退出。先启动历史 A08.7 运行器会使用外层 LADRC，无法建立要求的 A/B。直接取消候选禁写则无法借用原路径的退出证据。

使用 A08.7 原始 IMU 和编码器测试了“滞后差异”解释。把原 Platform 四元数用当时可用的陀螺短推到同一消费时刻，三个动态会话的差角 P95 仍为 **0.937°、0.944°、1.534°**。超过现有每轴 0.5° 反馈替换预算的周期分别为 **183/1199、204/1199、777/1198**。这些数值衡量两个估计的差异，不能判断谁更接近真实姿态。该补充分析只用 IMU 和编码器，不启用视觉，不改变现有反馈或阈值。现有结果解释不了替换跃变，直接主动运行可能触发锁回而失去 B 工况，或在边界周期给 PID 引入不连续误差。

## 数据与回归

- [本轮会话状态](../results/dual_imu_6pus_state_estimation/classical_dual_gyro_ab_20261203_ON7Icv/session_status.json)
- [原始只读时序与双 IMU](../results/dual_imu_6pus_state_estimation/classical_dual_gyro_ab_20261203_ON7Icv/preflight_readonly/comparison.jsonl) · [汇总](../results/dual_imu_6pus_state_estimation/classical_dual_gyro_ab_20261203_ON7Icv/preflight_readonly/summary.json)
- [六轴寄存器原始数值](../results/dual_imu_6pus_state_estimation/classical_dual_gyro_ab_20261203_ON7Icv/preflight_motor_registers.json) · [离线近同刻差异](../results/dual_imu_6pus_state_estimation/classical_dual_gyro_ab_20261203_ON7Icv/preflight_replay_alignment.jsonl)
- [评分脚本](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/analyze.py) 加入 Roll、Pitch、Yaw 分量的最大绝对误差、总体标准差及 Welch 频谱。分量取世界坐标 SO(3) 误差旋转向量。记录连续且满足频率分辨率时，输出 0.5–5 Hz 带内方差与峰频。评分拒绝 dry-run、Mock 反馈及缺少硬件命令许可的记录。候选及原关节 PID 的 19 项回归通过，频谱和来源校验用合成输入核对通过。未产生真机 A/B 指标。

下一次主动尝试需要先在同一 Classical 所有者入口接入两种反馈选择，并验证候选与真实硬件的终止回读链。动态差异需在只读条件下继续定位，再决策何时切换。
