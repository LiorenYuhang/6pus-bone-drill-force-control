# M1 原生力控动态真机结果：部分完成，保护退出

日期：2026-11-26，Asia/Shanghai。结果不是 Mock。**M1-A 三方向全部完成；M1-B X 完成 60 秒，Y 在约 10.34 秒时因原生 Child IMU 过期保护退出，B-Z 未执行。** 故障后未继续重启真实运动，未自动 HOME、未修改控制/保护参数。

## 数据入口

主要会话：

`/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/M1_real_20261126_200236/`

- `raw/M1_suite_20261126_200238_583258/`：保存两路 IMU、六轴 timed feedback、control_tracking，全部原消息字段、原始局部 sequence、header/wall/monotonic 时间。
- `control/tracking.jsonl`：原生完整目标/实际/异步 FK/PID/逐轴 RX/TX/事务记录，含每周期 m1_trial 编号。
- `control/serial_bytes.jsonl`、rx_frames.jsonl：原始 UART 收发；保留原生写盘结果。
- `trials/M1-A-X`、`M1-A-Y`、`M1-A-Z`、`M1-B-X`、`M1-B-Y`：各自独立编号的数据副本，源事件不改，包含左右各 0.5 秒 padding，metadata 明示实际分析区间和主会话路径。
- `analysis/summary.json`、tracking_metrics.csv、timing.json、fault_timing.json、delivery_gaps.json、all_attempts.json：机器可读统计。
- 每条 `trials/.../analysis/`：位置跟踪、六轴 raw_steps、两 IMU gyro/accel、相对姿态、FK 速度/加速度/角速度/角加速度、IMU/FK 同时间轴对照图和指标。

没有 B-Z 实物数据文件，不以计划 CSV 或其他试验替代。

## 执行路径与代码

唯一 Parent → 现有 IK → 原生六轴 PID/力控 → UART Child → Feedback Bridge。Parent `mode3_process_runtime.run` 仅增加可选 plan_factory 参数和选择语句（2 行功能修改），默认仍为原 DualImuPlan。新增 `m1_native.py::M1Plan` 通过该接口提供测量起点附近的单轴正弦任务空间位姿，其他五个期望自由度固定。没有绕过 Parent、直接发布电机 steps、改 PID 或 UART 协议。

A 每轴 10 秒、0.5 Hz、5 个名义周期、首尾 1 秒平滑窗；B 每轴计划 60 秒、0.5 Hz、首尾 5 秒平滑窗。A 三轴之间保持 3 秒，A→B 和 B 各轴之间保持 5 秒，全部保持期间继续采集。窗口内起止速度/加速度连续，返回本次测得起点，不是 HOME。原姿态防抖外环不参与正弦参考叠加，原生内环参数保留；固定的是**期望**姿态，实际姿态仍有变化，已记录。

实际起点来自 Child 最新 raw_steps；不是使用上一轮文档的过期起点。`control/motion_parent_configuration.json` 保存精确起点、几何、全部六段参数、原生 effective_pid 和保护配置。

新增/更新：`m1_native.py`、`analyze_m1_run.py`、`tests/test_m1_native.py`；`collect_dynamic.py` 仅修正 SIGINT 后 ROS context 过早关闭导致收尾异常，不改原采集字段或 QoS。现有 E0、视觉资料、离线基线和机构参数未修改。

## 实测运动和跟踪

下表是原生异步六轴快照 FK 与**实际接受的期望参考**对照，未人为平移时间以降低误差。不能将此 RMSE 称作相对于独立真值的绝对精度。

| 编号 | 覆盖 s | 目标峰峰 mm | FK 峰峰 mm | 同时刻位置 RMSE mm | 0.5 Hz 目标→FK 相位等效滞后 s |
|---|---:|---:|---:|---:|---:|
| M1-A-X | 10.000 | 2.000 | 0.691 | 0.659 | 0.243 |
| M1-A-Y | 9.980 | 2.000 | 0.798 | 0.692 | 0.587 |
| M1-A-Z | 9.980 | 2.000 | 2.200 | 0.602 | 0.264 |
| M1-B-X | 59.980 | 10.000 | 9.543 | 2.932 | 0.295 |
| M1-B-Y | 10.340，部分 | 10.000 | 9.922 | 2.905 | 0.313，短片段 |
| M1-B-Z | 未执行 | — | — | — | — |

A 进阶检查要求存在实际响应、轴向峰峰≥0.4 mm，原有 MotionConfig 的 2.5 mm 逐轴跟踪误差设定未被超过，原生无故障；三方向满足该**进阶条件**后进入 B。A-X/Y 的幅值跟踪明显不足，不能据进阶通过宣称性能合格。B-X 峰峰接近 10 mm，但约 0.3 s 滞后使同时刻 RMSE 很大。B-Y 样本短，不能当成 60 秒正式结果。

最大逐轴跟踪偏差：A-X 8.872 steps、A-Y 12.042、A-Z 45.220、B-X 43.170、B-Y 40.823（1 step=25 µm）。全主会话最大电流 155 mA，原生保护为 1500 mA；原生记录没有电机故障码非零。未扩大任何行程或力边界。

## 实际频率与记录质量

- Base IMU：24044 条，**199.9791 Hz**，最大回调间隔 53.377 ms。
- Platform IMU：24045 条，**199.9809 Hz**，最大回调间隔 50.526 ms。
- 六轴 ROS timed feedback：5855 条，回调首末计 **50.0195 Hz**；回调抖动/积压不等于电机采样周期变化。
- 原生 tracking：5857 条；每段运动 Child 更新分别约 49.9996 / 50.0006 / 49.9981 / 49.9999 / 49.9988 Hz。
- 含初始化/接管间隔的全 tracking 首末频率约 **49.8807 Hz**，不能隐去初始化 300 ms 空窗后只报漂亮的平均值。稳态周期中位 19.999 ms。
- 六轴 RX 软件 drain 时间跨度 p50=2.3463 ms，p95=2.6483 ms，max=4.4874 ms。保留了逐轴重复时间值，不当成硬件同步采样。
- 独立记录器有界队列丢失 0、转换异常 0、全部接收条目写盘一致。其 recording_complete 只表示记录器完整，不代表实验全部完成或设备零丢包。
- 六轴序号 5..18 在原生 motion tracking 和 ROS topic 都不存在，发生于接管阶段（Bridge 只发布含 motion 的包）；不能算作 UART 丢失。0、1 存在于原生 tracking，启动时订阅器未收到。**活动运动阶段没有由两份记录差集证明的丢周期。** IMU 无设备 TID/采样时钟，不能证明设备侧零丢帧。

## IMU 与 FK 结果

Platform IMU 有明确 0.5 Hz 动态响应，Base 相应分量明显较弱。B-X 原始加速度 0.5 Hz 拟合幅值，Platform 三传感轴约 `[0.01153,0.07353,0.00176] m/s²`，Base 约 `[0.000025,0.000280,0.000052] m/s²`；B-Y 部分片段 Platform 约 `[0.04498,0.01508,0.00104] m/s²`。这些是传感器轴上的未补偿信号，不当成已标定机械轴加速度。

B-X 双 IMU 相对姿态变化峰峰约 `[0.904,0.470,4.250]°`；FK 姿态变化峰峰约 `[0.585,1.127,4.363]°`。两者都显示明显 yaw 扰动，但未标定安装旋转和厂家世界系，不逐轴认定精确一致。期望姿态固定不代表实际姿态固定，本轮平移试验存在旋转耦合。

初始传感器相对 RPY 约 `[−1.25,−2.03,4.81]°`，明显不同于机械 FK RPY；**仅能说明存在坐标/参考偏置，不能从这次数据唯一辨识固定安装外参**，也可能含厂家世界航向差、融合误差或名义几何误差。没有用视觉/外部真值或拟合安装参数抹平差异。

复用了 SixAxisAsynchronousAligner 和 FK，逐轴双侧插值明确为非因果，保留源时间/权重/年龄/扫描跨度。局部三次 150 ms 中心窗给 FK 线速度/加速度，SO(3) 中心差分给 Base 系相对角速度和角加速度，缺测处分段。原始 IMU 每条保留独立有效性，不用上一帧补齐缺测。

三个方向已经重建出与参考同频的运动，A 的 X/Y 与 Z 响应幅值明显不同；差异不能只归因于运动学敏感性，控制相位、摩擦、编码器量化等作用尚未分离。FK 来自相同编码器/名义几何，没有独立真值，不能证明三方向绝对位移正确。

未经重力/世界轴/安装旋转/杠杆臂标定，不对原始 IMU 与 FK 加速度直接作数值相减。0.295 s 是**目标到运动响应**的总相位等效滞后（控制、机构和时间共同作用），不是已辨识的 IMU 固定通信延迟。没有加速度积分位置真值，也没有将 FK 自洽误差当绝对精度。

## 故障链与停止

本次共保留三次尝试，见 analysis/all_attempts.json：

1. `M1_real_20261126_195941`：进入 Mode3 前 Parent 报 base IMU stale，电机寄存器写入 0，未运动；框架未给最终 Mode0 退出确认（未进入 Mode3），不伪报确认成功。
2. `M1_real_20261126_200048`：A-X 约 7.6 秒时 Parent 报 platform IMU stale，已有真实运动；原生故障退出、六轴 Mode0/串口关闭确认。写寄存器 2622 次。保留完整约 433 个控制行和两 IMU 数据。
3. `M1_real_20261126_200236`：A 全部、B-X 全部、B-Y 部分；Child 报 IMU stale 后原生故障退出，六轴 Mode0/串口关闭确认。写寄存器 35250 次，未再启动真机。

前期检查发现原生快照接口以传入 now 检查 latest_rx：并发新帧若在 now 取值之后到达，会导致负 age 被判 stale。新增参考适配器只在**已观测到 latest_rx>query 且全部 latest 在原 100 ms 以内**时重新取当前时间，最多三次，记录 imu_snapshot_events.jsonl；真实旧数据仍原样失败。本次主会话记录到 39 次符合条件的查询时间竞争。未改原生 buffer、保护阈值、设备数据时间或重新标记旧帧。

最后 Child 故障是另一件事：Parent 相邻 reference 发布间隔 **127.505 ms**，其中主线程 CPU 增量 **106.362 ms**、进程 CPU 增量 118.043 ms。Child 仍在执行旧命令；故障时其引用的 Base/Platform 接收年龄为 **113.658 /108.733 ms**，超过原 100 ms 限制；命令本身年龄 106.252 ms。直接触发原因明确，具体耗时函数/GC/调度根因 **尚未定位**，不能归咎于 IMU 设备或 UART 硬件故障。未放宽阈值、未修改核心循环规避保护、未自动重启 B-Y/Z。

全部真实尝试的寄存器写入总数 **37872**，从原始 TX 0x32 逐帧解析核对与原生计数一致：仅原生 0x25 模式、0x27 力目标及故障路径 0x1A 暂停；没有 HOME、位置目标0x29或保护寄存器写入。故障恢复/锚定/暂停由既有原生退出流程执行，未追加人为恢复运动。查询、Mock 的写入不混入真实计数。

## 验证与后续

9 项相关测试通过；真实运行前原生三进程短 Mock 已通过（hardware_write_count=0）。没有编造 B-Z 或补全 B-Y，也没有为了凑完整试验修改 PID/限位/过期参数。未 commit/push。

下一步先定位 Parent 的 127 ms CPU 长帧，再在原保护阈值下补齐 B-Y 和 B-Z。M2 建议仍从单轴 ±1°、0.5 Hz、5 周期开始，逐 Roll/Pitch/Yaw 做；当前不宜跳到大幅多轴旋转。先解释本轮实际姿态耦合及安装坐标差，不把两 IMU 的融合姿态直接当成机械系真值。

复现（只读离线，不连接设备）：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments/analyze_m1_run.py \
  results/dual_imu_6pus_state_estimation/M1_real_20261126_200236 --suffix _rerun01
```

新分析写入 analysis_rerun01/trials_rerun01，不覆盖本次权威结果。
