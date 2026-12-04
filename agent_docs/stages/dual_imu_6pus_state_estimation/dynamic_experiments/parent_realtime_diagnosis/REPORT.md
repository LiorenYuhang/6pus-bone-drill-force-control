# M1 Parent 长帧诊断与最小修复

2026-11-26。此次完全离线/Mock，硬件写入为 0；没有打开串口、启动真实运动、改 PID、保护阈值或 UART 协议。原 M1 数据未修改。工程根目录为 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation`。

## 结论及证据边界

发现 M1 `MotionQuality` 无界保留完整 tracking 对象，导致 Parent 进程被 Python 二代 GC 长时间占用 GIL。真实日志回放显示保留行数增加后二代 GC 耗时增加；原生三进程实时率 Mock 进一步复现 **115.931 ms 主线程 GC → Parent 发布间隔 143.986 ms → Child 原有 100 ms IMU 新鲜度保护触发**。故障时刻落在 GC 区间内。

最小修复仅把进阶检查需要的数据改为每 trial 的计数、六维最小/最大值及最大关节误差，不保留完整行。原始 tracking 继续完整异步落盘；判定阈值与结果保持一致。没有关闭 GC、搬移 GC、缓存陈旧 IMU 或放宽保护。

**历史 127.505 ms 那一帧没有 GC/函数栈记录，不能断言其确切触发栈。** 已确认并修复的是与历史 CPU 特征一致、可重复触发同类故障的具体机制；历史那一帧的最终归因仍需下一轮真机诊断记录确认。不能用 Mock 成功宣称真机实时性通过。

## 历史故障时间线

原始输入：`/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/M1_real_20261126_200236/control/` 内 parent_ipc、tracking、child_cycles、fault_snapshot。

|事件|monotonic_ns / 指标|
|---|---:|
|最后接受参考 seq5806 publish|28864649542589|
|Child 接收该参考|28864650400461|
|该参考 Base orientation 接收时间|28864642137228|
|该参考 Platform orientation 接收时间|28864647062292|
|Child stale 保护触发|28864755794792|
|触发时参考年龄|106.252203 ms|
|触发时 Base / Platform orientation 年龄|113.657564 / 108.732500 ms|
|Parent seq5806→5807 send 间隔|127.504568 ms|
|间隔内 Parent 主线程 / 进程 CPU 增量|106.361716 / 118.042808 ms|
|前/后两帧 publish timestamp→send 入口|0.484620 / 0.480231 ms|

长耗时发生于新参考 publish timestamp **之前**，不能把整个 127.5 ms 归到新参考 timestamp 之后的 asdict/序列化/send。主线程 CPU 增量说明不是单纯被 OS 挂起 127 ms。历史没有采样 CPU 利用率，以上是两次时间戳间的累计 CPU 增量。

Child 在间隔中继续使用旧参考；原生 tracking 的正常周期工作耗时均值 9.694、P99 14.796、最大 18.604 ms。故障周期在检查新鲜度时退出，不属于正常周期统计，不能从此表声称故障周期正常。历史 Parent IPC 为有限尾部记录，间隔统计只覆盖保留的 2033 个间隔，不是整场运行。

完整 ±350 ms 逐事件时间线见证据目录 `history_v1/timeline.csv` 和 timeline.jsonl，包含 Child 周期、参考序号、IMU 源时间、逐轴 TX/RX。历史 Parent cycle_start/end、参考生成阶段耗时、GC、GIL/锁等待栈、各进程 CPU 利用率与队列深度不可恢复，明确记为缺失。

## 执行链与具体复现路径

- `mode3_process_runtime.py::run`：Parent 主线程手动 20 ms 循环，非 ROS Timer 回调。stop 文件检查→IPC receive→plan.target（姿态快照/参考/IK）→配置构造→IPC send→console→sleep。
- `mode3_dual_imu.py::RosDualImuSource`：Parent 内独立线程 SingleThreadedExecutor、SensorDataQoS；回调更新四元数缓冲，不在回调中执行 UART。部分 gyro/accel 消息不更新 orientation 年龄，这是原有语义。
- `m1_native.py::MotionQuality.work`：Parent 内每 100 ms 读取已落盘 tracking。修复前把所有嵌套 dict 放入列表，GC 扫描存活对象的成本随时间增加；即使 GC 在此工作线程触发，持有 GIL 仍会阻塞 Parent 主线程和 IMU 接收线程。不能用“已是异步线程”排除此问题。
- `mode3_process_child.py::JointPositionServoCore.cycle`：独立 Child，检查原始 orientation 接收时间、PID、力输出、UART 逐轴事务、异步记录；本身没有 ROS callback。性能字段 callback_duration_ms 表示此主控制周期工作段。
- `mode3_process_bridge.py::MotionFeedbackBridge`：独立 Bridge 收包/发布，记录线程执行 FK。当前 M1 FK 直接由该行 raw_steps 求解，无历史独立 FK 节点的固定滞后滤波。FK 结果写回该原始行，分析按行内事件时间，不用文件写出时间当采样时间。

实时率 retained Mock 的最长帧：cycle_start=31782287702661；GC start=31782287796547、end=31782403727292；Child fault=31782368896579；Parent reference_publish=31782414784383。GC 栈为 `pathlib.drive → __str__ → __fspath__`，由 Parent 循环开头 stop_request 文件路径处理期间的分配触发；这里是**触发分配点**，大对象图来源是 MotionQuality 的 tracking 列表，不能误诊成 pathlib 文件 IO 耗时。参考生成最大 15.131 ms、materialize 最大 8.259 ms、send 最大 13.720 ms；最长帧 cycle_start→receive_done 达 124.632 ms，与 GC 重叠。

另两次二代 GC 28.617 / 58.287 ms 在 MotionQuality 的 json.raw_decode 触发。固定聚合版仍有一次 27.933 ms 二代 GC；修复减少对象存活量，没有承诺无 GC/硬实时。

## 真实 B-X 跟踪重新计算

比较 Child 实际接受的 Parent 正弦参考与同一行 raw_steps 的 FK；所有 RMSE 保持原时间轴。理想轨迹与被接受参考最大差 1.31e-17 m。完整 Parent 被覆盖/未接受的中间参考历史不存在，不能补造。

|指标|完整 60 s，3000 点|稳态 5–55 s，2500 点|
|---|---:|---:|
|原时间轴 RMSE|2.931857 mm|3.087923 mm|
|拟合幅值比|0.947889|0.954645|
|幅值衰减|5.2111%|4.5355%|
|相位差|53.1073°|52.7900°|
|相位等效时间|295.041 ms|293.278 ms|
|互相关估计时间偏移|295 ms|295 ms|

幅值/相位由带常数和线性趋势的 0.5 Hz 正余弦最小二乘估计；完整窗受渐入渐出影响，应优先比较稳态。互相关仅诊断，5 ms 网格、±0.8 s 范围；周期信号的时间偏移不是唯一物理延迟，更不是设备标定。

参考 publish→Child compute 平均 10.885 ms，P99 22.313 ms；Child compute→该行 RX 中心平均 7.323 ms，最大 11.555 ms；逐轴 RX 跨度平均 2.339 ms、最大 4.321 ms。这些是主机接收/处理时间，不是电机采样时钟。仅改用实际 RX 中心评估期望值，RMSE 为 2.997926 mm，仍远未消除跟踪差。不得把约 293 ms 全部归因于反馈时间偏差，也不能从现有数据独立分解 PID、机械、执行器内部动态与主机调度。没有改 PID 或人为移轴改善结果。

## 回放与持续实时率软件对照

真实 tracking 加速回放：保留版最大单循环 50.949 ms，聚合版 1.689 ms；这是分配/GC 回放，不是 50 Hz 调度证据。两组均硬件写入 0。

随后在隔离 ROS_DOMAIN_ID=223 内：双 IMU 定时器配置 200 Hz，原生 Parent/Child/Bridge 与六轴 Mock 反馈 50 Hz，真实 M1 参考生成和原生异步记录。保留版故障退出（Parent 记录跨度 69.093 s），聚合版完成 125 s 轨迹及首尾保持（跨度 130.111 s）。IMU 发布计数分别 13871 / 26052（含初始化/清理，不能直接除以轨迹时长声称实际接收率）。Mock 发布器在 Parent 同进程，增加 GIL 竞争；没有复现物理串口调度，也未启动独立全量动态采集器，此对照覆盖的是原生记录与 MotionQuality 链。

|实际记录指标，单位 ms|保留版 mean / P95 / P99 / max|聚合版 mean / P95 / P99 / max|
|---|---|---|
|Parent publish 间隔|20.745 / 25.661 / 29.432 / 143.986|20.719 / 25.570 / 30.514 / 52.371|
|Parent 循环含 sleep|20.660 / 22.577 / 24.499 / 135.738|20.637 / 22.699 / 25.018 / 44.994|
|Parent 工作段|5.370 / 11.562 / 16.963 / 128.982|5.623 / 11.898 / 17.713 / 39.497|
|Child 周期启动间隔|20.000 / 20.321 / 20.534 / 28.236|20.004 / 20.349 / 20.561 / 47.509|
|Child 工作段|5.708 / 7.333 / 8.171 / 27.270|5.842 / 7.539 / 8.316 / 46.705|

Parent publish >20/40/100 ms：保留版 2093/5/1（3330 间隔），聚合版 3943/7/0（6279 间隔）。原有 relative sleep 加 OS/GIL 抖动使严格 >20 ms 很常见，不能用此计数等同丢控制帧。聚合版依然有 >40 ms 间隔，P99 未改善，**不能宣称所有实时问题解决**。

聚合版正常 Child 周期 Base/Platform IMU 年龄最大 56.639/55.748 ms。保留版故障帧年龄 100.176/105.835 ms，故障帧不在正常 Child 性能行中，单独保存于 performance_summary.fault。两组 Parent/Child 写盘队列观测最大 1，Parent、Child 和 Bridge writer 均 dropped=0、error=null、closed=true；无积压证据，异步记录仍可能通过 GIL/分配消耗 CPU，不能称为零开销。

测试：`python3 -m pytest -q` 对 diagnosis/tests 和 dynamic_experiments/tests，**13 passed in 1.42s**。覆盖真实全部 tracking 聚合结果与原逻辑逐项相等、2 万次更新不保留输入、已知幅相、异步性能 schema/GC hook 清理及既有 M1 测试。全部以软件方式执行；Python 模块由现有 workspace 使用，无接口/编译语言变化，不需重新构建 ROS 消息。

## 交付与后续

新增：aggregate_quality.py、analyze_history.py、analyze_performance.py、replay_allocations.py、stress_native.py、tests/test_diagnosis.py；原生包新增 realtime_diagnostics.py。修改 M1 MotionQuality 为聚合统计，增加 --perf 与 --trials；原生 Parent/Child 仅增加可选计时。已有 plan_factory 两行来自上轮 M1 接入，本轮保留。

全部新运行证据位于 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/parent_realtime_diagnosis_20261126/`，本阶段 outputs 为指向它的链接。history_v1 含时间线/B-X CSV/指标/曲线；stress_* 含原生日志、GC 栈、CSV、performance_summary；timing_comparison.png 为对照图。stress_retained_v1 是首次 Executor Context 错误的失败尝试，不能算通过；v2 修正专用 Executor 后才得到上述有效对照。

下一轮先带 --perf 单独重新运行 M1-B-X，再执行 B-Y、B-Z；三者完成后才准备 M2。启动命令、诊断字段边界见本目录 README.md。本轮没有运行这些硬件命令。原 README/历史文档删除和其他未提交研究文件是先前已有改动，本轮未清理或提交它们。
