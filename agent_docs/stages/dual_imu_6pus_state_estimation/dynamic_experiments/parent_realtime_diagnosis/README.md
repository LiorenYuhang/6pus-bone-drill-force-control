# 复现与后续 M1 启动

根目录 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation`。结果和限制见同目录 REPORT.md；本轮仅执行离线和 Mock。

## 离线使用

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
D="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments/parent_realtime_diagnosis"
R="$PWD/results/dual_imu_6pus_state_estimation"
RUN="$R/M1_real_20261126_200236"

# 使用新的输出目录；输入不变。
python3 "$D/analyze_history.py" "$RUN" --out "$R/parent_history_$(date +%Y%m%d_%H%M%S)"
python3 "$D/replay_allocations.py" "$RUN/control/tracking.jsonl" \
  --mode aggregate --out "$R/parent_replay_$(date +%Y%m%d_%H%M%S)"

# 固定 Mock，不启动 H30、不访问串口，隔离 ROS domain 223。
python3 "$D/stress_native.py" --seconds 125 --quality aggregate \
  --out "$R/parent_stress_$(date +%Y%m%d_%H%M%S)"
python3 -m pytest -q "$D/tests" "$D/../tests"
```

`--quality retained` 仅用于重现修复前无界保留行为，可能触发 Mock 原有 stale 保护。stress_summary 的 native_report.outcome 才是运行结果，初版驱动 CLI 正常退出不代表 native 成功。`analyze_performance.py RUN1 RUN2` 为完成后的 Mock 目录生成汇总 JSON、CSV 与 timing_comparison.png；重复分析只重生成该次软件测试的派生指标。

## 性能记录语义

`m1_native.py --perf` 或原生 config `realtime_diagnostics=true` 启用，默认关闭。Parent 使用有界 8192 项异步队列；Child 使用已有 AsyncRecords。循环不做同步写盘，结束后才等待记录线程关闭。没有调整 20 ms/200 Hz 调度、GC 设置或安全阈值。

- Parent parent_cycles.jsonl：cycle_start/end_ns、work_end_ns（sleep 前）、receive_done、reference_start/end、reference_publish、command_ready、send_done，同主机 monotonic。reference_publish 是原生 command timestamp，真正 send 完成另外记录。
- Parent process_cpu_time_ns 是进程累计 CPU；process_cpu_duration_ns/thread_cpu_duration_ns 是本周期开始至记录时的增量，包含 sleep 区间中其他线程运行，不能当作 CPU 利用率或纯函数 CPU。
- parent_gc.jsonl：GC generation、起止、线程 CPU、触发线程和最多 10 层栈。触发栈表示发生自动 GC 的分配位置，不自动等于造成大对象图的来源。
- Child child_perf_cycles.jsonl：child_receive_ns 为该接受参考的实际 IPC 接收时间；imu_source_stamp 为原始 orientation 主机接收时间；callback_duration_ms 为 Child 主控制周期工作时长，**不是 ROS callback**；逐轴 UART tx_start/end 和事务序号保留。
- queue_depth 是写盘队列观测值；IPC 未提供可靠队列长度，明确为 null，ipc_backlog 为原有积压状态。Parent missed_deadline_count 统计工作段 >20 ms 的累计次数；Child 对应累计数在本周期结束后更新，记录的是之前累计值。
- 正常性能行不包含异常退出的未完成周期；故障周期必须结合原生 fault_snapshot。无效/过期 IMU 不作填补。两端 header ROS 时间不与 monotonic 直接相减。

## 下一轮真实实验命令：本轮未执行

先确认机构周围可运动、现有急停可用、无其他电机控制 owner/实验；保持现有机械位置与参数，不 HOME。当前 source 会复用唯一 IMU publisher，没有时沿用原驱动启动逻辑；不另开电机实例。命令仍经 Parent→原生 IK/PID/保护→Child。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments/m1_native.py \
  --hardware --perf --trials M1-B-X \
  --out "$PWD/results/dual_imu_6pus_state_estimation/M1_BX_regression_$(date +%Y%m%d_%H%M%S)"
```

此命令会真实运动，不能作为软件测试命令使用。B-X 仍为 ±5 mm、0.5 Hz、60 s、5 s 平滑渐入渐出，姿态期望与其他平移分量固定为本次起点。仅 --trials 选择实验子集，没有改轨迹参数。然后分别以 M1-B-Y（±5 mm）和 M1-B-Z（±2 mm）替换 trial 与输出编号；各自检查原生 fault 和此次性能记录。异常立即使用原有停止流程，不放宽保护、不自动重启或 HOME。正常结束走已有静止保持/退出流程，无新增恢复运动。

`--trials` 的 B-only 运行不会要求不存在的本次 A 数据；它用于用户指定的 B-X 回归及后续 B-Y/B-Z，不是修改控制安全检查。完整默认 M1 仍保留原 A→B 数据检查。M1 全部完成后再准备 M2。
