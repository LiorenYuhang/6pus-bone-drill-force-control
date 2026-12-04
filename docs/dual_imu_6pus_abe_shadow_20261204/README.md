# A/B/E 只读 Shadow 部署与复算

[部署和验证报告](REPORT_CN.md) · [上一轮算法报告](../dual_imu_6pus_velocity_constraint_study_20261204/REPORT_CN.md) · [ROS 2 包](../../bone_ws/src/pus6_abe_shadow/) · [离线程序](../../agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204/) · [本轮结果](../../results/dual_imu_6pus_state_estimation/abe_shadow_20261204/)

## 在 NUC13 安装

当前 NUC13 已安装本包。下列命令可在同一工程重建独立 overlay，使用现有 Jazzy 与工作区消息依赖。算法通过 `--repo-root` 从研究 checkout 读取原始实现、名义几何与标定包。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
colcon build --base-paths bone_ws/src/pus6_abe_shadow \
  --packages-select pus6_abe_shadow \
  --build-base bone_ws/build_abe_shadow --install-base bone_ws/install_abe_shadow
source bone_ws/install_abe_shadow/local_setup.bash
ros2 pkg executables pus6_abe_shadow
```

## 静态只读运行和自动出图

在已有同主机 IMU、六轴回传发布数据时运行。ROS 域与发现范围须和既有发布者一致。若使用历史 Mode 3 A/B 的配置，设 `ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。三个订阅默认为 `/pus6/imu_base/data`、`/pus6/imu_platform/data`、`/pus6/joint_feedback/timed`，使用传感器的 Best Effort QoS。仅发布 `/pus6/abe_shadow/state` 诊断数据以及 ROS 节点自带的参数事件。六轴反馈的逐轴回传戳需与 Shadow 在同一个主机 CLOCK_MONOTONIC 域。未提供对应数据时，运行会记录零覆盖或失效原因。

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204
out="results/dual_imu_6pus_state_estimation/abe_capture_$(date +%Y%m%d_%H%M%S)"
PYTHONDONTWRITEBYTECODE=1 ros2 run pus6_abe_shadow shadow \
  --repo-root "$PWD" --out "$out" --source hardware --duration 20
source "$stage/env.sh"
python3 "$stage/analyze.py" "$out" --out "${out}_analysis" --workers 1
```

记录包含 `metadata.json`、`events.jsonl`、`states.jsonl` 和 `health.json`。状态输出为同查询时刻的一组 A/B/E，含有效标志、位姿、速度、创新、协方差源时刻、逐轴与 IMU 源戳。完整协方差保存在文件中。文件中的协方差属于 `covariance_ns` 对应状态，姿态和位置外推在 `query_ns`，两个时间字段均保留。A/B 的比力偏置状态单位内含固定增益，E 的偏置为单位增益坐标，跨分支直接比较前九个误差状态。CSV、JSON 和图表由分析程序生成。分析可选 `--horizon-ms 60`，对有明确动作窗口的回放可增加 `--window-s START STOP`，覆盖元数据标注的相对秒窗口。

## 历史和仿真复算

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204
source "$stage/env.sh"
out="results/dual_imu_6pus_state_estimation/abe_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"
python3 "$stage/check_models.py" --out "$out/model_parity.json"
python3 "$stage/replay_archives.py" --out "$out/archives" --workers 4
python3 "$stage/analyze.py" "$out/archives" --out "$out/history_analysis" --workers 4
python3 "$stage/extended.py" truth --out "$out/truth" --mc 16 --workers 7
python3 "$stage/extended.py" force --out "$out/force" --workers 4
```

`replay_archives.py` 向在线同一 Shadow 核心输入原始事件，保留历史父进程消费时刻。初始静态陀螺窗口沿原比较口径，事件写入日志。新在线采集默认使用冻结偏置，不自动将启动阶段假定为静止。

## ROS 2 Mock 软件验证

在上述 overlay 已 source 的同一 Bash 中运行。两个进程使用独立本地主机 DDS 域，测试程序只发布带 `SOURCE_MOCK` 的合成传感器数据和一个用于验证过滤的未知源样本。

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204
out="results/dual_imu_6pus_state_estimation/abe_mock_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
PYTHONDONTWRITEBYTECODE=1 ros2 run pus6_abe_shadow shadow \
  --repo-root "$PWD" --out "$out/run" --source mock --duration 21 &
shadow_pid=$!
source "$stage/env.sh"
python3 "$stage/mock_dds.py" --out "$out/observed.json" --duration 12
wait "$shadow_pid"
python3 "$stage/analyze.py" "$out/run" --out "$out/analysis" --workers 1
```
