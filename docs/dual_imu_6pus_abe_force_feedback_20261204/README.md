# A/B/E 接入原 Force 50 Hz 反馈

[接入与验证报告](REPORT_CN.md) · [数据、构建及运行日志](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/) · [Shadow 包](../../bone_ws/src/pus6_abe_shadow/) · [时序与回归程序](../../agent_docs/stages/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/)

## NUC13 启动

在工程根目录，使用现有的 Force 反馈发布进程时运行以下命令。脚本只启动 Shadow。默认域为 77，发现范围为本机。每个 Force 发布器会话启动一个新的 Shadow 记录目录。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
out="results/dual_imu_6pus_state_estimation/abe_force_capture_$(date +%Y%m%d_%H%M%S)"
bone_ws/scripts/run_abe_force_shadow.sh "$out" 95
```

主路径订阅 `/pus6/joint_feedback/timed`，要求其唯一已发现发布者为现有 `pus6_feedback_bridge_node`。没有该发布者时只记录无效查询。旧 10 Hz 独立静态采集脚本仍可显式选择 `--feedback-profile legacy` 复现静态诊断。不要在已有 UART 所有者的情况下启动旧采集脚本。

## 构建与复核

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
colcon build --base-paths bone_ws/src/pus6_abe_shadow \
  --packages-select pus6_abe_shadow \
  --build-base bone_ws/build_abe_shadow --install-base bone_ws/install_abe_shadow
source bone_ws/install_abe_shadow/local_setup.bash
source agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204/env.sh

stage=agent_docs/stages/dual_imu_6pus_state_estimation/abe_force_feedback_20261204
out="results/dual_imu_6pus_state_estimation/abe_force_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"
python3 -m pytest -q -p no:cacheprovider bone_ws/src/pus6_abe_shadow/test
python3 "$stage/regression.py" --out "$out/history.json" --workers 4
```

下面的 DDS 测试在私有本机测试域复放已有真机输入，经原 Bridge 发布代码供 Shadow 消费。Bridge 只持有本地 socket pair，反馈标注为 Mock，任何硬件统计均来自另行列出的历史实录。

```bash
(
  export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  shadow="$(ros2 pkg prefix pus6_abe_shadow)/lib/pus6_abe_shadow/shadow"
  "$shadow" --repo-root "$PWD" --source mock --out "$out/dds_shadow" --duration 22 &
  shadow_pid=$!
  archive="$PWD/results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/B_retry_20261203T134353Z"
  python3 "$stage/dds_replay.py" --archive "$archive" --out "$out/dds_bridge"
  wait "$shadow_pid"
  python3 "$stage/timing.py" "$out"
)
```
