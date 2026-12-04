# NUC13 A/B/E 静态只读 Shadow

[本轮实录报告](REPORT_CN.md) · [自动统计摘要](STATIC_METRICS.md) · [原始记录及可机读结果](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/) · [上一轮部署报告](../dual_imu_6pus_abe_shadow_20261204/REPORT_CN.md)

## 独立采集

在 NUC13 工程根目录运行。采集流程适用于现场静止、没有其他控制或串口进程占用的只读窗口。它打开两个 H30 读取端和 E0 六轴状态读取驱动，Shadow 使用同一 ROS 域。默认 ROS 域为历史 Force 使用的 77，发现范围为本机。A/B/E 继续使用原估计实现。采集脚本管理本次创建的进程，结束关闭串口。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
out="results/dual_imu_6pus_state_estimation/abe_static_readonly_$(date +%Y%m%d_%H%M%S)"
bone_ws/scripts/run_abe_static_readonly.sh "$out" 95
```

脚本参数为新目录与 60–120 秒采集时长。若 Shadow overlay 尚未安装，先按[构建命令](../dual_imu_6pus_abe_shadow_20261204/README.md)安装。记录目录内的 `ros_topics.txt` 给出实际 DDS 匹配和 QoS，`driver/driver_report.json` 给出逐命令计数与关闭后的寄存器写入数。

## 从现有实录复算

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation/abe_shadow_20261204
source "$stage/env.sh"
run="results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127"
dest="results/dual_imu_6pus_state_estimation/abe_static_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$dest"
python3 "$stage/static_diagnostics.py" "$run" --out "$dest/static"
python3 "$stage/analyze.py" "$run/run" --out "$dest/paired" --workers 1
```

`static_diagnostics.py` 的 `--report` 可附加一个新的 Markdown 输出路径，生成与静态 CSV/JSON 同口径的摘要。统计从第一个 A/B/E 共同有效查询起排除前 5 秒，再以该窗首 5 秒均值为相对基准。趋势用逐秒中位数拟合，末段偏差对比统计窗首尾各 5 秒。完整原始记录保留启动、时间失效和尾部过程。
