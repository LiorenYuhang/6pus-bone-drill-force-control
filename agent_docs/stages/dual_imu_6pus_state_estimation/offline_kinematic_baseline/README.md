# 离线运动学基线

直接读取已采集的 JSONL；不启动 ROS、不打开串口、不连接 D435i。保留 Antigravity 已有 SO(3)/解析雅可比/FK 包装，在同目录补齐时间对齐、真实数据入口与统一接口。所有运行产物进入新的 `results/.../offline_baseline/run_*`，不写入原始 E0 会话。

## 运行

使用已有 Ubuntu Python 依赖：NumPy、SciPy、PyYAML、Matplotlib、pytest。无需 source ROS 或构建工作空间。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/offline_kinematic_baseline
/usr/bin/python3 -m pytest -q test_offline_kinematics.py test_pipeline.py
/usr/bin/python3 run_baseline.py
```

默认输入为 E0-Pilot-01。可用 `--data <session>`、`--geometry <YAML>`、`--output <不存在的新目录>` 指定；禁止将输出放进原始会话。默认显式使用本 checkout 的 `6pus_geometry.yaml`，不受 ROS 安装路径或 `PUS6_GEOMETRY_CONFIG` 意外替换。没有改动几何参数。

## 库结构

| 文件 | 接口与职责 |
|---|---|
| `offline_kinematics.py` | 四元数/SO(3)、`DualImuAttitudeProcessor`、`Analytical6PusKinematicsBaseline`、静态样本统计；复用现有纯 Python FK |
| `alignment.py` | `SixAxisAsynchronousAligner.events()`、`.scan_centers()`、`.align(t,method=...)`；独立逐轴 RX、原步骤、来源 seq、可获得时间、年龄、包络、权重、原扫描跨度 |
| `data_io.py` | JSONL 读取及逐行问题；`ImuTimeline` 保留全部原事件、分别筛选三个通道；显式有界 SLERP，不越界补值 |
| `interfaces.py` | 规范 `UnifiedState`、`StateQuality`、`VisualReference`；旧 `KinematicStateFrame` 名称指向同一状态接口 |
| `run_baseline.py` | 真实数据分析、四组 FK 对照、噪声/协方差、构型与初值分析、CSV/JSONL/PNG |
| 两个 `test_*.py` | 已有数学用例及新增合成异步、缺测、单位、接口与视觉变换测试 |

调用示例：

```python
from data_io import load_jsonl
from alignment import SixAxisAsynchronousAligner
records, issues = load_jsonl('/absolute/session/joint_feedback.jsonl')
aligner = SixAxisAsynchronousAligner(records)
causal = aligner.align(query_ns, method='causal_zoh')
offline = aligner.align(query_ns, method='offline_linear')
# causal.is_valid 为 False 时不使用 q；offline.noncausal 明确为 True。
```

因果默认按 ROS 订阅者可获得时间筛选：`RX<=query` 且原消息 callback 时间 `<=query`。`knowledge='uart_event'` 专用于离线分析 owner 在逐轴 RX 时所能拥有的信息，不能声称 ROS 订阅者在包发布前已经得到了该轴数据。扫描中心是离线代表时间，晚到轴可产生负年龄；这不是同时采样。

## 原始字段与坐标

原始 JSONL 只读；无效 q 不变成单位四元数。gyro-only/accel-only 仍留在 `ImuTimeline.records` 和各自有效通道中。`raw_steps` 是 FK 转换原始依据：

`q_i = home_stroke_i + (raw_i-home_raw_i)*meters_per_step`。

当前 1000 steps 对应 q=50 mm；不使用 legacy `positions_meters` 再加偏置，因此不重复增加 25 mm。

右手系、列向量，`R_AB` 将 B 分量映射到 A。`R_IB_IP = R_WIB.T @ R_WIP` 是厂家融合四元数的传感器间旋转，前提是两设备世界参考可比较；尚未标定时不等同于机械 `R_BP`。厂家 q 与原始 gyro/specific force 分别统计。机械 FK 的输出为 `r_BP` 和 `R_BP`，内部采用 `Rz(yaw)Ry(pitch)Rx(roll)`。

主机 callback、逐轴 RX、ROS header 和设备采样时刻不同。设备 TID/采样时间当前 unavailable，不据 header 或 IMU 消息率推断硬件同步与时钟精度。

## 输出

- `axis_events.csv`：每轴独立 RX 事件，含源扫描跨度与 ROS 可获得时刻。
- `alignment_axis_event.csv`、`alignment_scan_center.csv`、`alignment_imu_causal_zoh.csv`、`alignment_imu_offline_linear.csv`：各方法原步骤/几何 q、年龄、左右时间、可获得时刻、来源 seq、有效性、FK 和条件数。
- `relative_attitude.csv`、`attitude_consistency.csv`：厂家 q 的时间对齐旋转、SO(3) Log、RPY，以及明确标为未标定的 FK 一致性诊断。
- `jacobian_configurations.csv`、`fk_multistart.csv`：原始/无量纲奇异值、条件数、编码器敏感性及不同初值结果。
- `static_noise.csv`、`imu_covariance.csv`、`encoder_covariance.csv`、`alignment_summary.csv`、`metrics.json`：ddof=1 样本统计；连续白噪声密度只给条件性换算，未做实际密度识别。
- `states_imu_causal_zoh.jsonl`：统一状态例子，含实际 offline publish 时刻；速度为保持 FK 的后向差分诊断，协方差未标定时为 null。
- PNG：双端 gyro/accel/姿态、相对姿态、串行扫描跨度、四方法 FK、方法差值和姿态一致性。

`UnifiedState` 质量枚举有 normal、initializing、missing_propagation、degraded、failed。当前未实现惯性传播或 ESKF，缺测时不会伪造传播结果。有效 FK 因几何未实物标定标为 degraded；开头缺足六轴为 initializing。`covariance=null` 不代表零噪声。完整接口约定见源码 docstring。

## D435i 参考接入

后续生产者用 RGB 与不同 ID 的 AprilTag 36h11 刚性板做两端 PnP，先应用 tag→机械体外参，再填 `VisualReference`。相机光学系 +x 右、+y 下、+z 前；`T_CB`、`T_CP` 分别将机械 B、P 点变换到相机 C，接口计算 `T_BP=inv(T_CB)@T_CP` 并拒绝不一致的显式结果。

记录 camera_timestamp（设备秒）、camera_clock、host_monotonic_ns、reprojection_error（RGB像素）、detection_quality（IDs/可见角点/遮挡/歧义）、validity 和 calibration_id。两端不能同时有效检测时 `validity=false,T_BP=null`。Depth 只辅助核查；D435i IMU 不进入当前估计链。未来视觉参考可以单独写 JSONL，**本入口不加载它进行 E0 拟合或融合**。

结果与边界见 [RESULTS.md](RESULTS.md)。
