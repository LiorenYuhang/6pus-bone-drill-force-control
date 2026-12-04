# 双刚体视觉参考 V1

独立相机程序，AprilTag **36h11** + 多标签联合 RGB PnP。未导入 ROS、电机驱动、串口或 RealSense IMU；视觉只作独立评价参考。所有本阶段代码、测试、模板和数据按本次任务要求保存在此目录，原有 E0、离线基线、机构和力控代码未改动。

## 环境和运行

当前复用 Ubuntu Python 3.12、OpenCV 4.6.0（含 aruco）、numpy、scipy、PyYAML、matplotlib、pytest，仅在本目录 `.venv` 增装 pyrealsense2 2.59.2.11152。已有环境可直接使用：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/visual_reference
PY="$PWD/.venv/bin/python"
"$PY" generate_boards.py --config config/boards_template.yaml --out boards
"$PY" -m pytest tests -q -o cache_dir="$PWD/.pytest_cache"
# 确认无其他相机程序占用；本命令只开启相机 RGB，默认不启用 depth。
"$PY" capture.py --serial 346522075734 --seconds 60 --config config/boards_template.yaml
# 使用刚生成的 data/static_... 绝对路径
"$PY" analyze.py data/static_20261126_173648_662547
"$PY" replay.py data/static_20261126_173648_662547 data/replay_NEW
"$PY" synthetic_eval.py
```

新环境如确有需要：`python3 -m venv --system-site-packages .venv`，再用 `.venv/bin/pip install -r requirements-camera.txt`。不升级系统、不安装内核或修改 udev。相机当前 USB 2.1：默认 RGB 640×480 BGR8 30 fps。其他分辨率用 `--width --height --fps` 指定，须在 `data/device_inventory.json` 实际枚举列表内；不保证所有流组合都能同时运行。`--depth` 可选开启 640×480 Z16 30 fps，SDK 对齐到 RGB，逐帧保存 16 位 PNG 和 depth_scale_m；完全不参与 PnP，未在本次真实采集启用或验证并行带宽。

## 配置标记板

`config/boards_template.yaml` 是**可调整示例，不是最终打印尺寸或实测机构几何**。示例每块 120×120 mm、黑色外边 40 mm，仅用于生成模板。Base IDs 0–3，Platform IDs 4–7。打印前按实际视距、平台承载及遮挡修改尺寸；以 100% 比例打印，测量黑色外边和中心位置后再设置 `geometry_measured: true`。保持白色安静区，建议轻质薄板刚性安装；不要直接把当前模板重量/尺寸当成已经适用的安装方案。

每块支持任意数量（至少配置 4 个）的唯一 ID，`center_m` 是板面坐标中的中心，`yaw_rad` 是印刷图样在板面内的旋转。SVG 物理尺寸单位 mm，精确矢量单元；预览为 `boards/base_template.svg` 和 `boards/platform_template.svg`。禁止浏览器“适应页面”后未经测量直接采用配置尺度。

## 坐标约定和机械外参

`T_AB` 将 **B 坐标转换到 A**，列向量，米。光学 Camera C：x 向右、y 向下、z 向前。标记板原点左上角，x 向右、y 向下，z 指入印刷平面（右手系）。标签角点顺序与当前 OpenCV 解码器一致：左上、右上、右下、左下；合成图像测试验证过实际解码顺序。

- `T_C_base_marker` / `T_C_platform_marker`：RGB PnP 的板坐标结果。
- `T_base_marker_platform_marker = inv(T_C_base_marker) @ T_C_platform_marker`。
- 独立配置 `T_base_marker_B`、`T_platform_marker_P`，分别将**机械坐标** B/P 转到对应标记板坐标；当前均 `null`。
- 外参实测后：`T_CB = T_C_base_marker @ T_base_marker_B`，`T_CP = T_C_platform_marker @ T_platform_marker_P`，`T_BP = inv(T_CB) @ T_CP`。

`marker_validity` 表示图像几何解有效；`marker_metric_calibrated` 表示板尺寸经过测量。机械 `validity` 仅在两板有效、尺寸测量完成、两组机械外参具备时为 true。未标定机械输出保持 null，绝不把板间位姿伪装为机械位姿。`core.to_baseline(record)` 可转为已有 `offline_kinematic_baseline/interfaces.py::VisualReference`；无需修改基线。未来按 host_monotonic_ns 对齐 E0；camera_timestamp 为 SDK 时间秒，timestamp_domain 原样记录，global_time 不代表已证明与 IMU/电机同步，不能直接相减当成传感延迟。

## 检测、质量与丢失

先保留所有解码 ID/原始角点，再按配置选板；RANSAC 排除角点异常，仅保留四角全部通过的标签，随后用 IPPE 比较平面候选，正深度检查，LM 精化。默认至少 2 个完整标签，RANSAC 3 px、精化 RMS ≤2 px、次优/最优平面候选误差比 ≥1.05；记录候选歧义比和参与解算标签。阈值是工程默认值，需未来真实装板数据调整。部分遮挡只使用当前帧剩余标签，缺测不沿用旧位姿。单标签可解但此版本默认主动拒绝，以避免弱约束。

从实际 RGB stream profile 读取 fx/fy/ppx/ppy、畸变模型和系数。当前 D435I RGB 为 Inverse Brown Conrady，五系数全部为零，可按针孔精确处理；非零普通 Brown 用 OpenCV 去畸变。其他非零畸变模型明确报错，不能直接套普通 Brown。当前不提供测量协方差或精度保证，重投影残差不是机械测量精度。

## 保存与重放

每次自动创建独立时间戳目录，拒绝覆盖。`metadata.json` 保存实际内参、相机、SDK、commit、配置路径、坐标约定；`config.yaml` 保存本次完整配置；`device_inventory.json` 保存固件、USB 及实际支持 profiles。

`frames.jsonl` 每条包含相机 frame_id、SDK camera_timestamp（秒）、timestamp_domain、接收 host_monotonic_ns、host_wall_time（Unix 秒）、所有解码角点、板 IDs/位姿、相对位姿、机械接口、reprojection_error、detection_quality 和 validity。`frames.csv` 是索引与关键指标的扁平摘要，完整旋转矩阵/角点以 JSONL 为准。

`rgb_lossless.avi` 是未加标注的原始 BGR 图像，以 FFV1 无损编码保存；raw_video_index 与 JSONL 一一对应。视频播放 FPS 仅为容器标称时间，**不能替代逐帧原始时间戳**。独立工作线程处理/写盘，90 帧有界队列；满时明确记录 queue_drops，不阻塞相机读取。相机 frame counter gap、重置、timeout、写盘异常独立记录，错误时返回非零；绝不默默切换有损保存。`replay.py` 逐帧重检测并核对视频/记录帧数，不访问相机，输出新目录。静态分析按有效帧给出位置样本标准差、相对平均旋转的 Log 标准差；无有效数据则 null，不输出假零噪声。

## V1 文件

- `core.py`：板几何、解码、畸变处理、多标签 PnP、SE(3)、已有接口适配。
- `capture.py`：真实设备枚举、RGB/可选 depth、时间戳与异步记录。
- `generate_boards.py`：参数化 SVG。
- `replay.py` / `analyze.py`：离线重放与真实统计/曲线。
- `synthetic_eval.py` / `tests/test_visual.py`：可复现实验与针对性测试。
- `RESULTS.md`：本次实际边界、数字和仍需人工测量项。

实现参考：[RealSense 投影与内参](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0)、[RealSense 畸变枚举](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_types.h)、[OpenCV PnP 定义](https://github.com/opencv/opencv/blob/5.x/modules/geometry/doc/solvePnP.markdown)。本地运行与测试使用 4.6 API，而非假定最新版 API。
