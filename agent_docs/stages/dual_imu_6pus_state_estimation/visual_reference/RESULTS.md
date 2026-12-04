# Intel 双刚体视觉参考 V1：实际验证结果（2026-11-26）

软件、模板、相机采集和离线重放已实现。**未完成真实双标记板位姿验证**：当前相机画面未见 AprilTag，两板实际尺寸/布局和机械外参尚未提供。不能报告真实 XYZ/RPY 静态噪声、重投影误差或遮挡恢复性能。有效帧为零时这些指标明确为 null。

## 实际硬件与环境

- SDK 实测 RealSense **D435I**，序列号 **346522075734**，固件 **5.15.1.55**，USB PID **8086:0b3a**。
- 当前 USB 类型 **2.1**，通过 Genesys hub；不是 USB3 工作状态。环境设备树保存在 `data/environment.json`。内核使用现有 uvcvideo；未安装/替换驱动、内核、udev。
- 原环境没有 pyrealsense2/rs-enumerate-devices；只在本阶段 `.venv` 安装 pyrealsense2 **2.59.2.11152**，复用 Ubuntu OpenCV **4.6.0**。
- 实际开启 **RGB 640×480，BGR8，30 fps**；未开启 depth/IMU。RGB fx=606.197、fy=605.678、ppx=331.742、ppy=239.675（此处四舍五入，精确值见会话 metadata.json）。畸变 Inverse Brown Conrady，五系数均为 0。
- SDK 共枚举 68 个 RGB/depth profiles，含不同像素格式；完整列表保存在 `data/device_inventory.json`。以下为当前 USB 连接下分辨率/FPS 的去重列表，不表示所有组合均能同时运行。

| Stream | 分辨率 | FPS |
|---|---|---|
| RGB | 424×240 | 6 / 15 / 30 / 60 |
| RGB | 640×480 | 6 / 15 / 30 |
| RGB | 1280×720 | 6 / 10 / 15 |
| RGB | 1920×1080 | 8 |
| Depth | 256×144 | 90 |
| Depth | 480×270 | 6 / 15 / 30 / 60 |
| Depth | 640×360 | 30 |
| Depth | 640×480 | 6 / 15 / 30 |
| Depth | 848×480 | 6 / 8 / 10 |
| Depth | 1280×720 | 6 |

## 真实相机采集

会话绝对路径：

`/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/visual_reference/data/static_20261126_173648_662547/`

| 指标 | 实测 |
|---|---:|
| 设定采集窗口 | 60 s |
| 首末接收时间覆盖 | 59.570354 s（启动等待首帧计入 60 s 窗口） |
| 原始 RGB / JSONL / CSV 条目 | 各 1787 帧 |
| Host 接收 FPS | 29.981356 |
| SDK camera timestamp FPS | 29.978083 |
| SDK 时间域 | timestamp_domain.global_time |
| Host 间隔 P50 / P95 / max | 33.354502 / 33.684923 / 34.199540 ms |
| 相机帧号缺口 / 重置 / 超时 | 0 / 0 / 0 |
| 写盘队列丢帧 / 异常 | 0 / 无 |
| 帧号缺口比例 | 0%（不证明曝光层绝无丢帧） |
| 检出 Base / Platform 的帧数 | 0 / 0 |
| 双板有效帧 / 检测失败帧 | 0 / 1787 |
| 机械有效帧 | 0 |
| 实物位置/姿态静态噪声、重投影 RMS | unavailable |
| 真实遮挡丢失/恢复 | 未验证（无初始检测，零转换次数不表示恢复通过） |
| 电机寄存器写入次数 | **0** |

原始 RGB 保存在 `rgb_lossless.avi`（FFV1 无损、无绘制覆盖），每帧接收时间、域、原始角点列表、板质量和 null 位姿在 `frames.jsonl`，摘要在 CSV。统计 `quality.json`，时序图 `quality.png`。从保存的视频完整离线重放 **1787 帧**，输出在相邻 `data/replay_static_20261126_173648_662547/`，重放 JSONL 与原始处理 JSONL 逐字相同。采集结束已关闭本次相机连接，无其他进程被停止，无机器人/电机/串口操作。

## 软件结果

`tests/test_visual.py`：**8 passed**。覆盖已知位姿、两板相对变换、实际解码角点顺序、双板 8 标签检测、部分遮挡、异常角点、全丢失和重新检测、Brown 畸变及不支持模型的明确失败、SE(3) 检查、配置 ID 验证、SVG、无损保存/逐帧重放、队列溢出计数、既有 VisualReference 适配。

`synthetic_eval.py` 生成可重复的纯合成角点实验：120 帧，每角点 0.15 px 高斯噪声，包含双标签可见、10 帧全丢失、异常角点阶段。110 帧有效；1 次丢失转换、1 次恢复转换。相对位置误差中位数 **0.00162105 m**、旋转误差中位数 **0.0114236 rad**。这是指定视角/几何/像素扰动下的软件结果，**不是相机或机器人实测精度**。现有结果在 `data/synthetic_v1/`；再次运行自动创建新的 synthetic 时间戳目录。`dual_board_render.png` 的两板 8 个标签全部由实际 OpenCV 解码器检出。

## 仍需人工测量和安装

1. 确认两板真实使用 ID；测量黑色外边长、板尺寸、所有标签中心坐标和旋转，记录打印缩放。模板的 40 mm /120 mm 只是设计示例。
2. 确认轻质刚性板、安装位置、支架稳定、镜头同时看清两板、曝光/照明足够；机器人保持静止，不需要驱动机器人。
3. 分别测量标记板到机械 Base、Platform 的固定 SE(3) 外参，按 README 方向配置；当前 null，不能填单位阵冒充标定结果。
4. 装板后再次运行 60 s 并分析，先验证 marker-relative；机械外参未完成时仍保持机械 validity=false。
5. 在静态条件下仅用遮挡板/手暂时遮住标签，恢复视线，验证真实检测丢失恢复；不要移动机构。
6. SDK global_time 与主机 monotonic 的映射、相机曝光时刻与 IMU/电机接收时间的关系仍需独立时间标定；本次没有同步 E0 或用视觉拟合任何参数。

原有 E0 数据、离线运动学基线、力控、UART 和机构配置全部未修改。不 commit、不 push。本任务新增文件全部在 visual_reference 阶段目录。
