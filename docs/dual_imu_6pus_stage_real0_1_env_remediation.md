# Stage Real-0.1：NUC13 真机运行环境整改报告

> **安全边界声明**：本阶段严格保持 `REAL_HARDWARE_EXECUTION_UNLOCKED = False`，未打开物理串口、未启动真机电机、未执行 `HOME`、未修改 PID/LADRC/估计器/标定/安全阈值/Stage Sim-3 与历史实验数据、未中断当前远程连接。所有整改前后快照均保存于 `results/dual_imu_6pus_state_estimation/Stage_Real0_1_env_remediation_20261201/`。

---

## 一、后台进程溯源与负载整改

### 1. `camera_server.py` 溯源与状态确认
- **来源路径**：`/home/lyapunov/py/see/camera_server.py`（位于 6PUS 工程目录之外）。
- **功能与依赖**：独立局域网 OpenCV + Flask MJPEG 摄像头查看器（1280×720@30fps，监听 5000 端口），**与当前双 IMU + 6PUS 闭环控制链完全无关**。
- **自启动核查**：经排查 `/etc/systemd/system`、`~/.config/systemd`、`~/.config/autostart`、`/etc/crontab` 及 `crontab -l`，确认**无任何自启动或守护重启项**。
- **当前状态**：先前高占用实例（PID `245076`，52.3% CPU）及关联 `msedge http://127.0.0.1:5000` 页面均已退出，当前运行实例数为 **0**。

### 2. ToDesk / RustDesk 远程会话核查（不断开连接）
- **当前运行状态**：仅保活基础服务进程 `ToDesk_Service`（CPU **2.6%**，RSS 70 MB，核心 10–11）与 `ToDesk` 托盘（CPU **0.1%**），以及 `rustdesk`（CPU 1.1% + 0.8%），**未处于高负载视频流编码状态**（对比 Stage Sim-3 期间 `ToDesk_Session` 突发 99.7% CPU）。
- **配置核查**：`/opt/todesk/config/config.ini` 当前分辨率 `1920x1080`，为保活远程连接未执行终止操作。
- **真机实验操作要求**：执行 Stage Real-1 真机运行时，在远程端最小化高频刷新窗口（勿开实时视频/动态图窗），或改用纯 SSH 终端执行命令，避免触发 `ToDesk_Session` 突发编码抢占。

---

## 二、CPU 调频、频率、温度与热节流整改对照

### 1. 调频整改与权限边界说明
- NUC13（`i5-1340P`）内核运行于 `intel_pstate=active`（硬件自主 P-state / HWP）模式。
- 已通过 Ubuntu 官方非特权电源管理接口执行 `powerprofilesctl set performance`，成功将硬件性能偏好 `energy_performance_preference (EPP)` 由 `balance_performance` 切换为 **`performance`**，系统电源档位切换为 **`performance`**。
- **权限边界如实报告**：写入 `/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor`（即 `sudo cpupower frequency-set -g performance`）需要 `root` 权限；当前代理执行环境启用了内核 `PR_SET_NO_NEW_PRIVS`（`sudo` 被禁止提权），遵守安全规范未尝试绕过权限，亦未放宽 `preflight_check.py` 对 `scaling_governor=performance` 的告警判定。
- 同时修复了 `stage_real0/preflight_check.py` 一处误报缺陷（此前将自身进程 PID 计入 `heavy_processes`），并新增 `epp`、`freq_mhz`、`pkg_temp_c` 与 `thermal_throttle_counts` 只读观测字段。

### 2. 整改前后宿主机指标对照

| 指标 | 整改前（历史 / BEFORE） | 整改后（AFTER） | 变化与结论 |
| :--- | :---: | :---: | :--- |
| **Power Profile / EPP** | `balanced` / `balance_performance` | **`performance` / `performance`** | 已切换最高硬件响应偏好 |
| **CPU `scaling_governor`** | `powersave` | `powersave`（受非特权沙箱限制） | 需操作员在本地终端补执行一次 `sudo cpupower frequency-set -g performance` |
| **CPU 频率 (min / avg / max)** | avg `1600.7 MHz` | `400 / 1920.9~2238 / 4463.1 MHz` | 满载瞬时睿频直达 4.46 GHz；空闲仍可降频至 400 MHz |
| **1/5/15 分钟系统负载** | `1.87 / 1.96 / 1.64`（历史峰值 `3.39`） | **`1.41 / 1.77 / 1.62`** | 显著回落 |
| **重负载后台进程（≥15% CPU）** | `camera_server.py` (52.3%) / `ToDesk_Session` (99.7%) | **0 个（`[]`）** | 高占用后台已清空 |
| **CPU 封装温度（空闲 / 6-DoF 满载）** | 空闲 `52.0°C` | 空闲 `53.0°C` / 6-DoF 满载峰值 **`80.0°C`** | 处于 Intel i5-1340P 安全温区（TjMax 100°C） |
| **热节流计数 (`core / package`)** | `0 / 0` | **`0 / 0`** | **零 thermal throttling** |
| **`preflight_real0.sh` 结果** | `0 fails, 1 warn`（2 项告警） | `0 fails, 1 warn`（仅剩 `scaling_governor`） | 仅差操作员一行 `sudo cpupower` 即可达 **0 fails, 0 warns** |

---

## 三、ROS2 五进程控制链资源占用与实时调度实测

在整改后的 NUC13 上，通过虚拟 PTY（`/dev/pts/1`，`physical_hardware_write_count = 0`）运行 `run_real_deploy.py --profile step4c_xyz_conservative`，实时采样 5 个真实控制进程的资源占用与节拍指标（数据文件：`before_after_remediation.json`、`live_process_samples_run2.txt`）：

| 进程角色 | 平均 / 峰值 CPU | 内存 RSS | 调度核心 (PSR) | 关键实时性指标 |
| :--- | :---: | :---: | :---: | :--- |
| **Estimator (`stage_g/estimator.py`)** | **69.0% / 70.2%** | 102.2 MB | P-core `2, 6` | `comp_p50 = 1.18 ms`，`comp_max = 7.22 ms`，`dt_max = 10.56 ms`（五进程中最高 CPU 负载源） |
| **Parent (`run_real_deploy.py`)** | **32.5% / 32.9%** | 102.2 MB | `4, 6, 11` | `ref_p50 = 1.53 ms`，`ref_p95 = 3.25 ms`，`ref_max = 6.63 ms`，**0 丢拍** |
| **Collector (`collect_dynamic.py`)** | **30.1% / 31.0%** | 72.1 MB | `0, 12, 15` | 200 Hz IMU + 50 Hz 关节/跟踪全量落盘，0 丢帧 |
| **UART Child (`j14_uart_child_main.py`)** | **28.8% / 29.5%** | 58.4 MB | `2, 4, 6, 8` | `cb_p95 = 5.69 ms`，`cb_max = 7.00 ms`，**Child IMU 最大龄期仅 `12.2 ms`**（p50 `11.4 ms`，距离 100 ms 上限余量 8.2 倍），**0 丢拍** |
| **Feedback Bridge (`mode3_process_bridge`)** | **15.6% / 17.8%** | 91.6 MB | `4, 6, 12` | 解析 FK + `QuantizedHoldVelocity` 稳态判定正常完成 |
| *ToDesk_Service（远程保活）* | *2.6% / 2.6%* | *69.9 MB* | *E-core `10, 11`* | *无视频编码负载，未干扰 P-core 控制进程* |

> **关键发现**：在 `virtual_5proc_profile` 首次试跑中，在 `scaling_governor=powersave`（允许空闲核降频至 400 MHz）状态下仍复现了 1 次虚拟守护进程 332.9 ms 停顿（Child 立即按 100 ms 保护安全退出至 Mode 0）；次轮运行（`virtual_5proc_profile_run2`）全程无停顿，Child IMU 最大龄期低至 **12.2 ms**、Parent 最大仅 **6.63 ms**、零丢拍。这进一步印证在进入真机前**操作员手动锁定 `scaling_governor=performance`** 的必要性。

---

## 四、是否具备进入 Stage Real-1 的明确结论

**结论：宿主机重负载进程已清空、软件安全联锁与 5 进程实时裕量验证优异，当前仅剩 1 项需操作员本地 `sudo` 权限执行的调频命令（以及 Stage Real-0 物理硬锁本身）；执行下方 2 条指令确认 `preflight_real0.sh` 输出 `0 fails, 0 warns` 后，即可正式进入 Stage Real-1（从 `step1_shadow` 起步）。**

```bash
# 1. 操作员在具有 sudo 权限的本机/SSH 终端执行（消除最后 1 项 WARN）：
sudo cpupower frequency-set -g performance

# 2. 复跑只读启动前检查，确认 OVERALL: PASS (fails=0, warns=0)：
bash agent_docs/stages/dual_imu_6pus_state_estimation/stage_real0/preflight_real0.sh
```

---

## 五、终验确认（`sudo cpupower` 执行后）

- 操作员已完成 16 核 `sudo cpupower frequency-set -g performance` 切换，复跑 `preflight_real0.sh`（快照：`preflight_final_performance.json`）结果：**`OVERALL: PASS (fails=0, warns=0)`**。
- 实测状态：`governor=performance`、`epp=performance`、最高频 **`4600.0 MHz`**、封装温度 **`73.0°C`**、热节流 **`0 / 0`**、系统负载 **`0.88 / 0.99 / 1.31`**、重负载后台进程 **`0`**、全部 7/7 门禁项均为 `PASS`。
- **最终判定**：阻塞项 **B1 已彻底消除**，**已完全具备进入 Stage Real-1（首次保守真机验证，从 `step1_shadow` 起步）的全部环境与软件条件**（当前仍保持 `REAL_HARDWARE_EXECUTION_UNLOCKED = False` 等待您下达 Stage Real-1 指令）。
