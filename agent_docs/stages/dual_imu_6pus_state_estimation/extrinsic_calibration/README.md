# 双 IMU 两阶段运动学—惯性自标定

独立数学/离线程序与第一阶段原生 Parent 参考适配器。原 PID、UART、软件零位、保护和几何文件均保持不变。模型及可辨识性推导见 MODEL.md，实际执行状态与数值结果见 RESULTS.md。所有新数据在 `results/dual_imu_6pus_state_estimation/extrinsic_calibration/`，不覆盖旧 E0/M1。

**最新实测：`static_rx_batch_20261127_223120` 静态回归通过；`A_rx_batch_real_20261127_223300` 已执行完整100秒六自由度轨迹，随后final_hold约7.36秒因ID6超出本批20ms接收截止而故障退出。六轴Mode0/锚定/串口关闭全部确认，未重试。已得到外参候选与独立运动段验证，但杆臂标准差约15/15/35mm且对样条间隔敏感，尚不接受为完整标定。** 见 [RX_FIX_AND_STAGE_A_RESULTS_20261127.md](RX_FIX_AND_STAGE_A_RESULTS_20261127.md)。此前失败及原始数据保留，未改写历史报告。

## 2026-11-28 Stage B及完整ESKF

已按用户确认的有效Stage A结果作为固定锚，完成一次60秒Stage B真实采集（双IMU约200Hz，六轴50.08Hz，寄存器写0次），求解Base外参并导出`dual_imu_extrinsics_20261128_01.json`。完整21维已在E0/M1/Stage A/B运行，保留12维对照；软降权修复硬NIS门控导致的FK断供，但没有XYZ/速度全面改善。详细参数、运行命令和实际失败/改进见[STAGE_B_AND_ESKF21_RESULTS_20261128.md](STAGE_B_AND_ESKF21_RESULTS_20261128.md)。上文2026-11-27条目为历史状态，Stage A本轮未重估。

## 软件与已保存结果

依赖当前环境的 NumPy/SciPy/PyYAML/Matplotlib/pytest；ROS2 只在显式采集/原生运行入口使用，不安装新依赖。普通离线程序不访问串口。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
D="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/extrinsic_calibration"
R="$PWD/results/dual_imu_6pus_state_estimation/extrinsic_calibration"

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m pytest -q "$D/tests"
# 新输出目录必须不存在。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/validate.py" \
  --out "$R/synthetic_$(date +%Y%m%d_%H%M%S)"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/validate_pipeline.py" \
  --out "$R/synthetic_pipeline_$(date +%Y%m%d_%H%M%S)"

# 指向已有原始会话或包含 raw/<session>/ 的实验根目录。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/calibrate.py" \
  /absolute/path/to/session --stage A \
  --out "$R/A_fit_$(date +%Y%m%d_%H%M%S)" --knot-s .15 --stride 4
```

模块：common.py（坐标/原接口/信息矩阵），continuous.py（连续 SO(3) 轨迹），stage_a.py、stage_b.py（两阶段优化），prepare.py（真实逐轴时间/FK），calibrate.py（拟合/验证/CSV/图表），trajectory.py、design_information.py（轨迹/机械与参数灵敏度），synthetic.py、validate.py、validate_pipeline.py（独立已知真值），stage_a_native.py（原生参考适配器），stage_b_collect.py（未来只订阅入口）。

`tests/test_force_feedback_batch.py`覆盖完整批次、延迟/分包/跨窗口、错误帧、超时锁止与真实字节回放。`summarize_rx_run.py SESSION --out NEW_DIRECTORY --fit FIT_DIRECTORY`复现本次原生周期、写请求计数、实际轨迹与连续导数图。

`tests/test_startup_exit.py`覆盖首参考等待轮询和限定Mode0只读复核。`analyze_static_regression.py SESSION --out NEW_DIRECTORY`复现本次静态保持、启动时间线与性能分析。`stage_a_native.py --static-hold-seconds 5`只生成捕获起点的恒定参考，仍使用完整原生入模、PID和退出；显式`--hardware`仍会产生真实电机写入。本次静态回归已通过且100秒轨迹已执行；下列硬件命令保留使用说明，不表示自动重试本次故障。

`replay_hold_velocity.py SESSION... --out NEW_DIRECTORY`独立复现原80ms拟合/40ms滤波，并比较新增1s编码器单元速度区间；`tests/test_hold_velocity.py`含已知慢速、动态、突变、缺帧与三进程Mock。该区间只用于Stage A实验完成判断，不是PID速度或安全速度估计；亚刻度运动仍不可分辨。

`result.json` 保存拟合与留出残差、参数、标准差/相关性、data-only Fisher、时间语义和缺失项。`parameters` 是优化器数值候选，未辨识安装字段独立为 null；秩不足时完整 covariance=null。`fk_time_sources.json`、fk_continuous.npz 保留逐轴来源、插值、原 RX、扫描跨度和连续导数。正式原始输入保持原路径不变。`eskf_extrinsics_candidate.json` 的状态为 candidate，不能绕过 ESKF 对 measured 外参的要求，也不会自动写入任何配置。

## 第一阶段选定轨迹与原生入口

选定计划：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/stage_A_two_tone_plan_20261127/`。spec.json 是实际适配器输入，reference_prediction.csv 是名义预测，不给电机直接执行 CSV。

100 s：前后各 5 s 静止，各 8 s 五次幅值渐入/渐出。XYZ 幅值 ±[0.5,0.5,0.3] mm，f=[0.19,0.23,0.29] Hz。RPY 每轴总幅值上界 ±3°；每轴由 75% 主频+[25% 副频] 构成：主频 [0.17,0.37,0.53] Hz，副频 [0.71,0.83,0.97] Hz。不同相位，副相位再加 1.1 rad。使用两频降低杆臂/重力/常偏置的单频相关性；幅值权重和为 1，不越过声明上界。

现场确认基座刚性固定、上述组合姿态无球副/结构/线缆干涉且可人工急停后，显式命令才会接入硬件。当前源码缺少球副安装轴和绝对摆角限值，预测的连杆方向变化不能替代该确认。实际起点在原生owner ready后读取，工厂只作轻量既有IK边界检查；完整200Hz预测已预先离线执行，并在原生退出后按实际起点复算保存。不会在握手内计算Jacobians/写大CSV，不自动HOME。

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
# 此命令会启动唯一原生控制实例并产生真实运动；不是只读分析。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/stage_a_native.py" \
  --hardware --spec "$R/stage_A_two_tone_plan_20261127/spec.json" \
  --out "$R/A_real_$(date +%Y%m%d_%H%M%S)"
```

适配器复用 M1 的唯一 ROS IMU 来源/缺失驱动启动、串口占用检查、独立动态采集器、CheckedSource 和原生 `run(plan_factory=...)`。IMU 已有 publisher 时只订阅；没有才由旧入口确认对应端口空闲并启动唯一驱动。电机 UART 若占用则不另起实例。Parent → IK → Child PID/保护 → 原 UART。未调用世界姿态主动稳定，执行机械参考；每帧仍检查现有 IMU 新鲜度，100 ms 保护不变。性能记录默认开启。原生 initial/final hold、退出和故障处理保持原样，禁止绕过已有 final_hold 失败或修改阈值。

本轮末正常结束保持测得的起始参考，不自动 HOME；异常交给现有停止/恢复路径，禁止自行重试启动。采集在控制前启动，直到原生退出后再关闭本次创建的进程。真实电机写次数必须取这次 experiment_report.json，不能沿用离线/Mock 的 0。

真实数据结果出来后运行上面的 calibrate.py，再以 .12/.20/.25 s 等平滑间隔复核参数稳定性；这些是诊断对照，不按最低训练残差挑出“真值”。是否可作为下一阶段锚，应根据留出段误差、参数不确定度、实际激励及物理合理性核验。旧 M1 的诊断候选不能当作本次新六自由度标定完成。

## 第二阶段：只准备，不自动执行

先由操作者确认内部相对构型固定，关闭世界主动稳定，再手持运动。Mode0 不等于机械锁定；本采集器不进行模式切换、启动控制或建立机械固定。必须已有两路 IMU 和完整六轴反馈 publisher；不要重复打开 UART。先安排至少两个非共线、尽可能三轴转动，避免突然冲击和拉扯线缆。

```bash
# 未来人工启动：仅订阅已有三路 publisher，不发送运动命令。
python3 "$D/stage_b_collect.py" --ros-args \
  -p experiment:=CAL_B_rigid_pair -p data_source:=hardware \
  -p duration_s:=60.0 -p output_root:="$R/B_raw"
# A/result.json 必须已经人工核验，不能直接用历史 M1 的候选。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/calibrate.py" \
  /absolute/path/to/B/session --stage B --anchor /absolute/path/to/accepted/A/result.json \
  --out "$R/B_fit_$(date +%Y%m%d_%H%M%S)"
```

B 真实程序会报告内部 FK 变化并拒绝导出非刚体数据的有效变换。用 A 的 Platform bias 锚分离 Base bias，传播共享锚协方差；没有锚的相对-only 模式仅在 synthetic/库调用中演示，明确保持单端加计 bias 不可辨识。最终 `T_B_IB=T_B_P T_P_IP inv(T_IB_IP)`；设备采样时钟仍 unavailable，主机有效偏移不冒充设备时差。
