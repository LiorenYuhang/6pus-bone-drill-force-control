# ESKF V1：离线相对状态估计

**2026-11-28已接入用户确认的Stage A固定锚和本次Stage B真机标定，完成E0/M1/Stage A/B完整21维离线回放，12维路径保留。** 统一入口`run_calibrated.py`加载两端旋转/杆臂/bias，并复用原模型。最新21维使用现有Student-t软降权，消除了硬门控在Stage B造成的米级发散；当前仍没有XYZ/速度全面优于CV+FK的结果。见[Stage B与21维实际结果](../extrinsic_calibration/STAGE_B_AND_ESKF21_RESULTS_20261128.md)。下文2026-11-27结果和未标定降级说明作为历史保留。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 agent_docs/stages/dual_imu_6pus_state_estimation/eskf_v1/run_calibrated.py \
  --extrinsics-json results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json \
  --stage-b results/dual_imu_6pus_state_estimation/extrinsic_calibration/B_rigid_real_20261128_01 --out NEW_OUTPUT
```

最终结果：`results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_02/`。state输出约200Hz为日志源时间，不是在线运行频率；有效主机偏移记录而未在因果入口偷偷回移时间戳。

本阶段代码不导入 ROS、不启动进程/驱动、不访问串口；不修改原生控制、几何、既有数据。依赖复用当前 Python 的 NumPy、SciPy、PyYAML、Matplotlib、pytest，无需构建 ROS 工作空间或连接相机。

## 运行

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
D="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/eskf_v1"
R="$PWD/results/dual_imu_6pus_state_estimation"

# 因果：两组已知外参合成场景、E0后30秒验证、旧M1和新M1全日志。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/run_all.py" \
  --out "$R/eskf_v1_repeat_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"

# 非因果离线插值，必须独立输出；不能作为在线性能证据。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$D/run_all.py" \
  --only e0 m1_regression --mode offline_linear \
  --out "$R/eskf_v1_noncausal_repeat_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m pytest -q "$D/tests"
```

输出目录必须不存在。完整真实数据回放检查使用本次 final/noncausal 结果目录；首次尚未生成这些结果时，对应 6 个 artifact 检查会 skip，其余数学与输入测试仍执行。本次交付实际跑完后要求全部执行，不能把 skip 当真实数据验证成功。

本次最终证据目录：

- `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/eskf_v1_20261127_final/`
- `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/eskf_v1_20261127_noncausal_v2/`

comparison.csv/JSON 为方法对照；initialization.json 为 E0 第一段 30 秒的偏置与样本统计；parameters.json 为固定模型先验；installation_diagnostic.json 为**未接受、未应用**的安装/时差候选诊断。

每个数据集下有 FK observations（包括逐轴来源/年龄/扫描跨度）、几何及输入元信息。每种方法输出：

- `states.csv`：200 Hz 源时间状态、发布计算时刻、姿态四元数、v/omega、质量及年龄。
- `states.npz`：dense p/q/v/omega、输出协方差、内部协方差、bias、源时刻及质量；全部协方差非对角项保留。`measurement_validity` 逐行保存 gB/gP/aB/aP 当前有效性及 FK 约束是否在 150 ms 内，不以“启用了某模块”替代观测有效性。
- `innovations.jsonl`：更新前创新、原始 NIS、接受/拒绝、鲁棒权重；不是独立精度。
- `metadata.json`、`metrics.json`：实际传播类型、有效模块、观测数量、性能、连续性与条件模型指标。
- 数据集目录中的 positions.png、velocity_rate_covariance.png、innovations.png：关键曲线。

## 2026-11-27六个方法与降级语义（历史未标定结果）

|方法|已知外参合成|当前真实数据|
|---|---|---|
|fk_only|FK 因果保持|同左，速度为后向差分诊断|
|cv_fk|12维几何/CV消融，不用 IMU|同左，防止把 CV 收益归给 IMU|
|platform_fk|21维单端惯性，假设 Base 固定|12维 Platform gyro 范数＋FK，固定基座范数假设|
|dual_fk|21维双端惯性，普通 Gaussian FK 更新|12维双 gyro 范数区间＋FK，不作鲁棒重权|
|dual_no_fk|首个 FK 仅初始化，之后纯双端惯性|UNAVAILABLE；不输出假的机械惯性轨迹|
|eskf_v1|21维双端惯性、时序协方差、NIS异常抑制|12维双 gyro 范数区间＋Student-t FK 更新|

两种 ESKF 的状态维数和意义分别记录。真实降级不启用 accel 传播、不使用候选 C、不使用厂家 quaternion 作独立观测；accel bias 为 unavailable。初版硬门限导致的真实失配记录保留于 v1；最终采用重尾更新，v2 为中间验证，final 增加 CV 消融和部分 IMU 传播测试。未宣称最终模型对所有指标更优。

## 库与接口

- `model.py`：State、Extrinsics、Noise、21维 F/G/H、传播、Joseph、SO(3)注入/重置、机械输出 Jacobian。
- `degraded.py`：可辨识的 12 维路径、坐标不变 gyro 范数区间、Student-t 更新。
- `data.py`：复用原 data_io、SixAxisAsynchronousAligner、FK/J，保留独立逐轴时刻。
- `calibration.py`：E0 分段统计及仅诊断的安装/时差拟合。
- `replay.py`：事件驱动、多速率、明确因果/非因果、原 UnifiedState 适配。
- `synthetic.py`：世界运动/安装/杆臂/传感器生成器、异步六轴、异常/缺测。
- `observability.py`：条件局部线性谱与 bias 回归的 rank/尺度/阈值。
- `evaluate.py`、`run_all.py`：统一真实数据回放、前验创新、消融和图表。
- `attach_validity.py`：为本阶段初次生成的 NPZ 补齐逐行有效性字段；不改变状态、协方差或原始日志。新回放直接保存这些字段，无需另行调用。

核心调用为 `EndpointESKF(State(...), Extrinsics(...), Noise(...))`；`predict(raw,dt)`、`predict_gyro_only(raw,dt)`、`update(p_fk,R_fk,cov)`、`output(raw)`。时间步必须 ≤25 ms；回放器自动分步。完整标定使用 `C_B_IB`、`C_P_IP` 从传感器到机械系，`l_B_m/l_P_m` 为机械系内敏感中心位置。

`extrinsics.template.json` 全为 null，状态 unavailable，会被拒绝启用完整模型。获得真实测量后另存配置、填写 status=measured，可传 `--extrinsics-json /absolute/path/measured.json`。这只是配置接口，不把声明本身当外部标定验证。

`replay.unified_at(np.load('states.npz'), index, metadata)` 返回旧 UnifiedState，布局不变：p、R、coordinate pdot、spatial omega、12×12 covariance、年龄和质量。完整模型的内部 21×21 协方差另存；FK-only 未知速度协方差不伪造为零。视觉仍沿用既有 VisualReference，T_BP=inv(T_CB)T_CP；未来只用于独立评分，不在本批数据上拟合。

## 使用限制

200 Hz 指日志源时间轴上的输出频率，不是 ROS 在线部署或硬实时认证。不同方法共享 FK，不独立评分其后验 FK 误差。CAD 几何、编码器零位/比例和时间代理均未因本算法变成实物标定。未来要启用机械原点的加计传播，首先需要安装旋转、两端杆臂、静态/动态偏置与时差校验；随后用组合运动提高可辨识性并引入独立视觉参照。
