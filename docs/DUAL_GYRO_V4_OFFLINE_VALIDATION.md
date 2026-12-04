# 6PUS Dual Gyro V4 离线验证

V4 将 FK 重锚改为连续的 SO(3) 校正，并在线估计相对航向锚的失配。在相同的历史 B 输入上，主扰动期间估计与原生 Platform 的 Yaw 差异 RMS 从 **0.461° 降至 0.143°**，重锚 Yaw 跳变量 P95 从 **0.127° 降至 0.002°**。停扰 5–30 s 仍有 **−0.548°** 的平均航向差异。合成试验中，固定编码器零点和 Base IMU 航向偏差注入后仍有明显残差。

三类结果独立解读。历史 B 重放比较相同运动下的两个估计器。历史真机 A/B 描述三次不同人工扰动下的实际闭环测量。合成仿真使用已知姿态比较估计误差。V4 位于独立目录，本轮纯离线，原始 Force、控制参数、历史数据和 V1/V2/V3 均保留。

## 1. 约 0.7° 差异的形成和传播

时间以历史 B 首个稳定控制请求为零点。下表差异采用 V3 差分方向，正值表示原生相对通道的 Yaw 高于 FK 锚。

| 时间或窗口 | 观测 |
| --- | --- |
| 首次有效查询 | 约 +0.052°。初始捕获与首个 FK 锚仅一轴差 1 步。 |
| 2–4 s | 约 +0.046°。六轴中位数为 967、985、1042、1017、1002、962 步。 |
| 4.873–6.103 s | 早期小动作。Yaw 差异的 1 s 中值在 5.74 s 首次持续 0.2 s 高于 +0.2°，在 7.12 s 达 +0.957°。编码器 3、4 轴多为正向，6 轴多为负向。 |
| 14.74 s | 首次达到 1 s 中值连续 2 s 高于 +0.6°。主扰动尚未开始。 |
| 60.653–70.703 s | 主扰动。相对锚残差随运动反复变化。 |
| 停扰后 5–30 s | V3 分解的 FK 锚 Yaw 项均值约 +0.691°；本次按同一时段比较原始锚与原生相对通道，反向差值为 −0.705°。新锚持续到达，六轴中位数为 953、973、1104、1048、1030、916 步。 |

原实现 `DualGyro.joint()` 每次接受 FK 后直接用新 `R_BP` 覆盖陀螺相对传播状态。因此短期传播能沿连续运动推进，每次重新锚定仍会把相近的航向差异带回估计。V3 顺序消融中，停扰 5–30 s 的完整融合与原生 Yaw 平均差约 0.70°，FK 替换项贡献约 0.69°。传播与 Base 替换对这个窗内的平均 Yaw 差异较小。Base 替换对 Pitch 仍有约 0.55° 的贡献，应单独解释。 [原估计器](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/feedback.py) · [V3 消融](DUAL_GYRO_FK_ANCHOR_ABLATION.md)

- **旋转与时间。** ROS 四元数为 `xyzw`。初始相对量用 `q0.inv() * q`。陀螺在各自机体坐标中作用于相对旋转两侧，`R_WP = R_WB R_BP`。V3 的输入、反馈解包与旋转闭合误差低于 5.3×10⁻¹⁴°。原生 IMU header 映射到主机单调时钟，按记录的采样括号插值用于评价；估计器只消费已经到达的事件。V3 施加 ±20 ms 扰动的晚恢复 Yaw 敏感性 P95 小于 0.024°，主扰动时可达约 0.57°。这些量支持排查软件乘积顺序及当前恢复窗的普通时间错位，外参和设备级共时精度仍有不确定性。
- **FK 和量化。** 使用运行模型的机械参考 `[1000] × 6`、行程参考 50 mm 和 25 μm/步。晚恢复中位点的 FK Yaw 局部导数为 `[+0.0693, −0.0709, +0.0702, −0.0699, +0.0704, −0.0691]°/步`。六轴各半步纯四舍五入的局部线性合成上界约 0.210°。约 0.69° 可由最小范数约 ±1.65 步的交替等效误差产生。该向量只说明灵敏度，现有数据未标定六轴零点偏差。
- **方向与历史。** 方向按最近 0.2 s 至少 2 步的运动符号归类。在完全相同的六轴位置上，双方向均有至少 3 个样本的重复单元，六轴分别为 1、1、9、0、0、2 个。第 3 轴相应差异中位数约 0.032°。主扰前和晚恢复没有同位重复，最近的锚向量最大轴差也有 55 步。负载与方向影响无法从几何、零点、回差和原生 IMU 航向拆开。
- **陀螺零偏。** 历史标定扣除后，V3 晚恢复的 Base、Platform z 速率中位数相差约 0.049°/s。对约 4 ms 单个锚间隔只对应约 0.0002°，对秒级独立传播则有影响。V4 在 B 的起始静止段更新陀螺偏置，保留低带宽 FK 航向约束。 [历史诊断 JSON](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/history/history_metrics.json)

可定位的原因是 **FK 相对姿态与原生相对 IMU 的差异经硬重锚持续注入反馈**。差异来自哪一个物理部件仍未辨识。原生 Platform 姿态也含航向误差，现有日志缺少独立姿态参考。

## 2. V4 修改

相对旋转保留原有双陀螺传播。设 `R_g` 为本次重锚前传播结果，`R_fk` 为编码器 FK，`bψ` 为在 Base z 轴上的估计航向失配。

1. 用 `R_c = Exp(−bψ e_z) R_fk` 修正锚。取 `Log(R_c R_g⁻¹)` 的 z 分量更新 `bψ`。更新系数为 `(1 − exp(−Δt/2 s)) · (s² / (s² + s₀²))`，其中 `s = ‖R_g ω_P − ω_B‖`，`s₀ = 2°/s`。较弱相对运动对偏移估计的影响较小。
2. 更新修正锚后，保留残差旋转向量的 x/y 校正，z 校正乘以 `1 − exp(−Δt/5 s)`，最后通过指数映射更新完整三轴相对旋转。非零时间间隔下 FK 仍约束航向。FK 平移和求解方式沿用原实现。
3. 重放在起始 2–4 s 使用两只 IMU 的原始陀螺中位数，从 4 s 起才应用。输入为陀螺、Base 四元数、原始编码器和对应时间戳。原生 Platform 四元数留作评价，未进入 V4 估计更新。5 s、2 s、2°/s 是本轮固定的候选参数；八种合成案例共用这组参数。

相对观测只提供 `R_fk` 与陀螺传播的失配。持续的 Base 航向偏差、初始时即存在的固定零点误差，以及弱激励下缓变几何误差仍可能保留。V4 类只接入本目录的离线入口。 [V4 估计器](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_v4/estimator.py)

## 3. 完全相同的历史 B 输入重放

使用历史 B 的 Base、Platform IMU、六轴反馈和记录查询时刻。序列排序按 IMU 收包时刻与编码器事件时刻，前后共 **5,954/5,954** 个有效查询。原版重放与记录估计的最大 SO(3) 差异约 **1.6×10⁻¹⁵°**。下表各轴为旋转向量在报告坐标中的分量。

| 指标 | 原版 | V4 |
| --- | ---: | ---: |
| 全程估计与原生 Platform 的 Roll/Pitch/Yaw 差异 RMS，° | 0.128 / 0.189 / 0.636 | 0.129 / 0.194 / 0.411 |
| 主扰动估计差异 RMS，° | 0.154 / 0.245 / 0.461 | 0.153 / 0.262 / 0.143 |
| 停扰 5–30 s 估计差异 RMS，° | 0.142 / 0.142 / 0.759 | 0.144 / 0.150 / 0.550 |
| 停扰 5–30 s 估计 Yaw 差异均值，° | −0.755 | −0.548 |
| 停扰 5–30 s 估计 Yaw 差异拟合斜率，°/s | +0.00394 | −0.00396 |
| 晚恢复原始 FK 锚相对 Yaw 差异 RMS，° | 0.711 | 0.711 |
| 晚恢复用于融合的 FK 锚相对 Yaw 差异 RMS，° | 0.711 | 0.539 |
| 重锚瞬时跳变 P95，SO(3) / Yaw，° | 0.134 / 0.127 | 0.047 / 0.002 |
| 估计内部误差首次满足恢复判据，s | 5.54 | 1.74 |
| 内部反馈相对参考的停扰后 30 s Roll/Pitch/Yaw RMS，° | 0.089 / 0.087 / 0.576 | 0.089 / 0.086 / 0.695 |
| 同一历史 B 原生 Platform 恢复时间，s | 16.82 | 16.82 |
| 同一历史 B 原生 Platform 停扰后 30 s Roll/Pitch/Yaw RMS，° | 0.154 / 0.201 / 0.937 | 0.154 / 0.201 / 0.937 |

V4 改善了动态 Yaw 差异与重锚连续性。绝对漂移斜率没有下降，晚恢复仍有偏差；内部反馈虽更早首次进入阈值，30 s Yaw RMS 和平方误差积分均升高（积分 9.76→14.22 °²·s）。回放的机械轨迹是已记录的 B 响应，所以闭环恢复的 V4 效果仍需独立观测。 [Yaw 过程图](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/history/yaw_anchor_before_after.png) · [逐查询重放 JSONL](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/history/paired_history_replay.jsonl)

## 4. 可控 6PUS 仿真

用现有 6PUS IK 生成指定刚体运动的真实支链行程，再由带测量误差的六轴异步编码器送入标称 FK。双 IMU 按约 200 Hz 生成，估计按 50 Hz 查询。主扰动为 5–13 s；前后估计器在每个案例共用 **2,193 个有效时刻**。真实姿态只在仿真环境可取。平台响应由仿真输入规定，用来比较估计器；模拟中未闭合 LADRC、驱动和机构动力学。

| 误差注入 | 主扰动 Yaw RMSE 原版→V4，° | 停扰后 5–30 s Yaw RMSE 原版→V4，° | 重锚 SO(3) 跳变 P95 原版→V4，° |
| --- | ---: | ---: | ---: |
| 标称 | 0.035→0.008 | 0.0559→0.0065 | 0.0438→0.0161 |
| 连杆 +0.4 mm，局部锚点 +0.5/−0.35 mm | 0.218→0.239 | 0.2150→0.2501 | 0.0454→0.0157 |
| 编码器零点 +2/−2/+1/−2/+2/−1 步 | 0.693→0.691 | 0.7004→0.6913 | 0.0439→0.0160 |
| ±2 步回差模型 | 0.258→0.034 | 0.1576→0.1693 | 0.0437→0.0159 |
| Base 四元数航向渐变 +0.8° | 0.654→0.651 | 0.8066→0.7986 | 0.0438→0.0161 |
| Platform 实际取样落后标记时间 14 ms | 0.035→0.008 | 0.0559→0.0065 | 0.0437→0.0162 |
| Base/Platform 陀螺 z 偏置 +0.10/+0.15°/s | 0.035→0.078 | 0.0559→0.0661 | 0.0441→0.0161 |
| 全部组合 | 1.202→1.150 | 1.3292→1.3294 | 0.0456→0.0156 |

重锚连续性对本轮八种模型都改善。动态回差案例与标称案例的 Yaw 误差改善最明显。几何案例的动态和晚恢复误差升高，固定零点、Base 航向偏差和组合注入保留较大残差。14 ms 案例只代表本轮缓变轨迹。 [仿真程序](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_v4/run_simulation.py) · [仿真指标](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/simulation/simulation_metrics.json) · [仿真图](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/simulation/synthetic_robustness.png)

## 5. 三次历史真机试验的探索性评价

输入用原生 Base IMU，输出用原生 Platform IMU。控制反馈在两次 A 是原生 Platform，在历史 B 是原版 Dual Gyro。三个试次均保留。本节 RMS 使用 Roll/Pitch/Yaw 顺序。

| 试次 | 扰动时长，s | Base 角度 RMS / 峰值，° | Base 角速率 RMS / 峰值，°/s |
| --- | ---: | --- | --- |
| 原 A | 6.66 | 3.33 / 2.95 / 3.89；9.15 / 9.66 / 12.24 | 5.70 / 6.51 / 10.00；15.96 / 19.51 / 33.79 |
| 重做 A | 10.81 | 4.10 / 3.71 / 7.68；11.25 / 12.67 / 24.21 | 5.31 / 6.72 / 9.73；17.14 / 26.65 / 30.10 |
| B | 10.05 | 4.95 / 3.93 / 6.32；12.02 / 11.42 / 21.75 | 5.52 / 5.67 / 11.11；17.71 / 17.56 / 48.00 |

### 共同有效频响

两套陀螺扣除静态偏置后转到同一世界坐标，沿用 V1/V2 抗混叠处理和时间戳规则。对世界系角速度使用 50 Hz、2 s Hann 和 50% 重叠 Welch，候选 0.5–5 Hz，频率间隔 0.5 Hz。保留输入谱、复互谱、H1 主值相位及有效标记。每轴 H1 为 `S_YX / S_XX`，平方相干为 `|S_YX|²/(S_XX S_YY)`。输入须超过静段噪声十倍与带内峰值 1% 两者中的较高值，相干至少 0.6，同轴估计至少 5 段。

标准化增益使用共同有效点上的同一参考输入 PSD，每频点按各参与试次的 Base PSD 等权平均。结果为 `sqrt(Σ |H1|² S_ref / Σ S_ref)`。试次配对需要单独报告，因为其共同支持和参考谱不同。

| 三试次共同有效 | 原 A | 重做 A | B | B 相对两次 A |
| --- | ---: | ---: | ---: | --- |
| Roll，1.5、2、2.5、3 Hz | 0.992 | 1.071 | 1.147 | +15.6% / +1.26 dB；+7.1% / +0.59 dB |
| Pitch，0.5、1、1.5、2 Hz | 0.936 | 0.764 | 0.681 | −27.2% / −2.76 dB；−10.8% / −0.99 dB |
| Yaw，只有 0.5 Hz | 1.088 | 0.663 | 0.840 | 单点，未形成频带汇总 |

Pitch 的优势集中在 0.5 和 1.0 Hz，两次 A 的 H1 均高于 B。2 Hz 的 Pitch 则为 B 更高。Roll 共同有效带的标准化增益升高，3 Hz 原 A、重做 A、B 的相位分别约 −7.7°、22.2°、35.8°。人工组合输入和闭环耦合都可能影响同轴 H1，相位变化不能据此归为固定时延。Yaw 在共同 0.5 Hz 位于两次 A 之间。三个试次合起来缺少完整的 Yaw 频点支持，未给出完整三轴优劣分数。 [共同 H1 幅值与相位图](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/manual_ab/common_h1_gain_phase.png) · [V2 动态分析](FORMAL_AB_MANUAL_DISTURBANCE_V2_ROOT_CAUSE.md)

MIMO 用 `H = S_YX S_XX⁻¹`，要求至少 6 个 Welch 段、全秩且最小特征值通过激励下限、条件数 ≤100、所有输出的多重平方相干 ≥0.6。原 A 只有 5 段，因此三试次无共同可辨识矩阵。重做 A 与 B 仅在 0.5、1.5 Hz 共同可辨识，条件数分别为 5.7/7.5、6.9/2.7。用相同对角参考谱 `S_ref` 和输出谱 `H S_ref Hᴴ`，两点综合增益为 0.782→0.831（约 +6.2%，+0.53 dB）。1.5 Hz 两条输入到 Yaw 的交叉通道减弱，Yaw→Roll 增强；2–3 Hz 缺少公共矩阵，无法归因 Roll 退化到某条耦合路径。

以窗口 Base 角速率向量 RMS <5、5–15、≥15°/s 和窗口有无绝对力限幅分层，稳态控制记录的绝对力目标限幅周期均为 0。LADRC 输出限幅周期分别为 117/4001、229/6001、135/6001。窗口层面只有重做 A/B 的 5–15°/s、无力指令限幅层存在共同支持，限于 Roll 和 Pitch，且多数窗口含 LADRC 限幅。重叠段和三次探索性试验不足以估计幅值或饱和的独立效应。 [三试次指标、复互谱和条件数 JSON](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/manual_ab/system_metrics.json)

### 共同评价通道的恢复

以实际扰动停止时刻起算，取 SO(3) 姿态误差范数 ≤0.5° 连续 1 s 的首次进入时刻。恢复积分统一用停扰后 0–30 s；归一化曲线以各试次主扰动 Base 角度向量 RMS 为分母。JSON 同时保留三轴绝对误差积分与平方积分。原 RMS、峰值和频带功率仍可在 V1/V2 中交叉核对。

| 历史试次 | 恢复，s | 30 s Roll/Pitch/Yaw RMS，° | SO(3) 误差积分，°·s | 归一化 SO(3) 积分，s |
| --- | ---: | --- | ---: | ---: |
| 原 A | 5.28 | 0.058 / 0.082 / 0.522 | 12.43 | 2.10 |
| 重做 A | 1.90 | 0.098 / 0.187 / 0.311 | 7.54 | 0.80 |
| B | 16.82 | 0.154 / 0.201 / 0.937 | 23.74 | 2.66 |

B 的停扰长尾在绝对曲线和归一化曲线上都可见。恢复窗去均值低频功率在 V2 中介于两次 A 之间；B 的持续 Yaw 均值偏差会拖长恢复，而去均值的频带功率不会直接计入均值。 [绝对和归一化恢复曲线](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/dual_gyro_v4/manual_ab/native_recovery_normalized.png)

## 6. 复算和剩余问题

三套离线程序均完成，输出记录的硬件写入为 0。定向检查覆盖零残差时的旋转保持、0.7° 航向创新的符号与连续性，以及改变原生 Platform 四元数后估计结果保持一致。历史复现比对和仿真共同样本数见上。程序要求新输出目录，便于保留本次与历史结果。

```bash
core=agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback
v4=agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_v4
root=results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408
export PYTHONPATH="$core:$v4:bone_ws/src/pus6_force_control:bone_ws/src/pus6_kinematics:bone_ws/src/pus6_motor_driver:bone_ws/src/pus6_state_estimation"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
python3 "$v4/run_history.py" --v2 "$root/manual_disturbance_v2/metrics.json" --ablation "$root/manual_disturbance_v2_fk_anchor_ablation/metrics.json" --out "$root/dual_gyro_v4_recompute/history"
python3 "$v4/run_simulation.py" --calibration results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json --geometry bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml --out "$root/dual_gyro_v4_recompute/simulation"
python3 "$v4/evaluate_manual_ab.py" --v1 "$root/manual_disturbance_v1/metrics.json" --v2 "$root/manual_disturbance_v2/metrics.json" --out "$root/dual_gyro_v4_recompute/manual_ab"
```

真机源记录为 [原 A](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/A_formal_20261203T133319Z) · [重做 A](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/A_retry_20261203T135723Z) · [B](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/B_retry_20261203T134353Z)。原评价为 [V1](FORMAL_AB_MANUAL_DISTURBANCE_EVALUATION.md) · [V2](FORMAL_AB_MANUAL_DISTURBANCE_V2_ROOT_CAUSE.md) · [V3](DUAL_GYRO_FK_ANCHOR_ABLATION.md)。

仍待辨识的是绝对航向误差的归属。最小补充观测是在同一六轴目标和负载下从两个方向回到同一机械姿态，记录同步的两刚体外部姿态、双 IMU 和六轴编码器。方向差可检验回差，跨姿态可重复的 FK 残差可用于区分几何与零点，同姿态的 IMU 航向变化可由外部参考检查。V4 的闭环恢复和人工扰动的统计差异需要各自的独立真机数据。
