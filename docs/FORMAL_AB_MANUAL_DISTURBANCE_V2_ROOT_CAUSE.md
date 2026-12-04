# 6PUS Dual Gyro 人工扰动评价 V2 与原因分析

V2 分别报告正式原 A、重做 A 和正式 B。三个试次使用同一原生 Platform IMU 评价通道，以及 V1 冻结的 50 Hz 网格、Welch 窗、0.5–5 Hz 候选带和筛选规则。本轮完全离线，电机控制写入数为 **0**。

| 试次 | 实测主扰动，稳定阶段起算 | 整体归一化 SO(3) 增益 | 原生姿态恢复时间 |
| --- | --- | ---: | ---: |
| 原 A，`A_formal_20261203T133319Z` | 38.071–44.731 s | 0.641 | 5.28 s |
| 重做 A，`A_retry_20261203T135723Z` | 47.651–58.461 s | 0.363 | 1.90 s |
| B，`B_retry_20261203T134353Z` | 60.653–70.703 s | 0.432 | 16.82 s |

V2 复用 V1 检出的主扰动段，独立复算三个试次的原生陀螺谱矩阵。自谱、平方相干性及有效 Welch 段数与 V1 一致。B 在 4.873–6.103 s 的附加运动仍作为单独事件保留。低相干、弱激励的候选点写入 JSON，主结论只采用共同有效点。原 A 与重做 A 的结果不同，B 的总体时域增益处于两者之间。

## 1. H1 动态增益和相位

互谱采用 `S_YX(i,j)=E[Y_i conj(X_j)]`，行是 Platform，列是 Base，`H1_i=S_YX(i,i)/S_XX(i,i)`。JSON 保留复互谱、同轴 H1 幅值和主值相位，并保存九对输入输出的平方相干性。单输入 H1 包含其余轴与输入相关时的响应贡献。尤其在手施扰动及闭环 Base 前馈下，相位不能直接换算成一个物理延迟。 [SciPy 互谱约定](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.csd.html) · [SciPy 平方相干性](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.coherence.html)

下表只列 **三个试次共同有效**的点，数值为幅值与主值相位。

| 轴、频率 | 原 A | 重做 A | B |
| --- | ---: | ---: | ---: |
| Roll 1.5 Hz | 0.998 ∠ 25.2° | 1.027 ∠ 19.4° | 0.961 ∠ 28.6° |
| Roll 2.0 Hz | 0.876 ∠ 27.6° | 1.068 ∠ 17.1° | 1.192 ∠ 16.7° |
| Roll 2.5 Hz | 1.144 ∠ 11.1° | 1.133 ∠ 12.3° | 1.213 ∠ 21.6° |
| Roll 3.0 Hz | 1.151 ∠ −7.7° | 1.191 ∠ 22.2° | 1.608 ∠ 35.8° |
| Pitch 0.5 Hz | 0.886 ∠ 81.6° | 0.651 ∠ 95.7° | 0.590 ∠ 96.3° |
| Pitch 1.0 Hz | 1.015 ∠ 65.4° | 0.861 ∠ 78.0° | 0.664 ∠ 68.8° |
| Pitch 1.5 Hz | 0.872 ∠ 21.5° | 1.006 ∠ 13.9° | 0.960 ∠ 39.0° |
| Pitch 2.0 Hz | 1.121 ∠ 35.1° | 1.052 ∠ 18.9° | 1.133 ∠ 34.0° |
| Yaw 0.5 Hz | 1.088 ∠ 39.8° | 0.663 ∠ 86.7° | 0.840 ∠ 70.5° |

- **Roll** 在 1.5 Hz 略低于两次 A，2.0、2.5、3.0 Hz 均高于两次 A。3.5、4.0 Hz 仅 B 与重做 A 共同有效，B 也较高。
- **Pitch** 在 0.5、1.0 Hz 低于两次 A。1.5 Hz 介于两次 A 之间，2.0 Hz 高于两次 A。2.5、3.5、4.0 Hz 仅 B 与重做 A 共同有效，B 较高。
- **Yaw** 在三组共同有效的 0.5 Hz 介于两次 A 之间。1.0 Hz 仅 B 与原 A 共同有效（1.059 对 1.100），重做 A 在该点相干不足。现有数据无法支持 Yaw 一致改善。

MIMO 保留 V1 的特征值、条件数、段数和输出多重相干筛选。原 A 仅 5 个扰动 Welch 段，未达到 MIMO 的 6 段下限，原 A 与 B 无共同可辨识矩阵。重做 A 与 B 仅 **0.5、1.5 Hz** 有共同可辨识点。1.5 Hz 时，Base Roll→Platform Yaw 幅值约 0.99→0.65，Pitch→Yaw 约 0.96→0.68，Yaw→Roll 约 0.16→0.26。2–3 Hz 没有共同 MIMO 支持，无法把该段 Roll 退化分给某一交叉通道。

## 2. Roll 退化原因

3 Hz 的 Base Roll 输入 PSD 原 A、重做 A、B 分别为 **0.553、0.980、0.428 (°/s)²/Hz**，输出 PSD 分别为 **0.909、1.693、1.353 (°/s)²/Hz**。B 的输出绝对功率低于重做 A，同时输入更弱，因此归一化后 H1 仍较大。三组该点相干性约 0.81、0.82、0.82。

- 三次主扰动的 Roll LADRC 饱和次数均为 **0**。B Roll 角命令及重建 Base 前馈的 RMS 都约 **5.007°**，实际前馈与同一时刻原生 Base 计算的前馈相差约 **0.125° RMS**。差异存在，现有数据不足以把该段增益变化单独归因于前馈。
- B 的命令到 FK 局部 Roll 相干性在 2、2.5、3 Hz 约为 **0.46、0.39、0.45**。测得响应与不同三轴激励谱、交叉轴耦合及工作点下的跟踪动态均相容。该通道位于闭环内，这些点不能证明内环带宽下降。3 Hz 的 H1 相位从原 A −7.7°、重做 A +22.2° 到 B +35.8°，也不足以拟合一个统一的附加纯延迟。
- 因此目前确认的是 **Roll 的 2–3 Hz 退化现象**。最可能涉及不同输入方向与机构跟踪动态的组合，具体分量仍不可辨识。没有证据支持优先调高 Roll 增益或放宽限幅。

## 3. 恢复和低频误差的路径分解

用录得的原始 IMU 与编码器事件按主机单调时标重放既有 Dual Gyro。**5,954 次**估计查询均重现了锚点序号与姿态，最大旋转差约 **1.64×10⁻¹⁵°**。这是 Parent 的独立计算次数，Child 可在多个周期消费同一参考。诊断用原生双 q 的双侧 Slerp 对齐查询时刻，不将这段离线插值当作实时控制。

在相同的 0.5°、连续 1 s 口径下，B 的融合输入在停扰后 **5.54 s** 达到恢复条件，而原生 Platform 需要 **16.82 s**。停扰后 5–30 s，命令与 FK 重建的 Yaw 误差均值约 **0.003°**、RMS 约 **0.20°**。融合信号接近参考，FK 的平均跟踪良好，原生 Platform 仍记录了持续 Yaw 偏差。

从原生 Base 和 Platform 出发，在**同一条录得轨迹上**依次替换相对 FK 锚、相对陀螺推进及实际 B Base 估计。每次重算 `Log(R0 R_WPᵀ)`，三个误差差值按轴相加，逐样本还原融合减原生误差。这个分解不修改实际闭环状态。

| B 停扰后 0–30 s 的 Yaw | 平均值，° |
| --- | ---: |
| 原生 Platform 世界误差 | −0.739 |
| 融合 Platform 世界误差 | +0.024 |
| 融合减原生 | +0.763 |
| 原生相对姿态换为 FK 锚的贡献 | +0.700 |
| FK 锚换成陀螺推进后相对姿态的贡献 | +0.0002 |
| 原生 Base 换为 B Base 估计的贡献 | +0.063 |

**Yaw 恢复慢的最可能原因是 FK 锚定的相对姿态与原生双 IMU 相对姿态之间的低频偏差。** 该偏差在重锚时反复进入反馈。其物理来源可能含 FK 几何或负载偏差、IMU 安装误差和原生航向漂移，缺少独立姿态真值，无法裁定绝对误差归属。短期陀螺推进对恢复窗平均偏差贡献很小。Base 估计替换对恢复段 **Pitch** 误差还有约 **+0.55°** 的均值贡献，应与 Yaw 锚点偏差分别处理。

| 原生姿态误差低于 0.5 Hz 的功率 | 原 A，Roll / Pitch / Yaw deg² | 重做 A，Roll / Pitch / Yaw deg² | B，Roll / Pitch / Yaw deg² |
| --- | --- | --- | --- |
| 各自完整扰动段 | 0.945 / 1.826 / 0.793 | 0.781 / 2.524 / 3.437 | 0.625 / 3.040 / 1.427 |
| 停扰后共同 30 s | 0.00089 / 0.00263 / 0.01911 | 0.00567 / 0.00395 / 0.02916 | 0.00244 / 0.00339 / 0.02202 |

B 的扰动段 Pitch 低频功率高于两次 A，Yaw 处于两者之间。恢复窗三轴功率均处于两次 A 之间，未观察到整体低频功率上升。长尾主要体现为 **Yaw 均值偏差**，Welch 去均值后不会直接计入该带功率。B 恢复窗融合减原生 Yaw 的低频功率约 **0.00254 deg²**，FK 锚替换项约 **0.00253 deg²**。短时陀螺推进和 Base 前馈差的小幅波动远低于该量；各分量可能相关，不能把各项功率当作独立因果份额。B 共同原生姿态相对消费时刻的中位滞后约 **3.86 ms**，FK 锚年龄中位数约 **1.74 ms**，这些时差本身无法解释秒级恢复差异。

## 5. 最小 B 组改进方案

1. **先验证锚点 Yaw 偏差的物理来源。** 对用力、角度和启动姿态接近的已录场景，检查静止前后 FK 相对姿态与原生双 IMU 的差值是否重现。需要时引入独立姿态基准，区分机构与 H30 航向。
2. 若偏差可重复且原生航向可靠性得到核实，**只在 B 的相对 FK 锚加入一个缓慢更新且有界的 Yaw 偏置量**。用同一时刻的原生 `R_WBᵀ R_WP` 相对姿态作低频创新，沿约定 Yaw 轴投影。沿用现有 IMU 时效与有效性，在可信区间更新，让偏置量跨越逐帧重锚。保留 Roll/Pitch 陀螺传播和方案 2 同刻输出。先把候选放在保留试次离线回放，冻结修正后做独立重复验证。
3. A 原生 Force 的 Controller、Base SO(3) 前馈、LADRC、关节 PI-D、力限幅和执行链均保持不变。首轮 B 改动不同时调整 Roll 增益或 Base 前馈。Roll 再以相近的初始状态和包含 2–3 Hz 的分轴及组合输入验证，并记录共同相干和交叉轴支持。

以上为方案，未实施任何控制参数或算法修改。离线回放只重现测量和估计链，未模拟改动后的实体闭环性能。

## 6. 复算

在仓库根执行：

```bash
root=results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408
stage=agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback
PYTHONPATH=bone_ws/src/pus6_force_control:bone_ws/src/pus6_kinematics:bone_ws/src/pus6_motor_driver:bone_ws/src/pus6_state_estimation \
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 \
python3 "$stage/evaluate_formal_disturbance_v2.py" \
  --v1 "$root/manual_disturbance_v1/metrics.json" --out "$root/manual_disturbance_v2_recompute"
```

- [V2 程序](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/evaluate_formal_disturbance_v2.py)
- [V2 互谱、H1、MIMO 和分解 JSON](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/manual_disturbance_v2/metrics.json)
- [H1 幅值、相位及相干性](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/manual_disturbance_v2/h1_gain_phase_coherence.png)
- [Yaw 恢复分解与 Roll 前馈诊断](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/manual_disturbance_v2/yaw_recovery_roll_feedforward.png)
