# 6PUS 正式 A/B 人工三轴扰动评价方法

协议版本 `manual-disturbance-v1`。本次使用两轮正式 A 和一轮完整的正式 B 原始数据。评价程序是纯离线 Python，不导入 ROS 或 UART。本次电机控制写入数为 **0**。

## 1. 本批结论

按**完整扰动段的三轴整体归一化 SO(3) 增益**选两轮 A 中数值较大的一轮。原 A 为 **0.6412**，重做 A 为 **0.3629**，因此主表采用原 A。B 为 **0.4319**，较原 A 下降 **32.6%（+3.43 dB）**，较重做 A 上升 **19.0%（−1.51 dB）**。主对照是根据本批结果选出的较差基线，估计容易偏向 B。两种比较同时保留，用于区分该选法与 B 的实际变化。后续验证 B 改善时应同时报告所有完成试次和重复间变异。

主对照的角速度频域结果如下。传递率小于 1 表示输出 RMS 幅值低于同轴输入，改善量为正表示 B 的传递率低于 A。每轴只平均该轴的共同有效频点。

| 轴 | 共同有效频点 Hz | 原 A | B | B 改善 |
| --- | --- | ---: | ---: | ---: |
| Roll | 1.5，2.0，2.5，3.0 | 1.132 | 1.393 | −23.1%／−1.80 dB |
| Pitch | 0.5，1.0，1.5，2.0 | 1.137 | 0.951 | +16.4%／+1.55 dB |
| Yaw | 0.5，1.0 | 1.199 | 1.067 | +11.0%／+1.01 dB |
| 三轴等权 | 各轴上述集合 | 1.156 | 1.152 | +0.34%／+0.03 dB |

**整体频域差异很小。** B 的 Pitch 在共同有效频点有衰减，Yaw 仍高于 1，Roll 传递率升高。恢复时间原 A **5.28 s**、重做 A **1.90 s**、B **16.82 s**。相对重做 A，Yaw 只有 0.5 Hz 通过两组 SISO 规则，综合频带值标记为不可汇总。时域 SO(3) 增益、频域角速度传递率和恢复时间测量的是不同量，应一起报告。

## 2. 输入、坐标与时标

| 标识 | 数据 | 主要扰动窗口，稳定阶段起算 |
| --- | --- | --- |
| 原 A | `A_formal_20261203T133319Z` | 38.071–44.731 s |
| 重做 A | `A_retry_20261203T135723Z` | 47.651–58.461 s |
| B | `B_retry_20261203T134353Z` | 60.653–70.703 s |

1. 两组都从 `raw_imu.jsonl` 读取 H30 的原生四元数和陀螺。B 的融合姿态仅用于核对控制器实际选用了 B 通道。评价输入和输出为原生 Base 与原生 Platform 数据。
2. 用 `receipt_ns − (receiver_ros_ns − header_ns)` 映射到同一主机单调时间，零点取 Parent 首个 `stabilize` 请求。拒绝缺失字段、无效或超过 25 ms 的 header 年龄、回退或重复时标。Slerp 姿态及线性插值角速度均限制左右样本跨度至 40 ms，禁止越界外推。H30 header 是主机解析后的时标。该映射没有证明两个 IMU 在硬件层同步采样。
3. 以每轮稳定阶段 2–4 s 的陀螺中位数估计静态零偏，在各 IMU 本体坐标下扣除。采用同一套实测 `C_B_IB`、`C_P_IP` 安装矩阵。对每轮，世界系取初始机械 Base，令 `R_WB0=I`，`R_WP0` 取该轮捕获的 FK。对 Base 或 Platform，令 `C` 为对应 IMU 到机械体的安装矩阵，则共同世界坐标下的角速度为

   ```text
   ω_W(t) = R_WBody0 C [R(q0)]ᵀ R(q(t)) [ω_I(t) − bias_I]
   ```

   同一试次内输入输出严格使用同一个 W。不同试次使用各自的初始 Base 姿态和相同的机械轴约定，缺少外部全局航向对准证据。没有套用历史 IMU↔FK 有效延迟到本轮 H30 header。Roll、Pitch、Yaw 对应世界 x/y/z 投影，角速度分量采用旋转向量约定。
4. 在 100 Hz 对齐网格旋转陀螺，连续有效段通过 15 Hz 四阶 Butterworth 双向滤波后降采样到 50 Hz。滤波只用于离线角速度谱。缺失段单独保留，Welch 窗不能跨过缺失区。
5. 主要扰动段由 Base 陀螺的 0.20 s 居中 RMS 检出。阈值为 1°/s，持续至少 0.15 s，间隔不超过 2 s 的子段归入同一事件。选角速度能量最大的事件，其它事件写入 JSON。B 在约 4.87–6.10 s 的独立运动也保留，未并入操作者约 60.65 s 开始的主扰动。

## 3. Welch 传递率与有效频点

用同一 50 Hz 网格、100 点周期型 Hann 窗、50 点重叠、窗内去均值，计算六通道单边 Welch 谱矩阵。估计独立频点间隔为 **0.5 Hz**。原 A、重做 A、B 的扰动窗各贡献 **5、9、9** 个有效段。静态 PSD 取主扰动开始前 12–2 s，三组各有 9 个有效段。事件内即使有短暂停顿也保留在统一区间内。 [SciPy Welch](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.welch.html) · [SciPy CSD](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.csd.html)

以同轴 Base 输入 `x` 与 Platform 输出 `y` 的 `Sxx`、`Syy`、`Syx` 计算：

```text
传递率 T = sqrt(Syy / Sxx)
单输入 H1 幅值 = |Syx / Sxx|
平方相干性 γ² = |Syx|² / (Sxx Syy)
```

`T` 描述在此次三轴共同扰动下测到的同轴输出与输入幅值比，可能含交叉轴响应和其它输出。单通道 `H1` 是观测关联量。二者都不能单独证明该轴独立扰动的闭环因果频响。 [SciPy coherence](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.coherence.html)

频域结论只使用以下条件在 A、B 同时满足的频点：

- 固定候选频带 0.5–5 Hz，至少有 5 个有效 Welch 段。
- 同轴输入 PSD 同时达到该轴静态 PSD 的 10 倍、该轴候选频带内输入 PSD 峰值的 1%。
- 同轴平方相干性达到 0.60。此阈值是本方法的可用性规则，没有替代统计显著性。
- 每轴至少有 2 个共同频点才计算该轴频带值。先在该轴的共同频点对 `T²` 等权平均后开方，再对三个可用轴的频带值等权 RMS。若有轴不足，整体频带值记空。
- 所有候选频点的原谱值、输入门槛及排除原因都保留。图中的淡色虚线为候选估计，实心点标记共同有效频点，右侧叉号标记低激励。0.5 Hz 分辨率下没有可用于新角速度传递率的正频率低于 0.5 Hz，原姿态误差功率仍单独保留。

幅值指标的 B 改善百分比为 `100(1−B/A)`，dB 为 `20 log10(A/B)`。每组对 Base 输入本身的抑制率为 `100(1−T)`，抑制量为 `−20 log10(T)`。负值表示放大或退化。不得用单独修正一组的频带或时窗改变比较结论。

## 4. MIMO 和交叉轴

按 `E[z zᴴ]` 的矩阵约定，从同一六通道 Welch 矩阵拆出 `Sxx` 与 `Syx`。只在可辨识的频点解 `H Sxx = Syx`，矩阵行是 Platform 输出，列是 Base 输入。保存幅值、相位、输入谱矩阵特征值、条件数和输出多重相干性。

至少要有 6 个有效段、三轴各自超过输入门槛、`cond(Sxx) ≤ 100`、最弱输入特征值达到静态输入谱最大特征值的 10 倍和当前最强特征值的 1%、三输出多重平方相干性都达到 0.60。条件失败写 `UNIDENTIFIABLE`，不使用伪逆或正则化补出矩阵。输入条件通过而多重相干性失败时，仍保留相干性和排除原因。

- **原 A 对 B** 没有共同可辨识的 MIMO 频点。原 A 只有 5 个段，主对照不据此判断三轴耦合。
- **重做 A 对 B** 有 0.5 和 1.5 Hz 两个共同可辨识点。1.5 Hz 时，Base Roll→Platform Yaw 幅值从约 0.99 到 0.65，Base Pitch→Platform Yaw 从约 0.96 到 0.68。0.5 Hz 时，Base Pitch→Platform Yaw 从约 0.02 到 0.16。它们是可用频点的交叉轴现象，可用于定位后续问题。有限点数与试次不足以支持宽频段降耦结论。

## 5. SO(3)、恢复和旧指标

- 以各轮捕获的 `R0` 作为世界姿态参考，Platform 原生 q 经安装配准得到 `R_WP`，误差为 `Log(R0 R_WPᵀ)`。Base 输入角度以该轮扰动前 5–1 s 平均姿态为零。时域归一化增益等于扰动窗内去除前述静态误差均值的 Platform 误差 RMS，除以同期 Base 角度 RMS。整体使用三轴向量能量之比开方。
- 恢复代价为实际停扰之后 30 s 的**绝对** Platform 姿态误差平方积分，除以扰动窗内 Base 角度平方积分。分轴与整体都用这一口径，改善 dB 采用能量量纲的 `10 log10(A/B)`。30 s 窗不完整时不拼接、不缩窗。
- 恢复时间是扰动结束后，绝对 SO(3) 误差范数首次达到 0.5° 以内且连续 1 s 的起始时刻差。超过共同 30 s 或覆盖不足会在状态中区分。
- `legacy_native_z90` 保留用原生 Platform q 和标称 Z90 口径复算的分轴 RMSE、最大绝对误差、标准差、0.5 Hz 以下及 0.5–5 Hz 姿态误差功率和恢复时间。时标和重新检出的窗口边界可能令数值与旧 JSON 略有差异，旧报告与原始文件保持原样。

后续重复试验沿用 v1 的事件检测、世界约定、时域主指标、候选频带、排除规则与恢复窗口。人工扰动可以不同，分析时记录初姿态、实际方向、频谱支持、主扰动长度以及每轮有效性，使用共同有效轴频点并报告样本覆盖。重复实验的主结论应由各组全体试次支持，较差 A 的单独对照可继续作为描述性结果。

## 6. 复算和产物

在仓库根目录执行以下命令。程序只读取原始试次及固定标定文件，输出目录须为新目录并位于原始试次目录之外。

```bash
root=results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408
stage=agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 "$stage/evaluate_formal_disturbance.py" \
  --a-original "$root/A_formal_20261203T133319Z" \
  --a-repeat "$root/A_retry_20261203T135723Z" \
  --b "$root/B_retry_20261203T134353Z" \
  --calibration results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json \
  --out "$root/manual_disturbance_v1_recompute"
```

本轮数值复核把实现的 Welch 自谱与 CSD 与 SciPy 逐点对比，并用已知三输入三输出映射验证复矩阵方向。秩一输入在全部测试频点被拒识别。另用已知 90° 旋转校验世界角速度方向。正式数据运行保存了三组的输入输出 PSD、相干性、屏蔽原因、可辨识 MIMO 矩阵及两个 A 对照的完整指标。

- [评价程序](../agent_docs/stages/dual_imu_6pus_state_estimation/dual_gyro_attitude_feedback/evaluate_formal_disturbance.py)
- [指标和有效频点 JSON](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/manual_disturbance_v1/metrics.json)
- [频域传递率与相干性图](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/manual_disturbance_v1/frequency_transmissibility.png)
- [三轴指标图](../results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/manual_disturbance_v1/axis_metrics.png)
