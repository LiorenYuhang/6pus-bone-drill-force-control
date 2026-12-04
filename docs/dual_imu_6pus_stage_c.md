# Stage C：六自由度主动稳定研究结果

日期：2026-11-28。分支：`research/dual-imu-6pus-state-estimation`。

已实现独立的连续机械状态观测器、六自由度任务空间前馈与 PD 外环、约束参考生成器、真实数据回放、六轴耦合仿真及原生三进程 Mock 适配。历史 12/21 维算法、Stage A/B 标定及原生控制保持原样。本轮没有连接任何硬件，**hardware_write_count=0**。

主要进展是消除“位置跳变而报告速度不能解释该变化”的输出结构问题，并显著减小 Stage B 的伪相对速度。尚未证明 XYZ 动态估计全面改善：M1/Stage A 的预测残差增大，M1 约有 5.9% 基波幅值放大；完整加速度辅助在 Stage B 仍放大噪声。当前版本是可运行的控制研究框架，不是六自由度真机闭环通过结论。

## 1. 有证据的原因与仍未知的因素

针对性检查了 `eskf_v1/model.py`、`replay.py`、`data.py`，运动学基线、Stage B 报告、采集时间字段、现有 `mode3_dual_imu.py` / Parent / Bridge 接口及视觉有效性，未进行全仓库重新审计。

|发现|证据和含义|
|---|---|
|机械速度与内部 transport velocity 不同|`model.py:mechanical()` 已有正确转换；`replay.py` 第 78 行却以 `State(d, zeros(3), ...)` 初始化内部 w。旋转基座下这不代表机械速度零。首帧诊断影响仅约 0.1–0.3 mm/s，不能解释全部持续误差。|
|更新后位置有离散注入|`model.py:inject()` 更新 d/R，`output()` 报告瞬时机械速度；它不是整段带位置注入轨迹的导数。旧21维 M1 的离散 p-dot/v 缺陷 RMS 为 [4.947,4.052,0.692] mm/s。|
|标定时差未用于旧因果回放|`data.py:Slots` 保留实际到达顺序；有效 host offset 被导出但旧回放未执行迟滞更新。不是已经完成设备采样同步。|
|偏置状态存在明显变化|保存的旧21维 Stage B accel bias 从 B/P 初值约 [0.014,-0.047,0.089]/[-0.027,-0.004,0.107] 变至 [-0.268,0.100,0.184]/[-0.300,0.144,0.216] m/s²；偏置可能吸收模型/时序误差，不能将其当再次完成物理偏置标定。|
|完整惯性输入仍有模型误差|新模型扣除旋转坐标项和杆臂后，Stage B 加速度残余 RMS 仍约 [0.198,0.212,0.032] m/s²。安装误差、有效时间差、角加速度估计和真实内部运动分别贡献多少，没有独立真值可分解。|
|现有视觉还不能作为真值|已保存 1787 帧，机械有效帧 0；两板到机械系外参尚未具备。未连接相机，也未把 null 外参改为单位阵。|

灵敏度计算：0.1° 的相对倾斜误差可引入约 0.0171 m/s² 的重力投影误差，20 ms 内对应 0.342 mm/s 速度误差。这是理论灵敏度，不是已测得的故障归因。Stage A 固定参数直接复用，没有重新估计；Stage B 杆臂条件标准差约 6–7 mm 等既有不确定性仍然存在。

完整诊断输出：`results/dual_imu_6pus_state_estimation/stage_c_diagnosis_20261128_01/evidence.json`。

## 2. 坐标与状态

`T_A_C` 把 C 系坐标映射到 A 系。B/P 是机械基座/平台系；IB/IP 是两颗 IMU；W 是明确指定的世界参考系，不能由“相对稳定”自动推出。

相对状态为

\[
x_r=(p={}^Bp_P,\ R={}^BR_P,\ v=\dot p|_B,\ \omega_r={}^B\omega_{P/B}).
\]

机械速度 v 是随 B 系坐标变化的导数，不是世界速度，也不是端点模型的 transport velocity。令两颗去偏、旋转至机械系的陀螺为 b/u，则

\[
\omega_r=Ru-b,\quad \dot R=[\omega_r]_\times R.
\]

端点模型：`d=p+R lP-lB`，`w=dot(d)|B+b×d`。正确初始化已有21维状态应使用

\[
w_0=v_0+b\times d_0+R_0(u\times l_P)-b\times(R_0l_P).
\]

`initialization.py` 实现并通过往返转换测试；旧21维回放未被原地修改，新主观测器直接保存机械 p/v，避免重复混淆。

### 统一接口

继续使用基线 `UnifiedState`：

|字段|约定|
|---|---|
|state_stamp|原日志 host monotonic ns 的状态时刻|
|publish_stamp|本次离线计算实际生成时刻；不能用它减历史 state_stamp 宣称在线延迟|
|r_BP_m / R_BP|机械相对位置、P→B 旋转|
|rdot_BP_m_s / omega_rel_B_rad_s|B 坐标导数、B 表达的相对空间角速度|
|covariance|顺序 [p,左姿态误差,v,omega]；本观测器为几何拟合条件误差加观测器偏差预算，不是完整 Kalman 后验|
|data_age|独立 gB/gP/aB/aP/FK 年龄；逐轴 RX/扫描跨度另存 geometry_sources.json|
|quality|normal/degraded/missing_propagation；未初始化不输出，失效/初始化枚举保留原接口|
|measurement_validity|kinematic/inertial/world_translation；无世界平移参考时最后一项为 false|

`states.npz` 保存 stamp_ns、publish_stamp_ns、p、q_xyzw、v、omega、12×12 covariance、quality、source_stamp_ns、data_age_ms、measurement_validity。后两项列序分别为 `[gB,gP,aB,aP,fk_ms]` 和 `[kinematic,inertial,world_translation]`。kinematic 表示结构、时序与FK可用，不是设备位置valid bit（当前publisher未提供该字段）。缺测协方差使用 NaN 数组表示 unavailable，接口对象对应 None。`state_io.from_archive(np.load(path), index)` 直接还原为既有 UnifiedState，供外环与分析复用。

## 3. 因果几何与连续观测器

六轴 q 沿用真实配置：

\[
q_i=q_{home,i}+(steps_i-1000)\,25\times10^{-6}\ \mathrm m,
\quad q_{home}=0.05\ \mathrm m.
\]

没有再增加 25 mm。轴序、符号、CAD 名义几何保持原样。机械 FK 的数值闭链残差不是实际精度。

各轴按真实 RX 时刻独立做尾随局部直线拟合，窗口 0.10 s，至少三个有效样本，两次 Huber 加权，不删除原记录。E0 的 10 Hz 电机数据因最少点数会使用约 0.2 s 实际跨度，逐组记录 fit_span_s。拒绝未来/过期/非有限/故障反馈；不跨越大于 150 ms 的采样缺口拟合。拟合只外推到当前可用时刻，不假定六轴同时采样。

FK 仍调用现有实现。解析约束 Jacobian 为

\[
\dot q=J\begin{bmatrix}v\\\omega\end{bmatrix},\qquad
\begin{bmatrix}v_g\\\omega_g\end{bmatrix}=J^{-1}\dot q.
\]

`l_c=RP=0.0275 m` 已与配置核对。归一化变量 `[v,lc*omega]` 的单位均为 m/s，因此 `Jn=J*diag(I,I/lc)`。其条件数用于当前构型灵敏度，不能将混合量纲 J 的条件数当同一指标。

新互补观测器采用

\[
\dot{\hat p}=\hat v,
\quad\dot{\hat v}=a_h+\omega_n^2(p_g-\hat p)+2\omega_n(v_g-\hat v),
\]
\[
\dot{\hat R}=[R u-b+k_R\,Log(R_g\hat R^T)]_\times\hat R.
\]

固定 `wn=2π*5 rad/s`、`kR=12 s^-1`，所有数据集相同；不瞬时注入位置，不检测“静止后强制速度零”。位置/速度来自同一连续动力学，姿态使用 SO(3) 指数更新。窗口、观测器频率会改变幅相，不能只检查光滑度。

两个消融分支完整保留：

- **geometry_gyro**：相对平移由因果几何及其速率约束，双陀螺维持姿态高频传播；加速度增益为 0，不是把速度置零。它是当前较保守的控制研究入口。
- **dual_inertial**：增加完整杆臂与旋转坐标补偿后的相对加速度，固定一阶偏置移除时间 1 s、低通 0.03 s。此滤波会丢失低频加速度信息，不是完整21维统计最优融合，不作为默认更优结果。

主分支选择使用了 Stage B 的开发回放，因此 Stage B 不是盲测集。E0/M1/A 均以同一参数交叉检查，没有逐段调参。

### 相对加速度推导

令 fB/fP 为去偏并转至机械系的比力，alphaB/alphaP 为各自机械系中角速度导数。机械原点相对加速度为

\[
\ddot p=Rf_P-f_B-\alpha_B\times p-b\times(b\times p)-2b\times\dot p
-R(\alpha_P\times l_P+u\times(u\times l_P))
+\alpha_B\times l_B+b\times(b\times l_B).
\]

重力在正确相对旋转下相消；没有把两颗 IMU 平均，也没有单独积分 Platform accel 当位置真值。角加速度使用过去 0.06 s 陀螺局部斜率；其噪声与杆臂不确定性是当前限制。

## 4. 时间同步的实际能力

默认主回放保持真正到达时序，逐轴拟合处理 host RX 非同时性，双 IMU 每通道过期/部分消息独立失效，没有把上一帧无效观测冒充当前有效值。200 Hz 是源状态时间轴，不是真机新节点的截止期承诺。

校准文件中 P→FK=-16.038 ms、B→FK=-16.822 ms，定义为 `t_FK=t_IMU+offset`。它们包含接收与拟合延迟，不是设备时钟。不能把负时差直接回移后仍宣称当前时刻在线滤波。

新增 `CausalEpochBuffer` 提供显式固定延迟选项：在 publication 时刻仅选已经到达、且映射时刻不晚于 state_stamp 的 ZOH 数据，不插入未来样本。独立 Stage B 示例使用 30 ms 状态延迟，11997 次输出，两端平均年龄 1.965/1.015 ms，最大 7.331/7.267 ms，未来 arrival / mapped 使用次数均为 0。初始不可用 9 次保留计数。

该例仅验证时间选取接口；没有偷偷应用到默认滤波，也没有证明 XYZ 精度改善。补偿设备内部时延及当前时刻迟滞更新仍需进一步验证。30 ms 延迟在 0.5 Hz 对应 5.4° 相位，必须计入外环分析。

## 5. 四组真实日志回放

主输出：`results/dual_imu_6pus_state_estimation/stage_c_replay_20261128_03/`。每分支 E0/M1/A/B 输出 11948/42568/22064/12003 条，总计 88583 条；未来输入使用次数均为 0。全部历史原始数据只读。

对照共用 FK 覆盖窗：E0 为首 FK 后30秒至结束前100ms，其余为5秒至结束前100ms。无效/尾段输出仍完整保存并带 quality；不是删除异常后制造 PASS。位置指标为当前 FK **更新前**的创新向量 RMS，不是滤波后拟合残差，更不是独立精度。

|真实数据|CV+FK|旧21维软降权|新 geometry_gyro|新 dual_inertial|
|---|---:|---:|---:|---:|
|E0|0.1188|0.0843|0.0711|0.0707|
|M1 XYZ|0.1724|0.1688|0.2998|0.2652|
|Stage A 六轴组合|0.1670|0.1513|0.2787|0.2518|
|Stage B 刚体|0.0639|0.2212|0.0362|0.1163|

单位 mm。不同于旧报告的少量数值差异来自本次共同时间窗，不能混用不同评价窗。

Stage B 近刚体相对速度 RMS，单位 mm/s：

|方法|X|Y|Z|
|---|---:|---:|---:|
|CV+FK|0.123|1.865|0.061|
|旧21维|4.472|3.063|1.082|
|geometry_gyro|0.038|0.686|0.025|
|dual_inertial|1.643|1.834|0.134|

该数据确有编码器量化及小幅内部变化，不能把 RMS 全部叫真实速度误差。新分支没有写入已知零速度观测。

离散位置导数与输出速度的差：M1 旧21维 `[4.947,4.052,0.692]`→新主分支 `[0.043,0.050,0.009]` mm/s；Stage B `[7.410,4.952,2.581]`→`[0.00054,0.01056,0.00038]` mm/s。说明输出自洽性改善，不证明对独立真值更准确。

M1 每轴 5–55 s、0.5 Hz 正余弦拟合，相对原始时刻 FK：新主分支 XYZ 位置基波增益 `[1.0597,1.0585,1.0592]`，位置时差 `[-3.07,-1.47,-2.14] ms`，负值表示诊断意义上的领先；速度基波增益 `[1.0593,1.0575,1.0588]`。原时间轴位置差 RMS `[0.281,0.313,0.114] mm`，旧21维 `[0.109,0.110,0.015] mm`。**没有移动时间轴降低 RMSE，也不能把接近零相位差掩盖幅值放大。** 后续需针对局部拟合与互补校正的频率响应改进，不能只提高加速度权重。

姿态没有删去：相对同源 FK 平滑曲线的旋转向量分量 RMS，M1 旧21维 `[0.065,0.139,0.295]`→新 `[0.041,0.053,0.171]` deg；Stage B `[0.098,0.232,0.303]`→`[0.030,0.066,0.106]` deg。该参考含离线双侧平滑，仅作分析，不进入因果观测器，不是独立真值。

图表和完整 CSV：`stage_c_analysis_20261128_02/`；幅相：`stage_c_validation_20261128_02/m1_phase.csv`。所有未裁剪状态在主回放目录。

## 6. 世界参考与六自由度控制

世界状态由相对状态和基座状态组合：

\[
p_{WP}=p_{WB}+R_{WB}p,\quad R_{WP}=R_{WB}R,
\]
\[
v_{WP}=v_{WB}+R_{WB}(v+b\times p),\quad
\omega_{WP}^W=R_{WB}(b+\omega_r).
\]

同加任意常量平移 c 和匀速项 u*t 不改变两颗 IMU 加速度与相对 FK。因此没有外部参考时，世界绝对位置和常速度不可观测。增加 ESKF 维数不能解决这个共同平移自由度。

接口显式区分两种能力：

1. **external_reference**：独立世界/固定相机机械位姿输入，有真实有效性和时间映射；可研究世界位置保持。当前保存的视觉数据不满足此条件。
2. **band_limited**：Base IMU 去偏、去重力、去杆臂旋转加速度后，经有限频带滤波形成扰动估计，只研究该频带，不能宣称 DC 锁定或绝对位移真值。

`BaseDisturbance.update()` 接收已有姿态模块提供的 R_WB；不利用相对 FK 伪造世界姿态，未提供姿态/IMU 则返回 unavailable。构造器必须显式提供同一个 W 系的 `gravity_W_m_s2`：z向上参考可用 [0,0,-9.80665]，固定相机光学系不能直接套这个向量，应使用相应已知/测得的重力方向。滤波为

\[
P(s)/A(s)=s/[(s+2\pi0.08)(s+2\pi0.15)^2].
\]

常值偏置最终被 washout 消除，但过渡过程仍可很大，不能据最终收敛宣称抗偏置良好。

对固定世界目标 p*/R*，所需机械相对参考：

\[
p_d=R_{WB}^T(p^*-p_{WB}),\quad R_d=R_{WB}^TR^*,
\]
\[
v_d=-R_{WB}^Tv_{WB}-b\times p_d,\quad\omega_d=-b.
\]

传统外环输出任务空间**位置/姿态参考**：

\[
p_c=p_d+K_p(p_d-\hat p)+K_d(v_d-\hat v),
\]
\[
R_c=Exp(K_pLog(R_d\hat R^T)+K_d(\omega_d-\hat\omega))R_d.
\]

研究默认 Kp=0.25（无量纲），Kd=0.025 s，全轴一致。与现有内环串级，不输出未经验证的广义力或电机力矩；没有改原生 PID。正增益不保证有延迟、耦合、饱和的实机全局稳定，下面只提供假设模型结果。

```mermaid
flowchart LR
  I[双 IMU 原始数据与固定外参] --> E[因果机械状态观测器 200 Hz]
  Q[六轴 raw steps 与逐轴 RX] --> G[逐轴拟合与现有 FK/J 约 50 Hz]
  G --> E
  I --> B[已有基座姿态与有限频带扰动]
  V[未来有效独立世界参考] -. 明确选择参考模式 .-> B
  B --> D[世界目标转机械相对参考]
  E --> C[任务空间前馈与 PD 50 Hz]
  D --> C
  C --> K[现有 IK 与参考约束]
  K --> P[Parent 正式参考接口]
  P --> U[原生 Child PID 与保护及唯一 UART owner]
  U --> Q
```

本轮只有最右端的 **MockFakeBus** 接入被执行；真实控制链路未启动。估计/视觉/分析放在 Child 之外，不在 UART 实时路径内做拟合、绘图或同步写盘。

`TaskPD.reference(..., residual=...)` 保留未来 LADRC/ADRC/RL 残差扩展，单位为 [m,rad]，独立范数上限1mm/1°，默认关闭，不是电机力或 raw_steps 接口。参考约束采用现有 200..1800 steps 区间；本研究参考速率/加速度上限6.283 mm/s、19.928 mm/s²，沿用既有运动预测量级，不是硬件最大能力认证。IK 不可达明确拒绝；限速/限加速度均记录。它不能保证实际执行器速度/加速度一定不超限。

## 7. 仿真、已知真值及 Mock 的真实执行结果

### 已知真值估计

12 s 六轴相对运动，200Hz 双IMU、50Hz 六轴反馈、12.5ms 逐轴扫描、25μm量化，注入6.0–6.3s编码器丢失。两端杆臂和旋转均参与传感器生成；已知标定同时用于生成和估计，所以不能验证真实标定精度。

主分支正常核心窗 XYZ p RMSE `[0.041,0.035,0.038] mm`，v RMSE `[0.854,0.817,0.140] mm/s`；RPY旋转向量 RMSE `[0.0057,0.0109,0.0204] deg`。核心窗明确扣除起始2s和丢帧附近1s，**完整含异常 RMS 另存，不把缺测删除后当通过**。41个输出标记 missing_propagation，丢失/恢复附近位置向量最大误差约0.673mm。没有硬编码静止或把异常替换为零。

数据：`stage_c_validation_20261128_02/`，完整误差时序 NPZ 和 full/core 指标 JSON。

### 六轴耦合模型

基座 XYZ 各0.7mm、旋转各0.5°，六个不同频率0.31/0.43/0.53/0.37/0.47/0.59Hz，2s平滑渐入。执行器假设为耦合二阶模型 `C=.96I+.04*ones(6,6)`、阻尼0.9、wn=12rad/s、命令延迟20ms；不是辨识得到的原生力控带宽。

带异步编码器、量化、双IMU、新主观测器的联合闭环结果，稳态3–12s：

|方法|世界 X/Y/Z RMS mm|世界旋转向量 RMS deg|
|---|---|---|
|无主动补偿|[1.009,1.179,0.488]|[0.358,0.357,0.356]|
|运动学前馈|[0.480,0.519,0.248]|见完整 JSON|
|前馈+任务空间 PD|[0.382,0.416,0.196]|[0.117,0.150,0.184]|

PD 的模拟关节范围48.87–51.22mm（绝对几何 q），归一化 Jacobian 最大条件数11.397；参考速度最大4.025mm/s、参考加速度最大19.928mm/s²；**210次参考限加速度，0次不可达拒绝**，未隐藏。模拟实际速度最大3.642mm/s，加速度最大15.986mm/s²。上述约束只覆盖仿真的参考/实际响应；没有验证球副接触、线缆、力/电流或真实负载动力学。

纯执行器扫参的 PD，慢模型 wn8/delay40ms 的 XYZ RMS `[0.581,0.630,0.302] mm`，快模型 wn20/delay0 为 `[0.214,0.231,0.108] mm`；后者实际加速度约20.93mm/s²，超过参考加速度限值，说明“约束参考”不是实际动态约束证明。

保留两个明确失败反例：

- 有限频带模式加入恒定20mm/s²加速度偏置，X RMS升至4.149mm，差于无补偿，尽管 washout 长期会消除常值。
- 扰动扩大20倍：253次限幅/限速、333次不可达，XYZ RMS `[24.363,25.443,11.351] mm`，比不补偿更差；实际速度6.655mm/s、加速度42.586mm/s²。此工况**失败**，不称全工作空间稳定。

联合仿真数据：`stage_c_sim_sensor_20261128_01/`；六组扫参共18次仿真：`stage_c_sim_20261128_01/`。图与统一汇总：`stage_c_validation_20261128_02/`。

### 原生三进程接口 Mock

`stage_c_native_mock_20261128_03/`：现有 Parent/Child/Feedback Bridge + MockFakeBus 实际运行，292个控制周期、199次 Stage C 正式参考计算，motion_complete，Mock六轴进入/退出确认，两个异步日志 dropped=0，接口关闭，hardware_write_count=0。

这是原生接口和生命周期验证；此 Mock 的反馈来自其原生 tracking，不是独立真实传感器，不证明原生力控达到上述物理仿真精度，也不是50Hz真机实时性结论。新的传感器观测器闭环另由上述 sensor-in-loop 仿真验证。

## 8. 代码与复现

独立代码根：`agent_docs/stages/dual_imu_6pus_state_estimation/stage_c/`。

|文件|作用|
|---|---|
|reuse_c.py / initialization.py / state_io.py|复用旧数据/FK/SO3/接口；机械速度到21维端点状态的正确转换；输出契约还原|
|estimation.py|逐轴因果几何速率、连续机械观测器、完整加速度消融|
|replay_c.py / analyze_c.py / diagnose.py|真实数据事件回放、共同窗口对比、针对性原因诊断|
|time_alignment.py / timing_demo.py|显式 host-offset/固定延迟因果选样及真实 Stage B 示例|
|control.py / base_disturbance.py|世界/相对状态转换、有限频带基座扰动、传统PD、IK参考约束|
|visual_bridge.py|既有有效机械 VisualReference 适配；不打开相机、不伪造外参|
|synthetic_sensors.py / simulation.py / validate_c.py|杆臂IMU生成、六轴耦合闭环、合成真值/相位/约束统计|
|native_mock.py|固定Mock入口接正式Parent参考接口，没有硬件选项|
|tests/test_stage_c.py|19项针对性测试：慢速非零运动、量化、缺帧、因果性、速度/坐标、PSD、杆臂、约束、视觉与时差|

普通离线命令，输出目录必须不存在：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
S="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/stage_c"
R="$PWD/results/dual_imu_6pus_state_estimation"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m pytest -q "$S/tests"
python3 "$S/replay_c.py" --out "$R/stage_c_replay_NEW"
python3 "$S/analyze_c.py" --root "$R/stage_c_replay_NEW" --out "$R/stage_c_analysis_NEW"
python3 "$S/simulation.py" --out "$R/stage_c_sim_NEW"
python3 "$S/validate_c.py" --replay "$R/stage_c_replay_NEW" \
  --sim "$R/stage_c_sim_NEW" --sensor-sim "$R/stage_c_sim_sensor_20261128_01" \
  --out "$R/stage_c_validation_NEW"
python3 "$S/timing_demo.py" --out "$R/stage_c_timing_NEW"
```

重新运行传感器联合闭环：

```bash
S="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/stage_c"
PYTHONPATH="$S${PYTHONPATH:+:$PYTHONPATH}" python3 - <<'PY'
from pathlib import Path
from simulation import simulate
out=Path('results/dual_imu_6pus_state_estimation/stage_c_sim_sensor_NEW')
out.mkdir(exist_ok=False)
for mode in ['none','feedforward','pd']:
    print(simulate(mode=mode,estimated_feedback=True,out=out/mode))
PY
```

原生三进程仅Mock命令（会启动ROS Mock节点，不连接设备）：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
ROS_DOMAIN_ID=225 python3 "$S/native_mock.py" --out "$R/stage_c_native_mock_NEW"
```

本次针对性测试 **19 passed（最终日志 stage_c_tests_20261128_04/pytest.txt）**；全部八组输出契约、源时间因果性及条件协方差PSD检查通过，见主回放目录 contract_verification.json。

普通回放不需要启动 ROS。现有 Python/numpy/scipy/matplotlib/PyYAML 已足够；未安装或升级依赖。

开发中失败的 `stage_c_replay_20261128_01`（10Hz最少点数窗口）、`stage_c_native_mock_20261128_01`（继承对象属性名冲突）保留；修复仅在新 Stage C 代码。02为可用中间结果，03补齐接口时间/有效性字段及Mock说明；不覆盖历史证据。

## 9. 下一轮真机方案与结论

本轮没有硬件实验，以下为下一任务建议，不能据此自动启动：

1. 先将新状态作为独立只读输出，与既有姿态控制并行观察，不改变已有三轴姿态方案。复用既有双IMU/反馈publisher、唯一UART owner；保存原始记录、p/v一致性、幅相、参考约束。无需重新做 Stage A 或全面实时性资格化。
2. 目标若为**有限频带六轴补偿**，明确频带和偏置敏感性，先小幅短时联合扰动，使用现有 Parent 参考入口、原生保护与最终退出；不将带通位移称绝对世界位置。仿真参数0.7mm/0.5°、0.31–0.59Hz只是候选量级，实际需以当前起点IK/限位和现场条件核算，不能把模拟数值直接当硬件许可。
3. 目标若为**世界 XYZ 位置保持**，先取得已有视觉程序的真实双板有效机械测量：实际尺寸、标记到机械外参、相机/host时间对应，独立评价，不拿评估数据反向拟合本次算法。当前零有效帧不能替代此信息。
4. 用真实下一段运动检验 M1 已暴露的约6%增益，优先改进因果几何拟合/观测器联合频率响应及标定有效时差的处理；保留原21维和新加速度消融。没有新的独立证据前，不通过增加惯性权重或修改控制PID掩盖问题。
5. 联合真机实验只通过正式 Parent→Child→IK/PID/保护链路，保留现有 stale IMU、反馈完整性、电流/fault与退出确认，不新增盲目恢复运动、不自动HOME。估计失效时交由现有原生安全流程处理，不能在真机上照搬仿真“保留旧参考继续”的行为。

已具备可运行的六自由度估计/参考/IK/Mock框架，可以继续有边界的闭环研究；**尚未证明完整惯性融合提升XYZ绝对精度，也尚未获得世界六自由度真机主动稳定结果。** 没有 commit 或 push，既有源码改动与历史资料删除均未在本阶段回退或扩展。
