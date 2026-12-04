# Stage B真机标定与完整21维ESKF（2026-11-28）

已完成一次60秒真实刚体运动采集、Base外参求解、统一外参导出，以及E0/M1/Stage A/Stage B四组离线回放。Stage A依据用户本轮确认的独立计量结论作为固定已知锚，不重新优化或改写原文件。完整21维可运行，但目前没有XYZ与速度全面优于CV+FK的结果，不建议直接接入真机主动补偿。

## 真机采集

操作者确认内部构型固定、世界主动稳定关闭、线缆留余量后，提示开始并实际手持整体运动。只复用现有H30驱动、legacy只读full_state电机节点和stage_b_collect.py，不调用Mode3/PID。没有已有publisher时确认端口空闲后启动唯一驱动，已有publisher则复用。采集后仅关闭本次创建的进程。

路径：`/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/extrinsic_calibration/B_rigid_real_20261128_01/`

|记录|条数|主机接收频率|
|---|---:|---:|
|Base IMU|12006|200.088Hz|
|Platform IMU|12004|200.075Hz|
|六轴完整反馈|3005|50.081Hz|

共同覆盖59.983秒，原始消息、逐轴RX、raw_steps等保存在raw/，writer丢失0、转换异常0。driver_report中本次及关闭后寄存器写次数均为0，TX统计只有0x30（18352次读取）；没有HOME、Pause或模式切换。端口已关闭。主机RX不等于设备采样时刻，设备TID/采样时钟仍不可用。

实际编码器峰峰[1,2,0,0,0,1]steps；FK位置峰峰[0.073,0.127,0.0049]mm，最大相对转动0.116deg，满足现有刚体模型使用条件（0.5mm/0.5deg）。并未把反馈强行固定为常数。记录不是绝对无内部运动的证明。

## Base安装参数

主拟合：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/B_rigid_fit_20261128_02/result.json`。

T_B_IB将Base IMU坐标映射到基座机械系：

```text
C_B_IB = [ 0.03023615 -0.99954043  0.00216777
           0.99729095  0.03031346  0.06702131
          -0.06705623  0.00013543  0.99774919 ]
l_B_mm = [2.01661, 0.72540, -1.96177]
bg_B_rad_s = [0.00001798, 0.00026384, -0.00205750]
ba_B_m_s2 = [0.01385046, -0.04669319, 0.08929205]
```

相对IMU变换、T_B_P和完整协方差也在result.json。计算关系为 `T_B_IB=T_B_P*T_P_IP*inv(T_IB_IP)`。Platform旋转、杆臂和两项bias在导出文件中与指定Stage A文件逐值相同，没有再优化。

时间约定 `t_B=t_P+0.78336ms`，Platform→FK有效主机偏移沿用Stage A的-16.03817ms，因此Base→FK=-16.82153ms。不是硬件采样时钟标定。

拟合/独立验证每通道1775/591条。拟合gyro/accel向量RMSE=0.06613rad/s / 0.16311m/s²；留出段=0.10698rad/s / 0.24889m/s²。数据残差Jacobian秩13/13，归一化条件数22.293。优化器成功不等于安装精度证明。

在Stage A固定已知条件下，Base条件1σ：旋转[0.111,0.110,0.106]deg，杆臂[6.835,6.560,7.385]mm，主机偏移0.274ms，见`base_fixed_anchor_uncertainty.json`。不能称毫米级杆臂计量精度。原算法另保留传播A文件协方差的结果，其统计含义不同；没有据此重估Stage A。

统一配置：`results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json`。包含两端安装、四项bias、有效时间偏移、标定来源和验证指标；status=measured为现有完整模型入口约定，Base来源为本次真实数据联合估计，Stage A的独立计量来源为用户确认。

## 软件改动与验证

- `stage_b_session.py`仅包装现有数据源及Stage B采集器；`read_only_feedback.py`新增可选`--poll-rate`，默认仍10Hz，本次明确50Hz。auto_configure=false、J7 Servo=false、write_rate=0不变，没有改原生控制文件。
- `stage_b.py`修复JSON covariance列表交给np.block时的维度报错，转换为ndarray；原估计模型不变。首轮离线fit目录01保留，主结果为02，没有重新采集硬件。
- `export_dual_extrinsics.py`固定Stage A组合Base外参；`eskf_v1/run_calibrated.py`加载统一配置，复用已有FK/21维模型/回放，初始化全部四项bias。原12维降级作为独立对照。
- `replay.py`接入标定加计bias；`evaluate.py`按有限速度样本计算RMS，并报告不可用条数，不用旧值填补缺测。
- 标定10项、ESKF数学与回放13项、接入2项测试通过；JSON列表协方差回归单独通过。两套目录需分别运行pytest，避免原有同名synthetic模块的Python缓存冲突。软件验证硬件写次数0。

### 21维硬门控实际失败及最小修复

首版完整回放保存在 `results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_01/`。原21维硬NIS门控在M1拒绝1151次、Stage B拒绝2062次FK，Stage B更新前位置残差RMS达20.279m。协方差正定/程序不崩溃不能证明估计有效。

将现有12维的Student-t nu=5单次IRLS降权复用于21维pose更新，显式`robust_pose=True`；记录原始NIS、权重和有效NIS，有限异常仍降权，没有删除异常记录。默认旧21维硬门控行为及其测试保留；新统一入口选用软降权。新增异常观测影响有界、正常观测恢复和正定性测试。该修改只在离线ESKF，不是更改电机/IMU保护。

## 最终四组回放

最终：`results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_02/`。FK-only、CV+FK、普通双IMU+FK和12维对照通过只读符号链接复用01目录的结果；新的21维结果独立保存，旧结果没有覆盖。

下表为FK更新**之前**的位置创新向量RMS，单位mm；是复用FK的预测一致性，不是独立位置精度：

|数据|FK保持|CV+FK|普通双IMU+FK|完整21维软降权ESKF|12维|
|---|---:|---:|---:|---:|---:|
|E0后30秒|0.0569|0.1185|0.0845|0.0844|0.1185|
|M1回归XYZ|0.2156|0.1711|0.1536|0.1672|0.1986|
|Stage A组合|0.1285|0.1631|0.1348|0.1477|0.2019|
|Stage B刚体|0.0394|0.0636|0.1680|0.2119|0.0636|

普通双IMU+FK沿用原Gaussian/未膨胀观测协方差消融；不能把它相对CV的全部变化归因于IMU。完整21维与CV均使用已有时间年龄协方差及软降权策略。

M1各运动段更新前残差，CV→21维：X 0.162→0.166mm，Y 0.181→0.228mm，Z 0.216→0.151mm。没有XYZ全面改善。E0速度RMS，CV→21维：[0.583,0.586,0.046]→[0.371,0.348,0.254]mm/s，Z恶化。Stage B近刚体相对速度RMS：[0.119,1.863,0.061]→[4.279,2.935,1.037]mm/s，也没有改善。动态速度RMS减小本身不代表更准确，缺少外部速度真值。

最终21维四组状态条数6000/42570/22073/12005，源时间输出约200Hz，p/R有限，内部21×21协方差全程正定，因果输入future_use=0；Stage B米级发散消除。M1两条、Stage A一条速度因IMU缺测明确不可用，未用上一帧填补。FK已停止而IMU仍有尾段时保留missing_propagation，不能作为可靠闭链反馈。有效主机时差记录在配置，本次因果入口保留真实到达时序，**没有将负时差回移后伪称在线因果补偿**；精确迟滞状态更新尚未实现。

每方法保存states.csv、states.npz（p/v/q/omega、21维及输出协方差、bias、年龄/有效性/quality）、innovations.jsonl和metrics.json。汇总comparison.csv/JSON及validation.json；各数据集有positions.png、velocity_rate_covariance.png、innovations.png。

## 使用与结论

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
E="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/eskf_v1"
C="$PWD/results/dual_imu_6pus_state_estimation/extrinsic_calibration"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$E/run_calibrated.py" \
  --extrinsics-json "$C/dual_imu_extrinsics_20261128_01.json" \
  --stage-b "$C/B_rigid_real_20261128_01" --out NEW_NONEXISTENT_OUTPUT
```

可以使用`--reuse-baselines EXISTING_RESULT`只重算21维并复用其余结果；不用该参数则完整重算所有方法。硬件Stage B入口已实现`stage_b_session.py --rigid-pair-confirmed --duration 60 --out NEW_SESSION`，本轮不再执行。

两端外参字段和21维离线链路已经完整，Base参数具有本次数据的条件不确定度；不等于安装计量精度或XYZ绝对精度已验证。已确认双IMU在部分平移预测指标有收益，但完整模型的刚体相对速度和多轴一致性仍有实际缺陷。可以开展三轴补偿的离线/Mock开发，当前结果不支持直接以21维输出驱动真机主动补偿。下一步应针对已记录的Stage B非零相对速度及时间/偏置模型做针对性修正，不需要重复Stage A。

没有修改原生PID、UART或实时控制链路，没有HOME，没有commit/push，历史E0/M1/Stage A数据与原结果保留。
