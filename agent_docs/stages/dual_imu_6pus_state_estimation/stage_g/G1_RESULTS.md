# Stage G1：共同制动修复与离线验证

日期：2026-11-29。仅软件执行，`hardware_write_count = 0`。未连接真机、未 HOME、未 commit/push。

修复已接入现有 Stage G 入口。ID5 复现和七组参考续算通过；一次原生三进程动态 Mock 完成连续 4 秒保持及完整退出。另两次静态 Mock 在进入制动前触发原有新鲜度保护，不能宣布全部 Mock 工况通过，也不能据此宣布真机收尾通过。

## 1. 修改原因

只读输入：`results/dual_imu_6pus_state_estimation/Stage_G_real_20261129_125841/`，包括原始 `control/parent_reference_details.jsonl` 和已有 `analysis_20261129_130152/computed/runout_*.json`。

原运行在成功发出 runout 参考 1715、1716、1717 后、发布 1718 前报 `stop path not locally monotone`。故障时间距首个 runout 参考 58.99482 ms。最后成功路径进度为 0.04887600840649742 s。

直接软件原因是原共同制动求根器要求每条支链在当前路径区间单调，然后才能用端点反解关节可行边界。任务空间路径平滑并不意味着每个关节位置单调。ID5 在此处接近局部极小值，允许的路径内会先减后增，因此“中点必须处于端点包络”不是有效的约束判据。

用最后成功状态和 20 ms 候选周期重建，ID5 中点比两个端点低 55.07065 nm，超过原单调性判据的 0.1 nm；路径转折本身仅约 0.00713 step。已有离线搜索在同一区间找到了满足原六轴行程、速度和加速度约束的公共步。这说明直接故障来自求解前提，不是记录到的行程或电流超限。

失败调用内部的精确 dt 没有写入历史日志，**不可还原为一个确定值**。新增测试覆盖 19、20、21、25、26.154531 ms；最后一个值是历史时间戳给出的上界。以下续算都是新的离线参考计算，不是故障之后实际发生过的机构运动。

## 2. 数学与实现

保留原进入制动时的共同任务空间路径：

```
p(s) = p0 + linear * s
R(s) = Exp(angular * s) R0
q(s) = existing_native_IK(p(s), R(s))
```

`linear, angular` 仍由原 Jacobian 和进入制动时的六轴参考速度得到。六条支链共用一个标量进度 `s`，没有逐腿裁剪，也没有更换 IK。

对实际当前采样间隔 dt，首先保留原 `governor._bounds(dt)` 算出的速度区间 `[lo, hi]`，其中包含原速度、加速度和剩余行程制动约束。转成位置边界：

```
q_lower = max(stroke_lower, q_previous + lo * dt)
q_upper = min(stroke_upper, q_previous + hi * dt)
S = {s in [s_previous, s_previous + dt] :
     q_lower[i] <= q_i(s) <= q_upper[i], i=1..6}
```

求解器寻找集合 S 中尽量早的可行进度，不要求 `q_i(s)` 单调。使用 Rodrigues 公式将每个旋转后平台锚点坐标表示为 `c + A cos(|angular| s - phase)`，区间包络显式包括内部极值。再根据原生下根 IK 公式传播该包络，用于剔除必定不可行的区间；剩余区间按从左到右的顺序自适应细分。

区间包络的浮点向外舍入仅防止错误剪枝，**不扩大任何候选点的物理可行边界**。接受的点始终重新调用原生精确 IK，并核对全部六轴原行程、速度、加速度和 `_bounds`。原速度/加速度后验验算的数值裕量保持不变。达到最多 256 个搜索节点时，只能返回已经精确验算的可行候选；无可行候选则报错，不发送未校验或过期目标。工作上限可能影响“最早进度”的最优性，不影响所接受点的可行性。

每步速度、加速度仍是原离散参考定义：

```
v_new = (q_new - q_previous) / dt
a_new = (v_new - v_previous) / dt
```

接近零速度时，仅当 `s = s_previous` 本身满足所有原约束，才允许保持当前已接受端点；速度由上述公式得到，绝不直接清零。当前速度过大、dt 太小时必须继续推进制动。所有状态仅在精确验算成功后提交，失败不会更新已接受的参考。

这些约束针对原离散参考，不能解释成对两个控制周期之间实际电机连续加速度的独立测量或保证。

## 3. 文件范围与未改变项

本次代码及说明全部限定于 `agent_docs/stages/dual_imu_6pus_state_estimation/stage_g/`：

| 文件 | 本次用途 |
| --- | --- |
| `g_reference.py` | 仅替换 `CommonPathStop` 的可行进度求解与最终验算；正常 `AttitudePriorityReference.update/advance` 不变 |
| `g_stop_intervals.py` | 新增任务路径区间包络和共同进度搜索 |
| `tests/test_common_stop_g1.py` | 新增 24 项实际故障及数值边界回归 |
| `mock_chain.py` | 增加显式 `--dynamic`，复用已有小幅合成 IMU 输入；仍为 FakeBus |
| `validate_g1.py` | 新增只读历史参考续算、CSV/图生成、Mock 原条件核对 |
| `G1_RESULTS.md`、`README.md` | 本次结果与复现入口 |

保留：6.283 mm/s 速度上限、19.928 mm/s² 加速度上限、原 200–1800 raw steps 行程（当前几何 q 为 0.03–0.07 m）、原几何与 25 mm 偏置关系、50 Hz 原生调度、100 ms IMU 新鲜度、1000 ms scheduler 保护、PID/LADRC、姿态增益、XYZ 滤波器、双 IMU 标定和 UART。没有修改原 Force 工程或历史实验数据。

`final_hold` 仍由原生 Bridge 判定：原位置/FK 高度/速度条件连续满足 `settle_seconds + hold_seconds = 1 + 3 = 4 s`，原超时 20 s。未修改其代码、阈值或退出协议。

## 4. 软件验证结果

新结果唯一根目录：`results/dual_imu_6pus_state_estimation/Stage_G1_offline_20261129_135537/`。

### 回归测试

`tests.log`：**47 passed in 7.07 s**，包括新增 24 项、原 Stage G 测试和 Stage E1 六项回归。

新增覆盖：真实 ID5 极值、正负近零速度、短 dt 下禁止直接停止、仅内部存在的狭窄可行区间、多段不连通可行区间、不等周期、非法时间戳、不可行时保留原参考、区间包络包含精确 IK，以及 120 步正常六自由度参考推进对照。正常推进对照中，未启用制动时输出 q/qd 未变。

### 历史参考续算

以 `final_validation/` 为最终指标入口。`recorded_stop_timeline.csv` 保留每步实际 dt、六轴 q/v/a、共同进度、求解节点数和耗时。

| 起点与周期 | 步数 | 达到原 0.05 mm/s 参考保持速度的时间 | 最大速度 mm/s | 最大加速度 mm/s² |
| --- | ---: | ---: | ---: | ---: |
| 完整 runout 入口，20 ms | 12 | 0.240000 s | 4.280925 | 19.928000 |
| 最后成功 ID5 状态，20 ms | 9 | 0.180000 s | 3.088392 | 19.928000 |
| 最后成功 ID5 状态，19 ms | 10 | 0.190000 s | 3.108320 | 19.928000 |
| 最后成功 ID5 状态，25 ms | 7 | 0.175000 s | 2.988752 | 19.928000 |
| 最后成功 ID5 状态，26.154531 ms | 7 | 0.183082 s | 2.965745 | 19.928000 |
| 完整入口，31/9/20/19/21 ms 循环 | 12 | 0.240000 s | 4.061717 | 19.928000 |
| 完整入口，历史间隔序列循环 | 12 | 0.239526 s | 4.141393 | 19.928000 |

七组均逐步满足精确 IK、行程、速度、加速度及原 `_bounds`，最终参考速度为 0，无搜索工作上限回退。图：`final_validation/recorded_ID5_braking.png`。

最终这次回放最大单步耗时 12.348 ms；之前同机验证中曾记录到 26.736 ms，保留在 `validated/recorded_stop_metrics.json`。软件耗时存在调度波动，不能宣称硬实时 20 ms 上界，也不能用最后一次较小数值消除前一次记录。

### 原生三进程 Mock 与原 final_hold

| 执行目录 | 真实软件结果 | 退出状态 |
| --- | --- | --- |
| `mock_dynamic/` | `motion_complete`，356 个 PID 周期；runout 20.056 ms，final_hold 阶段 4.060 s，按 tracking 核得连续稳定 **4.040729 s** | 六轴 Mode3 均确认；最终 Mode0/锚定/串口关闭均确认；硬件写入 0 |
| `mock_static/` | `base IMU orientation stale`，101 周期；进入制动前失败 | 原保护执行；Mode0/锚定/串口关闭均确认；硬件写入 0 |
| `mock_static_isolated/` | `state or Base disturbance exceeds existing 100ms IMU freshness interval`，57 周期；进入制动前失败 | 原保护执行；Mode0/锚定/串口关闭均确认；硬件写入 0 |

动态 Mock 复用既有 200 Hz 小幅四元数输入及固定编码器 FakeBus，进入制动时最大参考速度仅 0.005706 mm/s，因此一周期即可合法停止。它证明的是原生三进程到 4 秒保持、终态确认的完整软件连通性，**不代替真实 ID5 大速度状态的续算，也不代表真实电机动态性能**。估计记录 accepted/written 均 1420，队列丢失为空、写盘错误为空。

两次静态 Mock 的估计输出仍持续产生；这些事实不足以定位具体哪个订阅/缓存环节造成过期。没有证据将其归因于本次制动器，也没有证据确认 CPU、DDS 或 GIL 根因。保留原保护，未为得到 PASS 改动实时数据链。该问题是仍需单独处理的启动/数据消费问题，不能隐去。

`validation/` 是早期严格校验将失败静态 Mock 作为成功结果时主动终止的产物，保留其失败日志；`validated/` 是后续成功验证；最终使用更新了逐步 IK 闭合误差统计和源文件读取的 `final_validation/`。未覆盖任何一份结果。

## 5. 姿态执行链与 XYZ 后续问题（仅记录）

从已有真机分析读取，未新调参：

- XYZ 不直接改写原始姿态请求，数值差最大约 `1.4e-14°`；但共同执行能力仍有耦合。
- 已接受参考与原始姿态请求的 RMS 差为 Roll/Pitch/Yaw **0.109/0.099/0.044°**；实际 FK 对已接受参考的 RMS 差为 **0.377/0.251/0.475°**。后者属于执行跟踪误差，不应混成姿态控制器自身误差或稳定衰减率。
- 1249 个六自由度帧中，928 帧至少一轴加速度超过原上限的 95%；42 帧原始完整目标超出行程，但已接受参考仍受限。后续应检查请求可达性与执行能力占用，不能据此放宽约束。
- XYZ 请求到已接受参考的历史互相关延迟为 **720/560/1180 ms**。随机手持输入与带限估计使该指标不是固定纯时延；本轮不调整 XYZ 滤波角频率或控制增益。
- 历史 Parent 参考计算最大 23.637 ms，加上本次离线制动耗时波动，下一次应继续读取已有性能记录观察长帧；当前没有真机实时性通过结论。

## 6. 复现与下一次真机命令

从工程根目录，仅软件复现：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
G=agent_docs/stages/dual_imu_6pus_state_estimation/stage_g
NEW="$PWD/results/dual_imu_6pus_state_estimation/Stage_G1_verify_$(date +%Y%m%d_%H%M%S)"
python3 -m pytest -q "$G/tests" agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/test_e1.py
ROS_DOMAIN_ID=121 ROS_LOCALHOST_ONLY=1 python3 "$G/mock_chain.py" --dynamic --out "$NEW/mock_dynamic"
python3 "$G/validate_g1.py" --out "$NEW/analysis" --mock "$NEW/mock_dynamic"
```

既有启动器直接加载修复后的 Stage G 命名空间，无需构建原生工程。下一次真机使用下列命令；**本轮未执行**，静态 Mock 新鲜度问题尚未消除，不能承诺完整硬件实验必然完成。进入后仍先静止，按原提示开始/停止手持扰动，异常按原生流程退出，不自动重试。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
bash bone_ws/scripts/run_stage_g.sh --hardware \
  --out "$PWD/results/dual_imu_6pus_state_estimation/Stage_G1_real_$(date +%Y%m%d_%H%M%S)" \
  --duration 25 --baseline-seconds 8
```
