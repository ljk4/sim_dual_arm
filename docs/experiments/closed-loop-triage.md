# 全链路闭环排查方法

本文总结双臂 ACT“采集—训练—推理—仿真”闭环的排查方法和跨模块故障根因。

---

## 1. 自底向上四步排查法

面对长链路闭环失败（如机械臂原地停滞、中途被规划器拒绝、抓取翻转或成功放置后未判成功），严禁在末端盲目调参或在未经证实的假设下设计复杂跨端协议。必须按**从底层到高层、从确定性回放到在线闭环**的顺序逐环排除：

```text
[Step 1: 采集数据抽查与真实物理回放]
   ├── 核对 Parquet 列值与内嵌 PNG 像素一致性、时间戳连续性、静止帧占比与硬限位余量
   └── 脱离模型，用录制 Reference / 带实际时戳的动作标签 / Oracle Follower 在 MuJoCo 中回放
         │ (若回放失败 → 先修评价器或基础物理；回放 100% 成功 ↓)
[Step 2: 模型离线输出与归一化核查]
   ├── 校验 Bundle 内 safetensors 归一化统计量（mean/std）、关节顺序与相机通道映射
   └── 在抽样训练/验证帧上对比 60 点预测与真值（分段考察近期 1..10、中期 20..40、远期 40..59）
         │ (若预测异常 → 查训练管线；预测趋势与真值吻合 ↓)
[Step 3: 推理执行侧隔离与闭环追踪]
   ├── 逐层比对同一观测时间戳下的动作流：
   │   raw → postprocessed → admitted → FollowerReference → ExecutionFeedback
   └── 定位 ActionWindow 选窗、transition_retiming 整形、Runtime 轨迹生成与 MotionRuntime 跟踪中的拦截点
         │ (解除执行器误拒、速度过冲与等待死锁后，观察物理终态 ↓)
[Step 4: 仿真物理环境与评价器边界对齐]
   ├── 检查抓取/搬运/叠放中的接触物理（如自由物体 condim 扭转摩擦、轻物体求解器微颤）
   └── 检查任务评价器状态机在接触建立、拔离桌面、双持交接与释放过渡期的边界条件
```

### 排查铁律

1. **先定位首发物理事件**：按时间戳查找后端与运行端日志中的首个拒绝或停止原因（例如后端 `TRACKING_TIMEOUT` 停止后，运行端请求下一块常表现为 `STREAM_ANCHOR_UNAVAILABLE`，切勿把后果当根因）。
2. **区分模型能力与执行截断**：当机械臂看似不动或停在半途时，必须同时对比完整 60 点预测块与实际截取窗口（`ActionWindow`），不能仅凭视频表现断定模型未学会动作。
3. **用 Oracle Follower 隔离规划器怀疑**：将数据集未来 60 点真值直接送入生产 `generate_follower_plan` 与后端 `MotionRuntime`。若 Oracle Follower 100% 成功，即可排除“规划器本身无法执行任务轨迹”的假说。

---

## 2. 全链路故障现象与根因速查表

| 所属领域 | 故障现象与日志表现 | 真实根因 | 已排除的干扰假说 | 核心修复方法 |
| --- | --- | --- | --- | --- |
| **策略准入** (`learning`) | Marvin 开局第 3 块报 `POLICY_RPC_DATA_LOSS` / `left_joint7: arm prediction outside hard limits` | 示教 `left_joint7` 紧贴 `-1.5708 rad` 下限（仅差 `4.25e-7 rad`），线性头在未执行尾部（索引 46–50）轻微外推过冲 `0.005–0.008 rad` | 网络传输丢包、模型权重损坏 | 方案配置启用按轴有界输出准入 `max_prediction_corrections`（`left_joint7: 0.01 rad`），整块严格校验 |
| **时间融合** (`learning`) | 历史合法夹爪开度加权平均后报超出硬限位上界（当前 90C 夹爪为 `0.09 m`）；或抓取阶段夹爪关闭明显滞后 | 1. IEEE 754 浮点加权和产生尾数溢出（如早期 `0.08 m` 夹爪出现 `0.08000000000000002 m`）；<br>2. 时间融合保留旧的张开预测，延迟了当前帧要求的快速闭合 | 模型预测开度越界、夹爪控制反向 | 1. 融合结果钳制在当次参与样本的凸包（`[min, max]`）内；<br>2. 按绝对目标仿真时间戳对齐，默认基线 `model.postprocess: []`，按需在有序 `postprocess` 中声明 `temporal_ensemble` |
| **窗口调度** (`runtime`) | 短窗口（2 点或 5 点）下机械臂原地微动或停在阶段起点直至 `TASK_TIMEOUT` | 1. 极短窗口受零初速加速约束推进不足；<br>2. 数据集含 32%–47% 阶段末门控等待静止帧，单帧模型近端预测保持等待、中远端才展开动作 | 模型只会输出常数、视觉骨干失效 | 当前 `30 Hz` 基线采用 `target_count: 30`（`1.0 s`）跨过等待区；`chunk_stream.py` 的 `_prepare_window` / `_has_window_progress`（线性 `>= 0.003 m`、旋转 `>= 0.030 rad`）在静止时回退至同绝对时间戳且具净推进的历史预测（`policy.wait_advance_applied`） |
| **跟随规划** (`runtime` / `simulation`) | 中途报 `FOLLOWER_DEVIATION_EXCEEDED` 或 `FOLLOWER_HORIZON_EXCEEDED`（规划时域超出 3 s） | 1. 过渡重定时仅覆盖夹爪而未覆盖臂轴；<br>2. 单轴冲刺包络低估有界曲线偏差；<br>3. `marvin_follower_inference.yaml` 右臂预算误留为首帧静止测得的 `0.05 rad` | 继承 anchor 数值计算错误 | 全 16 轴启用仅限 Policy 的 `retime_action_window`；加入 `line_excess > 0.90 * budget` 触发；对称化 Marvin 左右臂偏差预算 |
| **动力学衔接** (`runtime` / `simulation`) | Marvin 交接时右臂大幅过冲 `0.26 rad`，触发 `FORBIDDEN_CONTACT: robot-robot contact 10.58 N` | 臂轴末点超出 1.0 s 内可减速到零的范围，Runtime 轨迹生成出 `>1.0 s` 曲线并在 `1.0 s` 截断，留下 `-0.7 rad/s` 初速度传入下一块导致无法刹停 | 模型预测轨迹本身要求撞击对侧手臂 | 在 `transition_retiming.py` 中对超界臂轴末点施加 `_stop_bounds`（确保单窗口末端可平稳减速至零） |
| **夹爪释放** (`runtime`) | 物块已入箱或叠放到位，但夹爪停在闭合态直至 `TASK_TIMEOUT` | 单帧模型在近端模拟 Teacher 等待稳定门控，张爪动作落在预测块远端，固定截取静止窗口持续滞留 | 夹爪执行器卡死、接触摩擦过大 | 结合训练期静止锚点过滤（`act_sample_filter.yaml`）与 `chunk_stream.py` 历史预测净推进回退（`policy.wait_advance_applied`）保持时序不变地跨过等待态 |
| **夹持跟踪** (`simulation`) | 稳定夹持方块期间报 `TRACKING_TIMEOUT` | 1. 闭合参考速度 `+5.3e-14 m/s` 落在零速度容差空隙；<br>2. 持物期间参考开度短暂微增（仍小于实测物块宽度且双指保持法向力），被旧逻辑当成释放过渡取消接触豁免 | 物理上发生滑脱或伺服失效 | 1. 统一零速度容差 `1e-9 m/s`；<br>2. 只要参考小于实测开度且满足双指同物体有效法向力与低指速，即維持有效夹持约束豁免 |
| **接触物理** (`simulation`) | 搬运中的方块绕夹持轴旋转，或堆叠静止期角速度跳变 | `condim=3` 缺少绕接触法向的扭转摩擦。静止期角速度跳变还可能与接触求解有关 | 结合手腕位姿、方块倾角与接触记录识别翻转来源 | 检查 `object_contact_dim`、求解器参数、方块角速度和连续稳定计时 |
| **评价与汇总** (`simulation` / `runtime`) | 1. Marvin 左手正常张开时误报 `HOLD_LOST`（B09）；<br>2. 空中独持 16 s 仍判 `left_airborne_stable=false`（B10）；<br>3. 离线汇总将 1.0 s 合法交接判为失败（B01） | 1. 双持成立后左手张开斜坡段仍被要求左指接触；<br>2. 桌面初触瞬间即锁死左手空中参考位姿，拔起微调后永久超差；<br>3. 离线汇总硬编码 `stable_elapsed_s >= 2.0` | 物理上真的丢物、空中晃动超标 | 1. 双持证明后持物职责移交右手；<br>2. 仅在离桌且达高度门槛时记录参考位姿；<br>3. 离线汇总直接消费 sidecar 冻结的成功事实 |

### Stack 三摄升频后的仿真渲染积压

- **定位。** 在三路 `640×480 @ 30 Hz` 的 Stack 示教试采中，质量统计为每路相机解码完整分割图，渲染积压导致观测过期、动作窗口错过时限。分段对比渲染排队、渲染耗时和发布耗时，可以把观测老化定位到仿真渲染侧。
- **修复与复测。** `SceneRenderer` 直接从 MuJoCo 分割 ID 像素统计对象面积，集成测试逐相机核对结果与完整分割图计数一致。只启用可见性计数的 Stack 试采中，渲染排队 p95 从 `558.2 ms` 降至 `2.8 ms`，渲染耗时 p95 从 `56.8 ms` 降至 `29.8 ms`，发布耗时 p95 约 `20.5 ms`。两局试采均合格，同种子的录制标签闭环回放返回 `TASK_SUCCEEDED`。 [渲染实现](../../simulation/mujoco/src/robot_backend_sim/common/render/rendering.py) · [可见性集成测试](../../tests/integration/test_scene_visibility.py)
- **背景合成与掩码。** 短测同时记录仿真时钟和实际发布时间。优化前，三摄合成虽然仍标记为 30 Hz 仿真采样，实际发布仅约 2.75 Hz。合成与可见性统计可共用分割 ID，PNG 掩码交给有界后台队列写盘。采用同一试采种子，单开合成和合成加掩码的两局均合格，实际发布分别为 29.80 和 29.77 Hz。组合模式的 2,073 张录制图像全部按后端实例、时钟 epoch 和相机帧号匹配到掩码。
- **真机证据边界。** TianJi 相机直接从 RealSense 取帧并去畸变，仿真分割解码积压限于上述 MuJoCo 路径。六秒实测窗口内，俯视、左腕、右腕分别收到 `179`、`180`、`180` 帧 `640×480` 图像，对应 `29.83`、`30.00`、`30.00 Hz`。这些数据覆盖相机采样频率，真机从采图到动作执行的延迟仍需单独实测。

---

## 3. 闭环验收

1. 按[根 README](../../README.md)执行 Teacher 试采，核对 `task_result.json` 的物理判定、MCAP 完整性和导出质量。
2. **试训权重只用于链路冒烟。** 核对模型加载、gRPC 会话、实际观测输入、动作块准入及跟随器反馈。试训局不纳入推理成功率统计。
3. **用合格示教验证完整执行链路。** 用录制时的方案和种子复位仿真。`tests/fakes/policy/` 从 `export/labels.json` 读取实际时戳和 `applied_positions`，按策略配方重采样为 30 Hz、60 点动作块，经 gRPC 送入 Runtime。运行时显式启用 `test_only`，核对选窗、跟随器接收、执行反馈、物理成功判据及 MCAP 完整性。记录来源 episode 和回放结果。
4. **用正式训练权重评估成功率。** 记录方案、模型、测试种子、`TASK_SUCCEEDED` 局数和首发失败原因。Stack 核对 14 项物理判据和连续 2 s 稳定窗口，Handover 核对空中交接顺序和入箱稳定窗口。

---

目录导航：[实践索引](README.md) · [数据与模型诊断](data-and-model-diagnostics.md) · [推理轨迹执行](inference-trajectory-execution.md) · [仿真物理与评价器](simulation-physics-and-evaluators.md)
