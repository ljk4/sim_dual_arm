# 推理窗口调度、过渡重定时与轨迹跟随控制

本文总结运行端（`runtime`）与仿真控制端（`simulation/motion`）在将 ACT 预测块转化为连续物理参考轨迹过程中的关键机制与故障修复经验。

---

## 1. 执行窗口选择与阶段末等待推进

### 1.1 执行窗口长度（`target_count`）设定

- **短窗口停滞机理**：
  1. **动力学首段约束**：在 2 点（`100 ms`）极短窗口下，即便完整 60 点预测块包含 `1.86 rad` 的大幅运动，受限于首段零初速加速约束，单次重规划生成的参考位移仅约 `0.0039 rad`。
  2. **等待区死锁**：由于单帧模型在阶段切换帧的近端预测保持等待姿态、中远端才展开运动，极短窗口每次仅截取等待段并在下一周期重复采样相似静止观测，导致机械臂原地死锁直至 `TASK_TIMEOUT`。
- **执行窗口**：Stack 与 Handover 共用 [`shared/robots/marvin/profiles/control/marvin_follower_inference.yaml`](../../shared/robots/marvin/profiles/control/marvin_follower_inference.yaml)，当前 `30 Hz` 基线配置 `target_count: 30`（`1.0 s`），为阶段切换提供前瞻目标。

### 1.2 时序不变静止推进（`policy.wait_advance_applied`）

当前实现位于 `chunk_stream.py`（`_prepare_window` 与 `_has_window_progress`，详见 [异步流式推理与静止推进](../features/异步流式推理与静止推进.md)）：

1. **新值优先**：比较锚点 `anchor.reference.positions` 与当前选中窗口末点 `selected[-1].positions` 的净位移；只要任意线性轴 `>= 0.003 m` 或旋转轴 `>= 0.030 rad`，整窗直接使用最新预测。
2. **同绝对时间戳历史回退**：若最新预测整窗静止，则从有界预测历史环中由新到旧查找首个完整覆盖目标绝对时间戳且满足净推进阈值的历史预测，按精确时间戳填充窗口目标并记录 `policy.wait_advance_applied` 事件（保持当前新鲜观测锚定）。
3. **静止保底与训练侧减等**：若全部历史预测均无净推进，则保持最新静止输出；配合 `act_sample_filter.yaml` 在训练期抽稀门控空等帧，降低单帧模型停滞概率。

---

## 2. 全 16 轴显式过渡重定时与可刹停边界

### 2.1 跨块预测跳变与不可达矛盾

在闭环推理中，相邻两次预测在交接时刻常因新观测更新或相位切换出现目标跳变（例如继承状态正在以 `-0.029 m/s` 闭合，新预测首点却要求跳至 `0.081 m` 张开；或臂轴跨块目标突变超出单步可达范围）。此时即便替换规划器，从继承 `(q_0, v_0)` 按最大速度 $v_{\max}$、最大加速度 $a_{\max}$ 积分得到的宽松可达包络仍与目标存在不可避免的超预算偏差，直接提交必然触发 `FOLLOWER_DEVIATION_EXCEEDED` 或 `FOLLOWER_HORIZON_EXCEEDED`。

### 2.2 全 16 轴目标整形与 `_stop_bounds` 减速约束

在 `shared/common/python/trajectory/src/robot_trajectory/transition_retiming.py` 中实现显式执行目标整形，并遵循以下边界准则：

- **职责隔离（仅限 Policy）**：仅在 `PolicyStreamRunner._retime` 中对全部 16 轴启用，基类 `ContinuousStreamRunner._retime` 返回 `None`。Teacher 路径严格保持原始 60 点目标不变，不触发任何目标改写。
- **双重触发条件**：对每个自由度计算从继承状态 `(q_0, v_0)` 出发的宽松可达区间 `[lower(t_k), upper(t_k)]` 以及朝末点的匀速直线插值。当选中点超出可达包络（`excess > budget`），或原目标相对直线插值的偏离超过 `0.90 * budget`（为固定窗口内受限曲线的偏差留出余量，如 `0.01002 m > 0.01 m`）时触发重定时，将选中点重定时为：
  $$p'_k = \operatorname{clip}\!\left(q_0 + \frac{p_{\text{last}} - q_0}{W} t_k,\; \text{lower}(t_k),\; \text{upper}(t_k)\right)$$
- **非最终块可刹停边界（`_stop_bounds`）**：
  - **问题根因**：臂轴最大速度为 `0.8 rad/s`、最大加速度为 `1.0 rad/s²`，从满速减速到零需要 `0.8 s`（`0.32 rad` 制动距离）。若模型给出的窗口末点超出 `1.0 s` 窗口内可减速停止的范围，规划器会生成总长 `> 1.0 s` 的完整曲线并在 `1.0 s` 交接点截断导出，在交接点留下高达 `-0.7 rad/s` 的未减速速度传入下一块，导致机械臂在交接处大幅过冲 `0.26 rad` 撞击对侧手臂（`FORBIDDEN_CONTACT`）。
  - **修复机制**：在重定时阶段对超界臂轴末点施加 `_stop_bounds` 约束，确保窗口末点处于单窗口内可平稳减速至零的区间内，从根源上消除截断高速过冲。
- **审计可追溯**：每次触发均发出结构化事件 `follower.chunk_retimed`（记录轴名、原始/适配首末点、原超差量与偏差预算），原始模型预测仍完整保存在策略侧 NPZ 中。

---

## 3. 跟随偏差预算设定与三类容差区分

### 3.1 左右臂偏差预算对称化

`marvin_follower_inference.yaml` 早期仅根据第 1 帧观测（左臂运动、右臂静止）标定，导致左臂偏差预算设为 `[0.30, 1.30, 0.52, 0.98, 0.55, 0.44, 1.51]`，而右臂被遗留在极紧的 `[0.05, 0.05, 0.05, 0.05, 0.10, 0.05, 0.05]`。当第 14 秒后右臂开始大幅运动接物时，立即因 `0.051 rad > 0.05 rad` 被拒绝或被过度裁剪失步。双臂协作任务必须根据完整任务全程的活动范围，将左右臂偏差预算配置为对称的合理区间（如 `[0.50, 1.30, 0.52, 0.98, 0.80, 0.50, 1.51, 0.02]`）。

### 3.2 严格区分三类不同物理意义的阈值

在配置与排查时，严禁混用以下三类阈值：

| 阈值名称 | 所在层级与配置文件 | 物理意义 |
| --- | --- | --- |
| **动作准入修正上限** (`max_prediction_corrections`) | 学习端 `configs/learning/policy*.yaml` | 允许对模型原始预测超出机器人硬限位的微小尾数/外推过冲进行裁剪的最大幅度（如 `left_joint7: 0.01 rad`、夹爪 `0.005–0.03 m`） |
| **跟随目标-参考偏差预算** (`max_target_deviations`) | 控制端 `profiles/control/*_follower*.yaml` | 分段多项式轨迹受最大速度/加速度限制无法瞬时跳变到策略分段折线时，允许平滑参考偏离执行目标折线的最大包络 |
| **参考-实测跟踪容差** (`position_tolerance` / `tracking_timeout`) | 控制端 `MotionRuntime` / `gripper_contact.py` | 底层 PD 伺服实测位置落后于平滑参考曲线的允许误差及超时保护阈值（2.0 s） |

---

## 4. 轨迹提交、复位稳态与停止原因保留

### 4.1 轨迹提交与后端安全制动

Runtime 以继承的位置和速度生成受限分段多项式，在约定时刻交接。`SubmitFollower` 携带原始动作窗与系数。仿真后端校验和采样生效轨迹，并在停止或跟踪异常时本地制动。

### 4.2 复位后瞬态等待与准备竞态处理

- **复位后 `3.0 s` 稳定等待**：仿真复位刚完成时，PD 阻尼收敛过程会使极早期关节状态偏离示教训练集的稳定待机分布。运行端配方默认设置 `startup_settle_sim_ns: 3000000000`（`3.0 s` 仿真时间），待机械臂完全静置后再采样首帧观测并启动任务计时。
- **`PrepareTask` 有界幂等重试**：复位刚结束立即调用 `PrepareTask` 偶发返回 `TASK_NOT_QUIESCENT`，运行端在总墙钟期限内对该状态码执行有界幂等重试，其余错误立即中止。

### 4.3 保留首次物理停止原因

- **后端提前冻结物理原因**：`worker_owner.py` 在进入 `STOPPING` 阶段时即刻将物理停止原因（如 `TRACKING_TIMEOUT`、`FORBIDDEN_CONTACT`）交给任务评价器，`Stop/Release` 清理先记录已有控制事实，防止真实原因被后续 `CONTROL_STOPPED:RUNTIME_SHUTDOWN` 掩盖。
- **运行端回查原命令终态**：当运行端请求后继锚点失败（收到 `STREAM_ANCHOR_UNAVAILABLE`）时，主动查询原流式命令状态；若后端已停止或失败，提取并报告原始物理原因（如 `TRACKING_TIMEOUT`）。

---

## 5. 跨端提前切换重规划（R2）探索与收敛结论

在排查臂轴 `FOLLOWER_DEVIATION_EXCEEDED` 期间，曾离线验证过“当新预测在原交接点 $H$ 不可达时，在活动参考的更早时刻 $S \in [S_{\min}, H)$ 撤销剩余 92%–95% 计划并提前重规划（R2 契约）”的候选方案：

- **离线运动学结论**：在同时要求新参考满足自身期望折线（own 门）与原交接点 $[H, T]$ 期望折线（原曲线门）的双预算硬门下，6 个历史拒绝样本虽可通过 20 ms 粗扫 + 2 ms 细化找到可行切换点 $S$，但需引入 `selection_origin_ns`、替换 token 幂等状态机、`CHUNK_REVOKED` 审计与跨端协议扩展。
- **最终工程收敛**：通过 `oracle_follower` 真值回放（100% 成功）与闭环对比证实，固定交接点执行器已满足任务要求；臂轴与夹爪拒绝的真实根因是**过渡重定时未覆盖臂轴、缺少单窗口可刹停边界 `_stop_bounds` 以及 Marvin 右臂预算配置不对称**。完成上述对称修复后闭环成功率达 80%，生产代码保持固定交接点契约。

---

## 6. 长时手柄遥操流式控制、浮点时间漂移与触觉反馈排错

本节归档纯手柄遥操（`scripts/teleop.sh`，无单局时长上限、2 点 `100 ms` 短块流式控制）在长时实操中暴露并修复的四类典型问题。

### 6.1 MuJoCo `float64` 时间累加漂移引发 `STREAM_START_MISSED`

- **现象与证据**：纯手柄不限时连续运行至约 **4 分 17 秒（`257.208 s`）** 后，新启动的控制段立即报 `STREAM_START_MISSED` 并锁入后端 `FAILED`，后续每次按下 `LT` 均返回 `STREAM_ANCHOR_UNAVAILABLE: get_stream_anchor`。后端事件日志中 `sim_time_ns` 出现 `261010000001`（偏离整 `2 ms` 网格 `+1 ns`）。
- **根因**：MuJoCo 底层每步按 `float64` 累加 `data.time += 0.002`，在跨越 $2^8 = 256\text{ s}$ 指数边界后的第 `128,604` 步累积误差达到 `+0.5 ns`，导致 `round(data.time * 1e9)` 产生 `+1 ns` 偏移；而 `MotionController._step_stream_start` 用严格相等 `application_sim_ns == first.start_backend_time_ns` 判定流式起点，`+1 ns` 直接误判错过起点。
- **修复与回归**：在 `simulation/mujoco/src/robot_backend_sim/common/motion/motion_controller.py` 的 `_apply_and_measure` 中，每次 `mujoco.mj_step` 后立即将 `data.time` 归正为 `(application_sim_ns + self._step_ns) / 1_000_000_000.0`（在整数网格下至少可保 50 天零漂移），并补充集成回归用例 `test_stream_start_survives_long_run_float64_time_drift`。

### 6.2 微分 IK 欧拉步进满额加速度导致 `FOLLOWER_INFEASIBLE`

- **现象与证据**：推/松摇杆减速或突然变向时频繁触发 `SEGMENT_FAULT`（2 分钟内 7 次）；离线复现脚本在连续推进至第 52 块变向时稳定抛出 `FOLLOWER_INFEASIBLE: joint 'right_joint4' has no bounded curve within 1000000000ns`。
- **根因**：`TeleopController.step` 原采用后向欧拉 `next_q = self.q + next_v * dt` 并使用满额 `1.0 * max_acc` 截断速度。减速时一步请求的位移 $\Delta q = v_1 \Delta t$ 低于 C1 有界加速度曲线在 `100 ms` 内的物理可达下界 $\frac{v_0 + v_1}{2}\Delta t$，导致 `generate_follower_plan` 无解。
- **修复与回归**：在 `shared/common/python/teleop/src/robot_teleop/controller.py` 改为物理一致的**梯形积分** `next_q = self.q + 0.5 * (self.v + next_v) * dt`，内部规划采用 `0.75 * max_acc` 加速度裕度与精确离散梯形制动包络（继承高速临近硬限位时保留满额制动避免超限）。离线 2,000 块极限随机变向与夹爪翻转压测 0 失败、0 展期，并固化为单测 `test_chained_two_target_follower_chunks_remain_feasible_under_reversals`。

### 6.3 观测等待超时大于控制块时长引发 `UNDERRUN` 与失效态误续段

- **现象与证据**：短段快速启停后偶发 `chunk 1` 结束未收到 `chunk 2` 触发 `UNDERRUN` 锁死后端；此外多次 `SEGMENT_FAULT` 结束后 36 ms 内未经松开 `LT` 即自动发起新段。已排除相机常态帧率不足（实测 40/40 完整四流同步，最大滞后 `7.8 ms`）。
- **根因**：
  1. `control_node.py` 的 `fresh_observation_for_anchor` 固定设置 `timeout_s=0.15`（`150 ms`），大于整个 `100 ms` 块时长，单次同步抖动即耗尽交接提前量（`min_lead_s=0.02`）引发 `UNDERRUN`；
  2. 多处调用 `self.input.invalidate()` 后未同步清空 `self.state`，导致 `_begin_segment()` 在下次 50 ms `_tick()` 前读到旧的 `state.enabled=True` 误续新段。
- **修复**：将观测等待预算动态收敛为交接前保留 `40 ms` 裕度且上限 `30 ms`，超时立即回退复用最新缓存观测（远小于后端 `500 ms` 容忍上限）；所有 `invalidate()` 处同步重置 `self.state = InputState(fresh=self.state.fresh)`，并在 `UNDERRUN`/`STREAM_START_MISSED`/`STREAM_ANCHOR_UNAVAILABLE` 中断提示中明确引导按 `View` 复位仿真。

### 6.4 触觉震动（`constrained`）误触发收敛与 `LT + RB` 姿态段滞后分析

- **现象与修复**：原 `TeleopController.step` 以 `not allclose(next_v, desired, atol=1e-10)` 置位 `constrained`，导致正常起步加速、松杆减速、步长限速及夹爪开合全程误震；现收敛为仅对工作空间 AABB 边界、跟踪误差上限、臂关节硬限位制动包络及奇异值 `< 0.01` 触发震动，并为 `_rumble` / `rumble` 补齐锁保护。
- **`LT + RB` 姿态段残余震动机理（参数与构型量化结论）**：
  - 在 `teleop.yaml` 当前参数（`angular_speed_rad_s: 0.35`、`max_joint_step_rad: 1°/50ms ≈ 0.349 rad/s`、`tcp_xyz: [0, -0.244, 0]`、`rotation_gain: 2.0`、`max_rotation_error_rad: 0.2`）下，平动 X/Y/Z 仅需 `0.35x–0.82x` 单步关节限速（不饱和），而原地绕 TCP 做 `0.35 rad/s` 旋转时雅可比逆解需 `right_joint7` 达到 `0.527 rad/s`（Pitch，`1.51x` 限速）与 `0.634 rad/s`（Yaw，`1.82x` 限速），且纯比例控制稳态滞后达 $\omega / K_r = 0.175\text{ rad}$。
  - 因此按住 `LT + RB` 推满杆约 `0.9 s` 后虚拟姿态即触及 `max_rotation_error_rad = 0.20 rad` 防饱和钳位并持续震动；在高远初位（`x=0.795 m, z=1.088 m`）继续纯原地低头超 `40°–55°` 后，才会进入真实构型瓶颈（TCP 位置滞后 `0.03 m`、`right_joint7` 逼近限位、奇异值跌破 `0.01`）。后续若需消除自由空间旋转震动，可按真机安全包络将 `angular_speed_rad_s` 匹配至不超限区间（约 `0.20 rad/s`）或同步放宽 `max_joint_step_rad` 与 `rotation_gain`。

---

目录导航：[实践索引](README.md) · [全链路闭环排查](closed-loop-triage.md) · [数据与模型诊断](data-and-model-diagnostics.md) · [仿真物理与评价器](simulation-physics-and-evaluators.md)
