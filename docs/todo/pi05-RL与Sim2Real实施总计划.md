# $\pi_{0.5}$ VLA、强化学习（RL）与双臂强接触 Sim2Real 实施总计划

本文是 `sim_dual_arm` 当前阶段的**唯一权威实施总计划（SSOT）**，整合了天机（TianJi）双臂平台已定型的 **Real2Sim 视觉与频率升级方案**、**$\pi_{0.5}$ VLA 训练/跨机推理与 Co-training 架构**、**独立强化学习端 `learning/rl/` 三位一体设计与 Colab 大内存方案**，以及**新双臂强接触任务（装配 / 擦拭）从仿真到真机闭环的分阶段交付路线与验收门禁**。

> **执行准则**：所有开发与收敛严格遵循仓库 [`AGENTS.md`](../../AGENTS.md)（`§0` 全局红线与双阶段 Git 闭环：`dev/<topic>` → 实测验收请示确认 → `norm/<topic>` → 回归验收请示确认 → `squash` 合入 `main`）。

> **实施顺序**：各阶段先完成工程实现、接口和短 `smoke` 验收；所有阶段的工程交付完成后，再统一执行文末 **§6** 的完整训练、大规模采数、效果对照和真正 Sim-Real 实测。短 smoke 可复用工作站现有环境，运行前明确步数、批量与时间预算。阶段五仍按已选子主题立项纳入。工程验收保持原物理、动作、安全和数据质量契约，长训练的效果指标只在 §6 验收。

---

## 1. 现状基线与总进度看板

### 1.1 已就位基线（当前 `main`）

- **四维正交解耦骨架**：`shared/robots/marvin/` 本体资产、`shared/scenarios/<robot>/<backend>/<task>/` 三层方案绑定、`output/<robot>/<backend>/<task>/{datasets,models,logs,debug}/` 产物隔离、`./env.sh` 四容器（`runtime`、`mujoco`、`lerobot`、`tianji`）。
- **天机 Real2Sim 几何与伺服对齐**：422 mm 物理肩宽 URDF、FK 对账 `< 0.004 mm`、90C 四连杆 + 软指垫解析几何、3 路 RealSense（`cam_high`、`cam_left_wrist`、`cam_right_wrist`）`cv2.remap` 去畸变居中重投影、双臂/夹爪 Sys-ID 伺服延迟步进层（`ServoDynamicsFilter`）、Mirror/Lockstep/Compare HUD 实时对照。已采用用户接受的标定候选；右腕独立复验为 `3.204 px`，原 `<3 px` 门槛未通过，处置见 §1.2（实测档案见 [real2sim-tianji-calibration.md](../experiments/real2sim-tianji-calibration.md) 与 [纯手柄遥操与Real2Sim实时对照.md](../features/纯手柄遥操与Real2Sim实时对照.md)）。
- **现有策略与源码资产**：公共 `policy_serving`、多槽位 binding、无损 PNG Parquet、ACT 与 Pi05 离线服务及短训底座已通过工程验收；受保护离线源码 [`third_party/src/lerobot-act-v0.6.1/`](../../third_party/src/lerobot-act-v0.6.1/src/lerobot/policies/pi05/configuration_pi05.py) 已内置完整 PyTorch 版 `pi05`（流匹配、相对动作、`QUANTILES` 归一化、`224×224`、`RTCConfig`）；[`policy.proto`](../../shared/common/interfaces/policy/policy.proto) 已包含 `Observation.task_text` 与 `JPEG_RGB8` / `PNG_RGB8` 编码枚举；[`rendering.py`](../../simulation/mujoco/src/robot_backend_sim/common/render/rendering.py) 已内置 `render_segmentation`。

### 1.2 总进度跟踪表（每完成一阶段同步勾选与记录分支/证据）

| 阶段 | 核心目标 | 建议开发分支 | 状态 |
| :--- | :--- | :--- | :--- |
| **阶段一** | 机器人级通用底座：光照/阴影修复 + 木纹/背景墙/分割实景背景合成 + 全仓 `30 Hz / 640×480` 升级 + 三层 DR + 通用双指接触力提取 | `dev/sim-visual-30hz-640x480` | `[x] 开发与规范验收已确认，已合入 `main` |
| **阶段二** | 公共 `policy_serving` 上提 + 多槽位 `binding` + 扩展无损 Parquet + 内置 LeRobot `pi05` 适配、跨机 gRPC 推理与 Sim-Real Co-training 管线 | `dev/lerobot-pi05-serving-cotrain` | `[x]` 工程开发与规范验收已确认；§6 延期项独立验收 |
| **阶段三** | 零 ROS `rl_env` + `learning/rl/` + 新双臂强接触任务建模 + RL 更新与并行 EGL 采数短 smoke | `dev/rl-teacher-contact-task` | `[ ] 未开始` |
| **阶段四** | 真机硬件/道具标定 + 遥操录制与导出入口 + Co-training 部署和四步漏斗工具链 | `dev/tianji-pi05-sim2real` | `[ ] 未开始` |
| **阶段五（后续扩展）** | 独立视觉 RL 策略、宏步残差后训练器、真机 4 路视触觉转通用接触力融合、工作站“边拖边录 + 脚踏板”采集导入 | 按子主题独立立项 | `[ ] 规划预留` |

**阶段一验收记录（2026-12-04）**

- 实验室主机完成只读 Mirror / Compare HUD 实测。三路 `640×480` 真机图像在 10 秒内分别达到 `29.7 / 29.9 / 30.0 Hz`（高位、左腕、右腕）。296 组完整真机观测中有 290 组（`98.0%`）与仿真状态及三摄图像按同一源时间戳配对。[同步统计](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/metrics.json) · [高位对比](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/cam_high_side_by_side.png) · [左腕对比](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/cam_left_wrist_side_by_side.png) · [右腕对比](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/cam_right_wrist_side_by_side.png)
- 用户确认接受实景背景差异，并采用留存标定数据优化后的最佳候选。右腕独立复验最大逐点重投影误差为 `3.204 px`，原定 `< 3 px` 门槛未通过。[标定复验记录](../experiments/real2sim-tianji-calibration.md#L115)
- 仿真视觉验收留存了光照修复、三场景背景合成和 DR 确定性对比图。[光照对比](../../output/_system/debug/pi05_stage1_lighting/comparison.png) · [三场景背景](../../output/_system/debug/pi05_stage1_background/three_scenes.png) · [DR 确定性](../../output/_system/debug/pi05_stage1_dr/determinism.png)
- Stack 和 Handover 各获两局合格试采，分别生成 ACT smoke 模型。两任务的 smoke 模型均运行闭环至超时并完成录制。以各自试采标签回放的闭环均返回 `TASK_SUCCEEDED`。[Stack 闭环产物](../../output/marvin/mujoco/stack/debug/pi05-candidate-pilot.qReuoOPw/) · [Handover 闭环产物](../../output/marvin/mujoco/handover/debug/pi05-candidate-pilot.0gs4IE3b/)
- 12 月 4 日候选版复验中，`mujoco` 通过 659 项，跳过 1 项缺少 SDK 的协议检查。`runtime` 通过 80 项，另补验 2 项协议检查。`lerobot` 增量验证通过 4 项。`tianji` 的 109 项离线验证于 12 月 3 日通过。
- `norm/sim-visual-30hz-640x480` 基于 `87b1740` 完成规范收敛。四端增量验证通过，MuJoCo 428 项、Runtime 367 项、LeRobot 198 项（含 50 条合成数据转换）、TianJi 离线 109 项。Stack 和 Handover 的四步闭环沿用开发阶段实测证据。
- 同种子下，空桌、Stack、Handover、训练 DR 和 OOD 的三摄共 15 路图像逐像素一致。禁止导入 `rclpy` 后，核心场景与渲染仍可运行。两任务的 `500/1000 ms` 执行窗均为 `2 ms` 和 `10 ms` 控制网格的整数倍。[渲染对比图](../../output/_system/debug/pi05_stage1_norm/visual/render_comparison.png) · [像素对比统计](../../output/_system/debug/pi05_stage1_norm/visual/render_comparison.json)

**阶段二开发验收记录（2026-12-07）**

- 公共 `policy_serving` 与多槽位 binding 已落地，公共包保持零 `rclpy`。Stack/Handover 的 ACT smoke 模型均完成真实闭环与录制；smoke 超时不作为任务成功。
- 两任务无损 PNG Parquet 全量像素及分片大小核对通过；可选四指 XYZ 接触力经实际 MCAP、标签和 Parquet 全量逐元素比对一致。多源真实 Sim 抽样 10,000 次，实际消费 7,509 / 2,491，作为加权机制证据。[无损数据证据](../../output/_system/debug/pi05_stage2/m3-real-parquet.json) · [多源采样](../../output/_system/debug/pi05_stage2/m6-real-sim-mix.json)
- 无 DR 与完整 DR 均具备两局合格 pilot；OOD 配方、固定 seed 入口和实际场景渲染通过。对应容器回归合计 1,360 passed、1 skipped。[本地增量验收](../../output/_system/debug/pi05_stage2/m8-local-acceptance.md)
- 工作站真实 Pi05 完成 2 步 GPU 优化、保存与严格离线重载 `[1,50,16]`，以该模型完成三端同机有限 3 块闭环，最大观测年龄与最小准入余量均为 174 ms，三摄 153/153 组精确同步。[短训与同机闭环](../../output/_system/debug/pi05_stage2/m10_workstation/acceptance.md)
- 开发基准为 `c06e553`，规范分支为 `norm/lerobot-pi05-serving-cotrain`。阶段二工程门禁已覆盖；完整训练、真正 Sim-Real、跨机长期稳定性与性能目标保留在 §6。

**阶段二规范验收记录（2026-12-07）**

- 完成 Pi05 块长 SSOT、ACT 引擎按需导入、公共服务重复校验清理及格式收敛；保持既有动作、物理、质量、安全和握手契约。
- 对应容器通过 Learning/shared 526项、Runtime 394项、MuJoCo/场景集成447项，合计1367 passed、1 skipped；阶段相关95个Python文件静态检查通过。
- 两任务四步链路均已覆盖。Stack沿用M8合格pilot及其两步ACT原模型，补齐当前代码GPU闭环与seed1000标签回放；Handover新采seed3100/3101合格2/2、无损转换856/841帧、真实GPU两步ACT短训、同模型闭环及seed3100标签回放。真实短模型均正常退出并完整录制，任务因smoke预算超时；两次标签回放均通过 `TASK_SUCCEEDED` 和全部物理条件。
- 规范代码严格离线重载已有Pi05 step2模型并完成一次 `[50,16]` GPU推理，确认未加载ACT引擎。临时业务进程、录制、模型、台账和源码/SDK副本已回收，工作站环境及原有服务保留。[规范验收报告](../../output/_system/debug/pi05_stage2/norm/acceptance.md) · [两任务原始判据](../../output/_system/debug/pi05_stage2/norm/evidence/gates.json)
- 用户已确认规范结果并授权提交、合入；本次工程交付完成。§6 完整训练及最终实测继续保持未验收。

---

## 2. 已定型核心架构与技术共识

| 维度 | 定型决策与强制约束 |
| :--- | :--- |
| **1. 首发 Sim2Real 目标任务** | 新建**双臂强接触操作任务**（装配或擦拭类）；先完成机器人级通用底座与 $\pi_{0.5}$ 全链路底座（期间并行敲定实物道具与流程），待道具参数实测就位后立刻建模。 |
| **2. 观测与通用力扩展边界** | 部署态 $\pi_{0.5}$ 严格保持 **`3 路 RGB + 16 维关节/夹爪`**（零改动复用预训练视觉接口）；同时**建立通用手指接触力抽象**（左右双指 3D 法向+切向合力）：仿真侧通过 `finger_pad_body_ids` 直接从 MuJoCo 提取，**即刻服务强接触评价器与特权 RL-as-Teacher**；真机侧后续由 4 路 DeepTouch 视触觉图像转换为同语义通用力向量，现阶段不参与 $\pi_{0.5}$ 训练。 |
| **3. 统一频率与分辨率契约** | 按“零历史包袱”原则**全仓统一升级 `marvin` 为 `30 Hz` + `640×480`**（含空桌、`stack`、`handover` 与新任务，同步更新配置、标定摘要与测试，不保留 20 Hz / 320×240 兼容双轨）。真机端仍保留 `cv2.remap`（输出 `640×480`，主点居中 `(320.0, 240.0)`，去畸变并严格对齐 MuJoCo `fovy 42°/60°`），并支持锁定 RealSense 曝光与白平衡。 |
| **4. 视觉改造与 DR 档位** | **MuJoCo 渲染修正 + `render_segmentation` 实景背景合成 + 完整三层 DR**：消除双重硬阴影、调柔和漫反射、实拍无缝木纹桌面贴图、浅色背景墙/地板、基于分割掩码将真实实验室空景合成到虚空背景像素，并配置完整三层 DR（视觉/几何/动力学与初始位姿）及独立 Sim2Sim 视觉 OOD 测试档。 |
| **5. $\pi_{0.5}$ 底座与离线边界** | 直接复用 [`third_party/src/lerobot-act-v0.6.1/`](../../third_party/src/lerobot-act-v0.6.1/src/lerobot/policies/pi05/configuration_pi05.py) 内置 PyTorch `pi05`。预训练权重（`pi05_base`）与 PaliGemma tokenizer 预先离线存放在 `third_party/weights/`，代码严格以本地路径离线加载（`local_files_only=True`），严禁联网自动下载兜底。 |
| **6. 跨端动作与控制契约** | 跨端 [`policy.proto`](../../shared/common/interfaces/policy/policy.proto) 维持 16 维物理绝对 `joint_position` 动作块，透传 `Observation.task_text` 并启用可选 `JPEG_RGB8` / `PNG_RGB8` 压缩。`Pi05Adapter` 内部采用 **`chunk_size=50`**（30 Hz 下约 `1.67 s`）、**相对关节增量**（`use_relative_actions=true`，`relative_exclude_joints=["left_gripper_width", "right_gripper_width"]`）、`QUANTILES` 归一化、`224×224` `resize_with_pad`，预留 `RTCConfig` 开关。 |
| **7. RL 三位一体与主线优先级** | 新建独立学习端 `learning/rl/`（基于 `TorchRL` + `TensorDict`，`./env.sh` 注册 `rl` 容器）。先实现 **角色一（RL-as-Teacher 特权自动示教与并行采数）** 的接口与短 smoke，再按已选子主题实现 **角色二（独立视觉 RL 策略）** 与 **角色三（宏步残差后训练器）**；Colab 完整收敛训练与规模化采数在 §6 统一执行。 |
| **8. 公共策略服务与多范式绑定** | 将 `PolicyService`、`ChunkedPolicyPipeline` 与 `PolicyModelAdapter` 上提至 `shared/common/python/policy_serving/`，供 `lerobot`（ACT / $\pi_{0.5}$）、`rl` 与未来 VLA 共用。`binding.yaml` 升级支持按范式命名的多槽位字典（`learning.act`、`learning.pi05`、`learning.rl`，在线 RL 槽位不强依赖前置 `dataset`），产物平级归入 `models/<范式前缀>_<YYYYMMDD_HHMMSS>/`（`act_*`、`pi05_*`、`rl_*`、`act_post_*`）。 |
| **9. 统一无损数据集契约** | 扩展版 LeRobot Parquet 分片作为唯一权威数据集格式：支持内嵌**无损 PNG 字节列**（256 MB 分片、像素 100% 无损），统一写入 `observation.state`、`observation.velocity`、`action`、**双臂末端 EE 6D 位姿**、`task` 自然语言指令、`reward` / `done` 以及可选通用接触力诊断列，既可直接供 ACT / $\pi_{0.5}$ / RL 消费，也可通过 `pyarrow` 无损转换为任意外部 VLA 格式。 |
| **10. 算力部署与微调范式** | 工作站现有 GPU 环境可执行短 smoke 和 `PolicyService` 推理；完整训练与正式 Sim-Real 效果验证在 §6 统一安排。`runtime` 优先经局域网连接；跨机尾延迟暂不能收敛时，可先将 `runtime`、仿真后端和策略服务放在工作站同机完成工程验收，并把跨机限制登记到 §6。Colab 恢复后按实测耗时选择固定版本资产直接下载、已有缓存或 Drive，训练/推理仍保持离线加载。 |

### 全系统训练—同步—部署全景拓扑

```mermaid
flowchart TD
    subgraph Cloud["学习侧 GPU (工作站短 smoke / Colab完整训练，核心ROS-free)"]
        SimCore["纯 Python 物理、渲染、DR 与通用接触力核<br/>(robot_backend_sim 物理 + evaluator + reward)"]
        RLTeacher["RL-as-Teacher<br/>(工程/短 smoke 先验收，完整训练见 §6)"]
        DataGen["多进程 EGL 640x480@30Hz 渲染 + DR + 分割背景合成<br/>扩展无损 Parquet；正式规模采数见 §6"]
        Pi05Train["pi0.5 混合训练入口<br/>(工作站短 smoke；云端完整训练见 §6)"]
        RLFuture["后续扩展: 独立视觉 RL / 宏步残差后训练"]

        SimCore <-->|"特权位姿 + 通用接触力"| RLTeacher
        RLTeacher --> DataGen --> Pi05Train
        SimCore -.->|"可选扩展"| RLFuture
    end

    subgraph Sync["源码、离线资产与产物同步 (直接下载 / 缓存 / Drive 按耗时选择)"]
        Assets["固定 revision 基础权重与tokenizer<br/>显式准备后离线加载"]
        RealData["真机遥操数据接口 (640x480@30Hz)<br/>正式数据与真实 Sim-Real 实测见 §6"]
        Models["output/robot/backend/task/models/ (pi05_* | act_* | rl_*)"]
    end

    subgraph Lab["实验室工作站 (24GB+ GPU) 与本机/真机闭环"]
        Serve["公共 gRPC PolicyService (policy_serving :50051, 可选 JPEG/PNG)"]
        Runtime["runtime/ros2 (30Hz 异步流式调度 + 安全护栏)<br/>本机或工作站同机；跨机限制登记 §6"]
        Backend["simulation/mujoco 仿真 或 hardware/tianji 真机"]

        Serve <-->|"局域网/本地 gRPC"| Runtime <-->|"ROS 2"| Backend
    end

    Assets --> Pi05Train
    RealData --> Pi05Train
    Pi05Train --> Models --> Serve
    RLFuture -.-> Models
```

---

## 3. 关键底线与必须严守的 Real2Sim/RL 协同准则

以下五项底层工程准则贯穿全部阶段，任何新代码与重构不得破坏：

1. **物理、运动学、渲染与评价层 100% 零 `rclpy` 依赖**：`scene_base`、`assembly.py`、`io.py`、IK 求解、`SceneRenderer`、`evaluator.py`、`reward.py` 与 `rl_env` 的导入链严禁触碰 ROS 2（ROS 适配严格收敛在 `common/ros/`），保障 Colab 无 Docker 高频直连导入。
2. **语义化末端与接触句柄**：任务评价器、奖励函数与接触力提取一律消费 `scene.indices.robot` 暴露的语义句柄（`tcp_site_ids`、`finger_pad_body_ids`、`pad_aperture_m`、`arm_collision_body_ids`），严禁硬编码具体 URDF Link 名。
3. **跨端唯一伺服步进层**：ROS 仿真后端与 Colab `rl_env` 必须共用纯 Python `ServoDynamicsFilter`（双臂/夹爪纯延迟、APEX 单周期限幅、90C 行程与死区），并在 DR 开启时支持延迟微扰。
4. **30 Hz 与底层控制网格严格整除**：
   - 真机 `hardware/tianji` 控制环为 `100 Hz`（`control_grid_ns = 10_000_000`），仿真 `mujoco` 物理步长为 `500 Hz`（`control_grid_ns = 2_000_000`）；
   - `30 Hz` 单帧周期（`1/30 s`）不直接整除 `10 ms` 或 `2 ms`，因此流式下发窗口点数统一取 **`15` 步（`500 ms`）或 `30` 步（`1000 ms`）**（均为 `10 ms` 与 `2 ms` 的整数倍），确保轨迹计划总时长严格通过 `plan.duration_ns % duration_grid_ns == 0` 校验；
   - 真机后端采样按 `30 Hz` 相位累加器（或 RealSense 原生 `30 fps` 节拍）触发，仿真后端配置 `capture_hz: 30.0`。
5. **结构化 `TaskObservation` 单一数据源（SSOT）**：物体 6D 位姿与线/角速度、TCP 相对几何、双指通用法向/切向接触力及阶段误差统一由 `capture_task_observation(scene)` 产出，作为评价器、RL 奖励与特权观测的唯一权威来源。

---

## 4. 分阶段详细实施清单与验收门禁

### 阶段一：机器人级通用视觉、`30 Hz / 640×480`、三层 DR 与通用接触力底座

- **开发分支**：`dev/sim-visual-30hz-640x480`（收敛分支 `norm/sim-visual-30hz-640x480`）
- **阶段定位**：完全在现有底座上完成，不阻塞于新任务实物道具到位；阶段一收口后即可在 Compare HUD 直接验收真仿视觉与 30 Hz/640×480 重投影对齐。

#### 1.1 渲染光照与双重硬阴影修复
- 修改 [`scene_base.py`](../../simulation/mujoco/src/robot_backend_sim/marvin/scene_base.py#L199-L215) 中 `add_marvin_lights(spec)`：
  - `fill_light` 显式设置 `castshadow=False`，彻底消除两盏平行光叠出的双层锯齿黑影；
  - 提升整体漫反射基调（配置 `spec.visual.headlight` 的 `ambient`/`diffuse`，压低 `specular`），降低 `key_light` 的 `diffuse` 并调整入射方向更接近实验室顶棚漫射光；
  - 增大 shadow map 分辨率或默认采用极弱/可开关阴影，让 `castshadow` 可由场景配置与 Visual DR 控制。

#### 1.2 桌面木纹贴图、背景墙/地板与分割实景背景合成
- **桌面贴图与材质**：从无遮挡真机桌面实拍制作无缝平铺浅灰木纹纹理资产（置于 `shared/robots/marvin/` 对应视觉资产目录），在 `add_marvin_table` 中为 `table_top` 绑定材质并校准 `specular`/`shininess`，替换纯褐色纯色桌面。
- **背景几何消纯黑**：在场景装配中增加浅色实验室地板与后墙（或 skybox）配置，消除 `cam_high` 上半画面的纯黑虚空。
- **基于 `render_segmentation` 的实景背景合成**：
  - 复用 [`rendering.py`](../../simulation/mujoco/src/robot_backend_sim/common/render/rendering.py#L278-L295) 的 `render_segmentation`，在仿真渲染管线中增加可配置的实景背景合成器；
  - 虚空背景像素（`geom_id == -1` 及显式标记为背景替换层的 geom）按相机策略合成真实实验室空景图：
    - 固定机位 `cam_high`：使用同视角真机空景图，并支持小幅平移/缩放抖动以匹配相机外参微扰；
    - 腕部相机 `cam_left_wrist` / `cam_right_wrist`：桌面主体由木纹材质与 Visual DR 负责，视野边角虚空像素用随机实验室背景裁切图填充；
  - 同时支持**采集期直接合成**或**导出分割掩码供训练期动态换背景**两种模式。

#### 1.3 全仓统一升级 `30 Hz` + `640×480`（零历史包袱）
- **解除硬编码并统一 30 Hz 节拍**：
  - 解除 [`options.py`](../../runtime/ros2/ros/dual_arm_runtime/dual_arm_runtime/simulation/options.py#L22-L23)、[`runtime_config.py`](../../runtime/ros2/ros/dual_arm_runtime/dual_arm_runtime/runtime_config.py#L126-L131) 及任务配置中对 `50_000_000 ns` / `60` 步的写死限制，改为配方显式声明并校验合法性；
  - 统一更新 `marvin` 流式控制参数（30 Hz 动作周期、`marvin_follower*.yaml` 下发窗口点数调整为 `15` 步=`500 ms` 或 `30` 步=`1000 ms`）；
  - 更新真机后端 [`ros_backend.py`](../../hardware/tianji/src/robot_backend_hardware/common/ros_backend.py#L246-L280) 采样逻辑为 `30 Hz` 相位对齐触发；
  - 更新仿真后端所有 `backend_*.yaml` 的 `capture_hz: 30.0`，以及 `act_dataset.yaml` 的 `fps: 30` 与 `action_lead_ns`。
- **全仓相机升级至 `640×480`（保留 `cv2.remap` 对齐与曝光锁定）**：
  - 更新 [`devices.yaml`](../../hardware/tianji/configs/devices.yaml)：三路 RealSense `remap` 目标分辨率改为 `640×480`（主点居中 `(320.0, 240.0)`，`target_fovy_deg` 维持 `42.0` / `60.0`），并新增可选曝光/白平衡锁定参数（`auto_exposure`、`exposure`、`auto_white_balance`、`white_balance`）及驱动生效逻辑；
  - 更新空桌 [`simulation_scene.yaml`](../../shared/robots/marvin/configs/simulation_scene.yaml)、[`marvin_stack.yaml`](../../shared/scenarios/marvin/mujoco/stack/configs/simulation/scene/marvin_stack.yaml)、[`marvin_handover.yaml`](../../shared/scenarios/marvin/mujoco/handover/configs/simulation/scene/marvin_handover.yaml) 与对应 `profile.json` 中的相机分辨率与 `calibration_digest`；
  - 同步调整 `stack` / `handover` 转换/推理配置与全仓单元测试、集成测试。

#### 1.4 完整三层域随机化（DR）与 Sim2Sim OOD 评测配置
- 扩展 [`scene_base.py`](../../simulation/mujoco/src/robot_backend_sim/marvin/scene_base.py#L75-L111) 的 `DomainRandomizationConfig`（按 `seed` 确定性生效，关闭时退化为确定性回归）：
  - **Visual DR**：桌面纹理池切换、实景背景池切换、光源方向/强度/色温/阴影开关随机、材质反光/粗糙度抖动、桌面随机非任务干扰物（distractors，无物理碰撞干扰或安全区外放置）；
  - **Geometry DR**：启用并调校 `camera_pos_jitter_m`（`3~8 mm`）、`camera_rot_jitter_deg`（`1~2°`）、`table_top_z_jitter_m`（`3~5 mm`）；
  - **Dynamics & Init DR**：摩擦/质量/阻尼比例随机、初始关节角随机微扰（`±2~5°`，防策略靠本体开环背轨迹）、双臂/夹爪延迟步数小幅随机抖动、观测关节微噪声。
- 提供独立的 **训练 DR 配方档** 与 **未见外观 Sim2Sim OOD 测试档**（未见桌面纹理 + 不同色温/光源方向 + 背景杂物 + 外参微偏）。

#### 1.5 通用双指接触力提取接口
- 在 `simulation/mujoco/src/robot_backend_sim/common/physics/` 新增通用接触力提取工具，并在 `marvin/` 绑定左右臂 `finger_pad_body_ids`：
  - 基于 MuJoCo `mj_contactForce` 聚合左右手每个指垫的 3D 接触合力（分解为沿闭合轴的法向力 $F_n$ 与指面平面内的切向力 $F_{t1}, F_{t2}$，统一在夹爪局部坐标系表达）；
  - 暴露为结构化字段接入 `TaskObservation`，现有评价器直接消费，并作为后续新强接触任务评价器、特权 RL 观测/奖励及未来真机视触觉转通用力的统一语义模型。

#### 阶段一验收门禁
1. 在 `640×480 @ 30 Hz` 下启动 Mirror / Compare HUD 抓拍真仿三摄对比图：双重硬阴影消除、木纹桌面与 `cam_high` 实景背景融合自然、三路重投影保持 `< 3 px`；
2. 开启/关闭 DR 及切换 OOD 视觉配置验证确定性可复现（相同 `seed` 像素完全一致，不同 `seed` 外观与动力学按范围变化）；
3. `mujoco` / `runtime` / `lerobot` / `tianji` 单元测试与集成测试全绿；`marvin/mujoco/stack` 与 `marvin/mujoco/handover` 通过 `AGENTS.md §3.5` 四步全链路闭环审查。

---

### 阶段二：公共策略服务、扩展无损数据集与 $\pi_{0.5}$ 全链路底座

- **开发分支**：`dev/lerobot-pi05-serving-cotrain`（收敛分支 `norm/lerobot-pi05-serving-cotrain`）
- **阶段定位**：打通公共策略服务、无损数据集、内置 LeRobot PyTorch `pi05` 适配及混采引擎；在 `30 Hz / 640×480` 现有基准任务上完成真实短 smoke、保存重载和有限块闭环。完整微调、长期稳定性、泛化提升与真正 Sim-Real 效果在 §6 统一验收。

#### 2.1 公共策略服务上提与多范式契约升级
- 公共包 [`shared/common/python/policy_serving/`](../../shared/common/python/policy_serving/src/policy_serving/server.py) 承载 [`PolicyModelAdapter`](../../shared/common/python/policy_serving/src/policy_serving/adapter.py)、gRPC `PolicyService`、逐轴安全准入与时间融合逻辑，供 `lerobot`（ACT / $\pi_{0.5}$）、`rl` 与未来自定义 VLA 共用，保持零 `rclpy` 依赖。
- 升级 [`binding.py`](../../shared/common/python/contracts/src/robot_contracts/binding.py) 支持 `binding.yaml` 中按范式命名的多槽位 `learning` 字典（`learning.act`、`learning.pi05`、`learning.rl`，在线 RL 槽位不强依赖前置 `dataset`），模型目录按 `models/<范式前缀>_<YYYYMMDD_HHMMSS>/` 平级存放。
- 升级 `PolicyModelAdapter.predict_raw_chunk` 与 `ChunkedPolicyPipeline`，透传 [`policy.proto`](../../shared/common/interfaces/policy/policy.proto#L100-L109) 已有的 `Observation.task_text`（`ActAdapter` 保持兼容忽略）。

#### 2.2 统一扩展版无损 LeRobot Parquet 数据集写出器
- 升级数据集导出与读取器，支持**内嵌无损 PNG 字节列**（256 MB 分片、像素 100% 无损），统一包含：
  - `observation.images.{cam_high,cam_left_wrist,cam_right_wrist}`（`640×480`）
  - `observation.state`（16 维关节/夹爪位置）、`observation.velocity`（16 维速度）
  - `observation.ee_pose`（双臂末端 6D 位姿）、可选 `observation.contact_force`（通用双指接触力诊断列）
  - `action`（16 维目标位置）、`task`（自然语言指令文本）、`reward` / `done`
- 既供 `ACT` / $\pi_{0.5}$ / `RL` 直接消费，也可经 `pyarrow` 无损导出为其他外部 VLA 格式。

#### 2.3 离线权重管理与 `Pi05Adapter` 落地
- 在 [`third_party/README.md`](../../third_party/README.md) 中补充离线获取与校验指南，约定离线资产目录：
  - `third_party/weights/pi05_base/`（LeRobot PyTorch 格式 $\pi_{0.5}$ 预训练权重）
  - `third_party/weights/paligemma-3b-pt-224-tokenizer/`（PaliGemma 分词器离线目录）
- 在 `learning/lerobot/src/dual_arm_learning/adapters/` 新增 `lerobot_pi05.py`（`Pi05Adapter`）：
  - 基于仓库内置 `lerobot.policies.pi05` 加载离线 `PI05Policy`（`bfloat16`）与 `make_pi05_pre_post_processors`；
  - 默认配置：`chunk_size=50`（30 Hz 下约 `1.67 s`）、`use_relative_actions=true`、`relative_exclude_joints=["left_gripper_width", "right_gripper_width"]`、`QUANTILES` 归一化、`image_resolution=(224, 224)`（`resize_with_pad` 保宽高比，防止腕部相机裁掉指尖）；
  - 推理前执行状态归一化 + 256-bin 离散化拼接 `task_text` Prompt，推理后经 postprocessor 还原为 16 维物理绝对 SI `joint_position` 动作块，对 `runtime/ros2` 透明；
  - 预留 `rtc_config`（Real-Time Chunking）开关配置，便于后续按实测推理耗时开启。

#### 2.4 跨机局域网 `PolicyService` 推理优化
- 放开 `policy.yaml` 的监听地址配置（支持 `0.0.0.0:50051` 供实验室工作站 GPU 暴露局域网服务）及 `policy_rollout.yaml` 的远端 `endpoint` 配置；
- 在 `runtime` 客户端与 `policy_serving` 服务端打通 [`policy.proto`](../../shared/common/interfaces/policy/policy.proto#L80-L85) 已声明的 `JPEG_RGB8` / `PNG_RGB8` 图像编码选项，将 3 路 `640×480` 单帧传输体积由 `2.76 MB` 降至 `~150–300 KB`；
- 在实验室工作站 GPU（24GB+）上记录真实 $\pi_{0.5}$ 单次 `Predict`、服务端和客户端总耗时，标定 `prefetch_lead_ns` 与 `action_execution_latency_ns`；完整性能优化与长期稳定性在 §6 验收。
- 若本机 `runtime` 经局域网调用的尾延迟暂不能收敛，允许先在工作站同机运行 `PolicyService`、`runtime` 与 MuJoCo 完成短闭环；沿用原安全窗口和限幅，并在 §6 登记实际部署、计时及尚未通过的跨机限制。同机结果只作为工程链路证据。

#### 2.5 $\pi_{0.5}$ 微调入口与混合 Co-training 引擎
- 在 `learning/lerobot/` 与 `docs/colab/` 落地 $\pi_{0.5}$ 微调入口与 Colab 脚本/Notebook：
  - 支持多数据集源加权混合采样（例如 `sim: 0.75, real: 0.25`，支持对少量真机数据过采样）；
  - 支持任务自然语言指令同义改写池（Language Diversity），训练时按配置随机采样指令文本；
  - 默认开启 `bfloat16`、`gradient_checkpointing: true` 与视觉塔保护（`freeze_vision_encoder: true` 或低学习率 / LoRA），防止海量仿真图把预训练 VLM 视觉表征训过拟合；
  - 图像增广在现有亮度/对比度/噪声/模糊基础上，补充 RealSense 风格色温/白平衡偏移、JPEG 压缩伪影与随机局部遮挡。
- 短 smoke 可在工作站现有容器执行：真实反传、优化器更新、保存与离线重载必须实测；运行前固定小步数、batch 和资源预算。多源机制可先用两个合格 Sim 来源验证，记录实际采样计数，真正 Sim-Real 实测归入 §6。
- Colab 恢复时在资产准备步骤比较直接下载、已有缓存与 Drive 的实际耗时；直接下载更快时显式下载固定 revision 并校验。训练和推理入口仍只加载本地资产，保持离线开关。

#### 阶段二验收门禁
1. 公共服务、多槽位 binding、无损数据集与 ACT 回归通过对应容器实测，保持16维绝对SI动作、SSOT和零 `rclpy` 公共服务；
2. 工作站或云端跑通真实 `pi05` 短 smoke，核对有限 loss/gradient、实际优化步数、保存步数、离线重载和 `[1,50,16]` SI 输出；多源加权机制保留实际来源计数，不能将两个 Sim 来源称为真正 Sim-Real；
3. 以真实模型在 `30 Hz / 640×480` 下完成短有限块闭环及完整录制，核对新鲜观测、逐轴准入、固定交接与软件执行时序；可先采用工作站三端同机部署。任务成功率、跨机长期稳定性和 `< 100 ms` 性能目标归入 §6，拒绝/停机证据如实保留；
4. DR 与 OOD 配方能加载、确定性和可见性门禁通过，具备合格 pilot 与固定评测入口；完整训练后的 DR 泛化提升归入 §6。

---

### 阶段三：`rl_env`、Colab RL-as-Teacher 与新双臂强接触任务落地

- **开发分支**：`dev/rl-teacher-contact-task`（收敛分支 `norm/rl-teacher-contact-task`）
- **前置输入**：用户确定新双臂强接触任务的具体操作流程与实物道具（完成尺寸、质量、质心、表面摩擦、夹持压缩宽度与外观实测）。

#### 3.1 零 ROS `rl_env` 与 `learning/rl/` 底座
- 在 `simulation/mujoco/src/robot_backend_sim/common/rl_env/` 落地方案无关的纯 Python `Gymnasium` / `VectorEnv` 包装器：
  - 直连物理装配、可选 EGL 渲染（关闭渲染时支持 32～64 路并发）、`ServoDynamicsFilter` 与三层 DR；
  - 暴露特权观测（含物体 6D 位姿/速度与双指通用法向/切向接触力）及部署态观测接口。
- 新建独立学习端 `learning/rl/`（基于 `TorchRL` + `TensorDict`）：
  - 在 [`env.sh`](../../env.sh) 注册 `rl` 容器环境用于本机冒烟测试与推理；
  - 新增 `docs/colab/scripts/setup_colab_rl.sh`（Colab 无 Docker `.venv` 集成 PyTorch、`TorchRL`、`mujoco`、`mink` 与 `MUJOCO_GL=egl`）及 `docs/colab/train_rl_colab.ipynb`。

#### 3.2 新双臂强接触任务建模与物理验证
- 按端内对称规范新建：
  - `simulation/mujoco/src/robot_backend_sim/marvin/<new_task>/`（`scene.py`、`environment.py`、`scene_config.py`、`evaluator.py`、`reward.py`、`plugin.py` 等）；
  - `shared/scenarios/marvin/{mujoco,tianji}/<new_task>/`（`binding.yaml`、标定 `profiles/`、仿真/真机/训练/推理配方）。
- 强接触建模重点：
  - 精确建模任务道具与夹具的接触刚度/柔顺参数（`solref`/`solimp`）、摩擦系数与几何公差；
  - 评价器与多阶段奖励直接消费阶段一的**双指通用法向/切向接触力**（如有效贴合/按压力窗、防过载、双臂协同扶稳判据、作业覆盖率或装配到位深度）；
  - **先用仿真手柄遥操验证**任务在 MuJoCo 下的物理手感、接触稳定性与可完成性，再启动 RL 训练。

#### 3.3 特权 RL-as-Teacher 与并行 EGL 采数入口
- **特权 PPO/SAC 管线**：实现并发环境、特权状态/接触力输入、双臂末端笛卡尔增量经 `mink` IK 转16维SI关节块、DR与对偏/外力扰动入口；用短 rollout 和有限优化步数验证 loss/gradient、checkpoint 保存重载及部署接口。
- **并行无损采数管线**：实现独立 seed/episode、EGL `640×480 @ 30 Hz`、完整三层 DR 与分割背景合成，先做小路数、少量 pilot，验证物理/可见性门禁和扩展 Parquet 的语言、EE、通用力字段。完整收敛训练与训成后的规模化采数统一在 §6 执行。

#### 阶段三验收门禁
1. 新双臂强接触任务先通过仿真手柄遥操验证物理与评价器无异常；
2. 零 ROS 环境的 reset/step、特权输入、RL 更新、checkpoint 保存重载与动作部署接口短 smoke 通过；
3. 少量并行 pilot 通过原物理/可见性门禁，导出与转换数据完整，光照/木纹/背景无穿帮，按 `AGENTS.md §3.5` 覆盖受影响工程链路。收敛成功率与规模数据验收在 §6 执行。

---

### 阶段四：真机硬件收口、遥操与 Co-training 部署工具链

- **开发分支**：`dev/tianji-pi05-sim2real`（收敛分支 `norm/tianji-pi05-sim2real`）

#### 4.1 真机前置硬件收口与少样本采数
1. **硬件修复与复核**（收口 [real2sim-tianji-calibration.md §4](../experiments/real2sim-tianji-calibration.md#L117-L123) 留存待办）：
   - 复装左侧夹爪反向安装的固定手指，验证左右 90C 夹爪空载与负载开合对称；
   - 在 `tianji` 容器重跑在线 `scripts/reconcile_fk.sh`，归档 `422 mm` 肩宽实时对账档案；
   - 用 `probe_gripper_caliper.sh --mode block` 实测新任务实物道具的压缩夹持宽度并核验仿真回填参数。
2. **锁定真机相机成像并复检 Compare HUD**：
   - 在 `devices.yaml` 中锁定实验室照明下的三路 RealSense 曝光与白平衡；
   - 在 Compare HUD（`640×480 @ 30 Hz`）下核验双臂与新道具的重投影重合度。
3. **遥操录制与导出接口**：
   - 用必要的少量 pilot 验证 `scripts/record.sh teleop`（或手柄遥操）、阶段标记、原始录包、标签和同契约 `640×480 @ 30 Hz` 扩展 LeRobot 导出。正式真机示教集及真正 Sim-Real 实测在 §6 执行。

#### 4.2 混采部署与四步漏斗工具链
1. **混采与部署接口**：完成 Sim/Real 数据身份、轴序/单位/相机校验、采样配方、离线模型同步及工作站加载入口；用已有资产和短 smoke 模型验证接口，不依赖阶段三的完整训练数据就位。
2. **漏斗工具**：实现 OOD 评测、真机录包离线开环比对、跨机计时/安全拒绝压测、低速限幅部署及失败切片归档的入口、配方和记录口径。
3. **短工程验证**：覆盖录包读取、输出方向/幅值统计、保护触发和失败记录；真正 Sim-Real 的训练、真机策略动作闭环及四步漏斗效果验收在 §6 执行。

#### 阶段四验收门禁
1. 已纳入本阶段的硬件/标定检查、遥操与导出入口具备现场或对应容器证据；
2. 部署、离线录包比对、安全护栏和失败归档工具链短 smoke 通过，保持原动作/物理/评价语义；
3. 真机正式数据与模型效果相关的未执行项逐项登记到 §6。

---

### 阶段五（后续规划预留）：独立视觉 RL、宏步残差后训练与视触觉力融合

阶段四工程接口具备后，基于同一公共架构按已选子主题独立立项：先完成接口与短 smoke，完整训练及真实效果验收归入 §6。

1. **角色二：平级独立视觉 RL 策略（Standalone Peer Policy）**：基于 `learning/rl/` 实现非对称动作块 Actor-Critic（Critic 消费特权状态与通用接触力，Actor 消费部署态缩放 RGB + 16 维关节状态；视觉 RL Replay Buffer 按 `224×224` `uint8` 存储）。阶段内验证有限 rollout、优化更新、保存重载与公共服务；完整规模训练、内存预算和成功率选模在 §6 验收。
2. **角色三：策略宏步残差后训练器（Macro-Step Chunk-Residual SAC）**：只读加载已有离线或短 smoke 的 `act_*` / `pi05_*` 基准块，残差 Actor 输出受逐轴安全包络约束的 `Δq`，以 `M = 10~20` 步宏决策实现 Off-Policy SAC 更新与产物加载；完整后训练及接触对位/恢复效果在 §6 验收，产物为 `models/act_post_*` 或 `models/pi05_post_*`。
3. **真机 4 路 DeepTouch 视触觉转通用接触力融合**：在 `hardware/tianji/` 完成标定、估计器输入输出和通用3D法向/切向力接口及短 smoke；完整估计器训练、标定精度与融合闭环效果在 §6 验收。
4. **工作站“边拖边录 + 脚踏板”采集导入适配**：在 `runtime/ros2/offline/` 落地离线转换入口，将实验室现有拖动示教产物规整为统一 `640×480 @ 30 Hz` 标准数据集。

---

## 5. 代码目录归属总览

| 模块路径 | 职责与边界 |
| :--- | :--- |
| `shared/common/python/policy_serving/` | 100% 算法无关公共策略服务核（gRPC `PolicyServicer`、`ChunkedPolicyPipeline`、`PolicyModelAdapter`（含 `task_text`）、图像编解码、逐轴准入与时间融合） |
| `shared/robots/marvin/` | Marvin 本体 URDF、网格、桌面无缝木纹与背景视觉资产、通用 `30 Hz / 640×480` 控制与观测档案 |
| `shared/scenarios/marvin/{mujoco,tianji}/<task>/` | 三层正交方案绑定（多槽位 `learning.{act,pi05,rl}`）、标定 Profile 与训练/推理/DR/OOD 配方 |
| `simulation/mujoco/src/robot_backend_sim/common/` | 方案无关物理、通用双指接触力提取、`SceneRenderer` 实景背景合成器、`ServoDynamicsFilter` 与零 ROS `rl_env/` |
| `simulation/mujoco/src/robot_backend_sim/marvin/` | Marvin 装配、柔和光照/木纹桌面/三层 DR、以及平级对称的 `stack/`、`handover/`、`<new_task>/`（含 `evaluator.py`、`reward.py`） |
| `hardware/tianji/` | 30 Hz 相位对齐采集、`640×480` `cv2.remap` 与 RealSense 曝光/白平衡锁定、后续视触觉转通用力估计器 |
| `runtime/ros2/` | 配方化 30 Hz 流式调度、跨机 gRPC 图像压缩传输、真机手柄遥操采集与拖动程序离线导入预留 |
| `learning/lerobot/` | 扩展版无损 LeRobot Parquet 转换、ACT / $\pi_{0.5}$ 适配器、Sim-Real 混合 Co-training 引擎与离线权重校验 |
| `learning/rl/` | 独立 RL 学习端（`TorchRL` PPO/SAC、RL-as-Teacher 并行采数、后续独立视觉 RL 与宏步残差后训练） |
| `third_party/` | 宿主机离线受保护资产：固定 LeRobot 源码与离线权重（`resnet18`、`pi05_base`、`paligemma` tokenizer） |
| `docs/colab/` | Colab 无 Docker `.venv` 脚本（`setup_colab_learning.sh`、`setup_colab_rl.sh`）、训练/采数 Notebook 与 Drive 同步工具 |

---

## 6. 所有阶段工程完成后：统一完整训练与最终实测

本节在各阶段工程实现和短 smoke 验收完成后统一执行，阶段五按已选子主题纳入。以下依赖只在本节内部串行建立；阶段推进依据 §4 的工程门禁，完整训练与真实效果尚未执行时仍保持待验收记录。

### 6.1 恢复 Colab 与资产准备

- [ ] 确认可用云端 GPU、内存与固定训练预算；阶段内的短 smoke 允许继续使用工作站现有环境。
- [ ] 按固定 revision 比较 Colab 直接下载、已有缓存与工作站/Drive 同步的耗时。直接下载更快时直接获取并校验模型与 tokenizer，免去原始权重上传 Drive；模型权限或带宽不满足时再采用已有离线资产。
- [ ] 同步当前源码、配方和所需数据，核对消费者实际加载路径；训练与推理保持本地资产及离线开关，资产获取只在显式准备步骤执行。

### 6.2 RL-as-Teacher 完整训练与正式数据

- [ ] 在 Colab 无渲染模式以32～64路并发完整训练特权 PPO/SAC，使用初始位姿、动力学、抓偏及外力扰动；在原物理评价器下验证成功率目标 `>= 90%`，归档自动重对位、防卡滞与滑落恢复行为。
- [ ] 示教器通过后，以8～16路 EGL、完整三层 DR 和分割背景合成采集500～2000条合格 `640×480 @ 30 Hz` 仿真轨迹；逐条保留物理/可见性门禁，校验无损 Parquet、语言、EE及通用接触力字段。
- [ ] 采集20～50条正式真机遥操示教，覆盖初始摆放与指令变体，完成同契约导出和留出集划分。

### 6.3 Pi05 完整训练与 Sim2Sim OOD 对照

- [ ] 以一致模型初始化、训练预算、语言/增广设置分别训练 DR 与无DR Pi05；在相同的独立 OOD profile、预先固定的 seed 与评测预算下比较成功率、延迟、拒绝原因和失败切片，验证 DR 的泛化提升。
- [ ] 使用真实 Sim 与 Real 来源做完整 Co-training，按70%～80% Sim、20%～30%过采样 Real 的计划配比保留实际消费计数，开启视觉塔保护。
- [ ] 归档实际训练步数、验证指标与选模依据；导出最优 `models/pi05_<ts>/`，完成严格离线重载、绝对SI输出和工作站部署自检。

### 6.4 已选阶段五子项的完整训练

- [ ] 完整训练独立视觉 RL 并按物理成功率选模，实测 `224×224 uint8` Replay Buffer 的规模内存预算（10万步图像约45GB，另核对实际进程开销）。
- [ ] 以已通过验收的基准模型完整训练宏步残差策略，对照接触对位、恢复能力及安全包络。
- [ ] 完整训练并验证 DeepTouch 通用力估计器的精度，再验证已选力融合策略的实际闭环效果。

### 6.5 部署限制收口与真正 Sim-Real 四步漏斗

- [ ] **跨机部署限制**：工作站三端同机可作为工程验收部署。对仍未收敛的本机 `runtime` 跨机延迟，在最终实测时使用低尾延迟链路重新标定预取与执行补偿，保留原500ms观测年龄、最小提前量和逐轴限幅，验证总延迟稳定落在安全窗内，并以BF16、推理步数及编译参数对照优化单次Predict至 `< 100 ms` 目标。
- [ ] **当前限制记录（2026-12-07）**：工作站已完成真实2步Pi05 smoke、保存及离线重载，并以该模型完成三端同机有限3块闭环；规范期补齐两任务短模型与同seed标签闭环。GPU实测复用既有已运行容器；已加载驱动与磁盘库不一致仍限制新GPU容器启动，环境维护安排留待最终部署收口。同机结果与跨机稳定性分别记录。本机跨Wi-Fi的两轮有限10块曾通过，但完整任务曾因约529ms的RPC触发 `UNDERRUN`，基础校准包也曾因关节输出越界被拒绝；跨机限制和完整训练后的长期效果仍待本节收口。[短smoke与同机证据](../../output/_system/debug/pi05_stage2/m10_workstation/acceptance.md) · [规范复验](../../output/_system/debug/pi05_stage2/norm/acceptance.md) · [跨机复验及原始失败](../../output/_system/debug/pi05_stage2/m9-workstation/acceptance.md)
- [ ] **漏斗1 — Sim2Sim视觉OOD**：用实际完整训练模型评测未见纹理、光源方向/色温、干扰物与外参微偏，核对完整成功率及失败分组。
- [ ] **漏斗2 — 真机录包离线开环（不上电）**：将留出的真机观测送入工作站策略服务，比对预测与人工遥操动作方向、幅值，排查视觉、归一化及符号问题。
- [ ] **漏斗3 — 延迟与安全护栏压测**：在最终部署上核对压缩传输、Pi05推理及异步预取的尾延迟，保持 `max_prediction_corrections`、单周期 `1.0°` 限幅与刹停包络。
- [ ] **漏斗4 — 真机低速限幅闭环及失败回流**：实施真正 Sim-Real 策略实测，归档Compare HUD/MCAP及失败切片；按视觉、毫米级对偏、接触卡滞/滑落归因，分别复核样本/背景、标定及柔顺接触参数，并按 `AGENTS.md §0` 审批涉及物理或评价语义的调整。

---

目录导航：[待办规划索引](README.md) · [文档总索引](../README.md) · [功能说明索引](../features/README.md) · [天机 Real2Sim 标定与实施方案](../features/天机Real2Sim标定与实施方案.md) · [天机标定实测档案](../experiments/real2sim-tianji-calibration.md) · [架构扩展与演进指南](../features/架构扩展与演进指南.md) · [根 README](../../README.md)
