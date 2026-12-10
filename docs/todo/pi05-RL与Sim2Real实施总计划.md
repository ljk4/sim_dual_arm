# $\pi_{0.5}$ VLA、强化学习（RL）与双臂强接触 Sim2Real 实施总计划

本文是 `sim_dual_arm` 当前阶段的**唯一权威实施总计划（SSOT）**，整合了天机（TianJi）双臂平台已定型的 **Real2Sim 视觉与频率升级方案**、**$\pi_{0.5}$ VLA 训练/跨机推理与 Co-training 架构**、**独立强化学习端 `learning/rl/` 三位一体设计与 Colab 大内存方案**，以及**新双臂强接触任务（装配 / 擦拭）从仿真到真机闭环的分阶段交付路线与验收门禁**。

> **执行准则**：所有开发与收敛严格遵循仓库 [`AGENTS.md`](../../AGENTS.md)（`§0` 全局红线与双阶段 Git 闭环：`dev/<topic>` → 实测验收请示确认 → `norm/<topic>` → 回归验收请示确认 → `squash` 合入 `main`）。

> **实施顺序**：各阶段先完成通用工程实现、接口和短 `smoke` 验收；依赖具体任务的流程确认、道具实测、建模、评价/奖励、手柄验证和任务短 smoke 集中放在文末 **§6.0**。通用工程交付后，先通过 §6.0 的任务准入，再执行 **§6.2～§6.5** 的完整训练、大规模采数、效果对照和真正 Sim-Real 实测。§6.1 的 Colab 与资产准备可独立安排。短 smoke 可复用工作站现有环境，运行前明确步数、批量与时间预算。阶段五仍按已选子主题立项纳入。工程验收保持原物理、动作、安全和数据质量契约。

---

## 1. 现状基线与总进度看板

### 1.1 已就位基线（当前 `main`）

- **四维正交解耦骨架**：`shared/robots/marvin/` 本体资产、`shared/scenarios/<robot>/<backend>/<task>/` 三层方案绑定、`output/<robot>/<backend>/<task>/{datasets,models,logs,debug}/` 产物隔离、`./env.sh` 五容器（`runtime`、`mujoco`、`lerobot`、`rl`、`tianji`）。
- **天机 Real2Sim 几何与伺服对齐**：422 mm 物理肩宽 URDF、FK 对账 `< 0.004 mm`、90C 四连杆 + 软指垫解析几何、3 路 RealSense（`cam_high`、`cam_left_wrist`、`cam_right_wrist`）`cv2.remap` 去畸变居中重投影、双臂/夹爪 Sys-ID 伺服延迟步进层（`ServoDynamicsFilter`）、Mirror/Lockstep/Compare HUD 实时对照。已采用用户接受的标定候选；右腕独立复验为 `3.204 px`，原 `<3 px` 门槛未通过，处置见 §1.2（实测档案见 [real2sim-tianji-calibration.md](../experiments/real2sim-tianji-calibration.md) 与 [纯手柄遥操与Real2Sim实时对照.md](../features/纯手柄遥操与Real2Sim实时对照.md)）。
- **现有策略与源码资产**：公共 `policy_serving`、多槽位 binding、无损 PNG Parquet、ACT 与 Pi05 离线服务及短训底座已通过工程验收；受保护离线源码 [`third_party/src/lerobot-act-v0.6.1/`](../../third_party/src/lerobot-act-v0.6.1/src/lerobot/policies/pi05/configuration_pi05.py) 已内置完整 PyTorch 版 `pi05`（流匹配、相对动作、`QUANTILES` 归一化、`224×224`、`RTCConfig`）；[`policy.proto`](../../shared/common/interfaces/policy/policy.proto) 已包含 `Observation.task_text` 与 `JPEG_RGB8` / `PNG_RGB8` 编码枚举；[`rendering.py`](../../simulation/mujoco/src/robot_backend_sim/common/render/rendering.py) 已内置 `render_segmentation`。

### 1.2 总进度跟踪表（每完成一阶段同步勾选与记录分支/证据）

| 阶段 | 核心目标 | 建议开发分支 | 状态 |
| :--- | :--- | :--- | :--- |
| **阶段一** | 机器人级通用底座：光照/阴影修复 + 木纹/背景墙/分割实景背景合成 + 全仓 `30 Hz / 640×480` 升级 + 三层 DR + 通用双指接触力提取 | `dev/sim-visual-30hz-640x480` | `[x]` 开发与规范验收已确认，已合入 `main`（`e47c9c9`） |
| **阶段二** | 公共 `policy_serving` 上提 + 多槽位 `binding` + 扩展无损 Parquet + 内置 LeRobot `pi05` 适配、跨机 gRPC 推理与 Sim-Real Co-training 管线 | `dev/lerobot-pi05-serving-cotrain` | `[x]` 工程开发与规范验收已确认，已合入 `main`（`81bcdd1`）；§6 延期项独立验收 |
| **阶段三** | 零 ROS `rl_env` + `learning/rl/` + 特权 RL 更新、部署与通用并行 EGL 采数/无损导出短 smoke | `dev/rl-teacher-contact-task` | `[x]` 工程开发与规范验收已确认，已合入 `main`（`3b0c561`）；另合入活动侧特权观测投影与 DR 初始归一化标定（`7427907`）；合格 RL pilot 与完整训练归 §6.2 |
| **阶段四** | 真机通用硬件/标定 + 遥操录制与导出入口 + Co-training 部署和四步漏斗工具链 | `dev/tianji-pi05-sim2real` | `[ ]` M1～M4 离线工程已合入 `main`（`7249882`）；2026-12-09 已完成在线 `422 mm` FK 对账与三路 RealSense 曝光/白平衡锁定；左爪复装、90C 真正禁用态 `0x060D` 核验与右腕 `3.204 px -> < 3.0 px` 待收口，正式采数/训练/闭环归 §6 |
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


### 1.3 并行独立立项

- [x] [实验多版本与推理链路组织方案](实验多版本与推理链路组织方案.md)：全 4 期已完成并合入 `main`（第 1～4 期依次为 `350387b`、`dc978b4`、`22bcdf9`、`4dcae87`；另 `7168f79` 将 `AGENTS.md §3.5` 双任务四步闭环调整为按需参考）。覆盖配置与数据/模型变体、相机子集与策略后处理、Runtime 录制/归位/交互循环，以及批量评测扩展与本地对照汇总。当前暂停点与上电/§6 清单见 [待办规划索引](README.md)。
- [x] **跨平台硬件自适应层**（`cefa1c1`）：在 `shared/common/python/contracts/src/robot_contracts/hardware.py` 落地 8 档正交硬件配置（`--hardware auto|<profile>` 内存覆写，不改算法语义与跨端契约），补齐 ACT / Pi05 `gradient_accumulation_steps`（`< sm_80` 自动切 `float16`），放开并行 worker 硬上限并复用 `/dev/shm` 探测。本地 RTX 4050 完成 ACT 实机短训与单测，工作站 RTX 5090 D 实测识别为 `gpu_32g`（ACT `32×1=32`、Pi05 `2×4=8`、`automatic_workers=15`）；`t4_16g`（`< sm_80`）目前仅完成单测，待实机 GPU 验证。
- [x] **RL 活动侧特权观测投影与 DR 初始归一化标定**（`7427907`）：`TaskObservation.privileged_vector()` 与 `StackEnvironmentFactory` 支持 `observe_active_sides_only=True`（`previous_command` `118 -> 75`、`measured_position` `96 -> 61`，`0` 左臂特征），`BCPPOPolicy` 新增按物理单位分档 `std_floor`、`freeze()` 与不相交种子 `calibrate_initial_observations()`，`TeacherDeployment` 自动冻结归一化器。零训练 DR 留出种子 `82000–82003` 首帧 `max_abs_z` 由 `58.548σ` 降至 `2.209σ`（`32` 校准种子 `72000–72031`）。

---

## 2. 已定型核心架构与技术共识

| 维度 | 定型决策与强制约束 |
| :--- | :--- |
| **1. 首发 Sim2Real 目标任务** | 新建**双臂强接触操作任务**（装配或擦拭类）；先完成各阶段通用底座与工程短 smoke，具体任务及道具由用户在 **§6.0** 确认、实测、建模并验收，完成后再进入完整训练。 |
| **2. 观测与通用力扩展边界** | 部署态 $\pi_{0.5}$ 严格保持 **`3 路 RGB + 16 维关节/夹爪`**（零改动复用预训练视觉接口）；同时**建立通用手指接触力抽象**（左右双指 3D 法向+切向合力）：仿真侧通过 `finger_pad_body_ids` 直接从 MuJoCo 提取，**即刻服务强接触评价器与特权 RL-as-Teacher**；真机侧后续由 4 路 DeepTouch 视触觉图像转换为同语义通用力向量，现阶段不参与 $\pi_{0.5}$ 训练。 |
| **3. 统一频率与分辨率契约** | 按“零历史包袱”原则**全仓统一升级 `marvin` 为 `30 Hz` + `640×480`**（含空桌、`stack`、`handover` 与新任务，同步更新配置、标定摘要与测试，不保留 20 Hz / 320×240 兼容双轨）。真机端仍保留 `cv2.remap`（输出 `640×480`，主点居中 `(320.0, 240.0)`，去畸变并严格对齐 MuJoCo `fovy 42°/60°`），并支持锁定 RealSense 曝光与白平衡。 |
| **4. 视觉改造与 DR 档位** | **MuJoCo 渲染修正 + `render_segmentation` 实景背景合成 + 完整三层 DR**：消除双重硬阴影、调柔和漫反射、实拍无缝木纹桌面贴图、浅色背景墙/地板、基于分割掩码将真实实验室空景合成到虚空背景像素，并配置完整三层 DR（视觉/几何/动力学与初始位姿）及独立 Sim2Sim 视觉 OOD 测试档。 |
| **5. $\pi_{0.5}$ 底座与离线边界** | 直接复用 [`third_party/src/lerobot-act-v0.6.1/`](../../third_party/src/lerobot-act-v0.6.1/src/lerobot/policies/pi05/configuration_pi05.py) 内置 PyTorch `pi05`。预训练权重（`pi05_base`）与 PaliGemma tokenizer 预先离线存放在 `third_party/weights/`，代码严格以本地路径离线加载（`local_files_only=True`），严禁联网自动下载兜底。 |
| **6. 跨端动作与控制契约** | 跨端 [`policy.proto`](../../shared/common/interfaces/policy/policy.proto) 维持 16 维物理绝对 `joint_position` 动作块，透传 `Observation.task_text` 并启用可选 `JPEG_RGB8` / `PNG_RGB8` 压缩。`Pi05Adapter` 内部采用 **`chunk_size=50`**（30 Hz 下约 `1.67 s`）、**相对关节增量**（`use_relative_actions=true`，`relative_exclude_joints=["left_gripper_width", "right_gripper_width"]`）、`QUANTILES` 归一化、`224×224` `resize_with_pad`，预留 `RTCConfig` 开关。 |
| **7. RL 三位一体与主线优先级** | 新建独立学习端 `learning/rl/`（基于 `TorchRL` + `TensorDict`，`./env.sh` 注册 `rl` 容器）。先实现 **角色一（RL-as-Teacher 特权自动示教与并行采数）** 的接口与短 smoke，再按已选子主题实现 **角色二（独立视觉 RL 策略）** 与 **角色三（宏步残差后训练器）**；Colab 完整收敛训练与规模化采数在 §6 统一执行。 |
| **8. 公共策略服务与多范式绑定** | 将 `PolicyService`、`ChunkedPolicyPipeline` 与 `PolicyModelAdapter` 上提至 `shared/common/python/policy_serving/`，供 `lerobot`（ACT / $\pi_{0.5}$）、`rl` 与未来 VLA 共用。`binding.yaml` 升级支持按范式命名的多槽位字典（`learning.act`、`learning.pi05`、`learning.rl`，在线 RL 槽位不强依赖前置 `dataset`），产物平级归入 `models/<范式前缀>_<YYYYMMDD_HHMMSS>[_<tag>][_<ckpt>]/`（`act_*`、`pi05_*`、`rl_*`、`act_post_*`）。 |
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

### 阶段三：`rl_env`、RL-as-Teacher 与通用并行采数工程

- **开发分支**：`dev/rl-teacher-contact-task`（收敛分支 `norm/rl-teacher-contact-task`）
- **范围**：方案无关的环境、学习、部署、并行采数与导出接口；使用现有 Stack/Handover 验证机制。新任务相关工程与验收集中在 §6.0，作为完整训练的前置条件。

#### 3.1 零 ROS `rl_env` 与 `learning/rl/` 底座
- 在 `simulation/mujoco/src/robot_backend_sim/common/rl_env/` 落地方案无关的纯 Python `Gymnasium` / `VectorEnv` 包装器：
  - 直连物理装配、可选 EGL 渲染（关闭渲染时支持 32～64 路并发）、`ServoDynamicsFilter` 与三层 DR；
  - 暴露特权观测（含物体 6D 位姿/速度与双指通用法向/切向接触力）及部署态观测接口。
- 新建独立学习端 `learning/rl/`（基于 `TorchRL` + `TensorDict`）：
  - 在 [`env.sh`](../../env.sh) 注册 `rl` 容器环境用于本机冒烟测试与推理；
  - 新增 `docs/colab/scripts/setup_colab_rl.sh`（Colab 无 Docker `.venv` 集成 PyTorch、`TorchRL`、`mujoco`、`mink` 与 `MUJOCO_GL=egl`）及 `docs/colab/train_rl_colab.ipynb`。

#### 3.2 特权 RL-as-Teacher 学习与部署
- 实现特权 PPO/SAC 管线（当前采用 PPO）：并发环境、特权状态/接触力输入、双臂末端笛卡尔增量经 `mink` IK 转16维SI关节块、DR与对偏/外力扰动入口；用短 rollout 和有限优化步数验证 loss/gradient、checkpoint 保存重载及本地特权部署接口。
- 奖励和终止由任务侧注入；公共机制 smoke 使用明确标记的测试目标。特权 Teacher 读取本地仿真真值，部署态观测与公共 `PolicyService` 保持既有输入边界。

#### 3.3 通用并行 EGL 采数与无损导出入口
- 打通已保存 RL checkpoint 驱动的并行环境与 episode 采数入口，保持独立 seed/episode、EGL `640×480 @ 30 Hz`、完整三层 DR 与分割背景合成。
- 复用统一无损 Parquet 转换，持久化语言、关节位置/速度、16维绝对SI动作、双臂 EE、通用接触力、reward/done，以及实际策略来源和训练步数。
- 接入原物理评价与可见性门禁，先用现有任务做小路数、少量 pilot 和拒绝路径验证；可用已有合格示教作为门禁/导出对照，并准确记录来源。短 RL 策略产生的不合格轨迹保留在 debug，按原门槛判定。
- 新任务的该链路实测在 §6.0 完成；完整收敛训练与训成后的规模化采数在 §6.2 执行。

**当前工程记录（2026-12-08，dev 工程目标达成并已提交 `d134117`）**：零 ROS 环境、PPO、mink IK、checkpoint 重载及本地特权部署已做短测。已有 32/64 路固定预算无渲染步进记录，未做训练容量或 EGL 吞吐验收。Colab 工件仅做本地静态验证。[前段工程记录](../../output/_system/debug/rl_stage3/acceptance.md)

- **采数入口**：已有 checkpoint 驱动并行 pilot 与统一无损 Parquet 输出。已在本机复现两个 worker 的 EGL 初始化失败：容器得到 Mesa 软件渲染，宿主机 NVML 驱动/用户库版本不匹配（已加载模块 580.178.04、磁盘模块 580.196.07）。保留 NVIDIA EGL 门禁；新增 `RL_EGL=1 ./env.sh rl` 启用方式，默认 CPU 不变。
- **离线验证**：无渲染环境已用既有 Stack checkpoint 跑过 4 个真实物理步，并由原任务插件评估；修复了 Parquet 回读将标量列当成列表导致的误判，以及共享 writer 移动后的旧测试导入。RL 容器回归 75 通过、1 项可选重型转换跳过；合成导出逐像素回读 12 张 RGB，并验证拒绝轨迹只能导出到 debug。
- **工作站 NVIDIA EGL 实测**：复用 RTX 5090 D 已运行容器，依赖只写入临时目录。Stack 机制 checkpoint（2 次优化、32 个环境步）跑两路独立 seed，各 4 步；15.05 秒完成 checkpoint→三路 RGB→Parquet，24 张 `640×480 @ 30 Hz` PNG 回读逐像素相同，SI、双臂 EE、接触力、语言及时间戳核对通过；启用三层训练 DR，并用带已知颜色的合成背景验证三台相机的背景合成。[短测证据](../../output/marvin/mujoco/stack/debug/rl-stage3-gpu-20261207T084454/pilot/collection.json)。
- **Stack 物理阶段记录**：零 ROS 采数复用原评价器观测，在物理步以实测接触力、TCP/方块相对位姿、支撑和夹爪开度记录阶段；按各阶段实际渲染帧运行原可见性门禁。既有 Teacher 动作在 seed 1000/1001 的无渲染回放均从物理观测得到 9 个阶段并完成堆叠，没有读取历史阶段标签。GPU 对照回放 seed 1000 的 686 帧，9 个阶段均与实测画面对齐（最晚 32 ms），原物理与可见性门禁均通过。[物理阶段与可见性对照](../../output/marvin/mujoco/stack/debug/rl-stage3-phases-20261207T085040/pilot/physical-phase-replay.json)
- **Handover 物理阶段记录**：按实测双指夹持、空中交接证据、左臂撤离、右臂搬运与盒底支撑记录 11 个阶段；不读取历史阶段标签。两条既有 Teacher 动作在 GPU EGL 重放（seed 3100/3102，839/823 帧）后全部阶段均有相机证据，原物理与可见性门禁均通过。97 项相关回归通过。[回放 3100](../../output/marvin/mujoco/handover/debug/rl-stage3-phases-20261207T090110/pilot/physical-phase-replay-3100.json) · [回放 3102](../../output/marvin/mujoco/handover/debug/rl-stage3-phases-20261207T090110/pilot/physical-phase-replay-3102.json)
- **Handover PPO 与无损导出短测**：32 个环境步、2 次实际优化，Actor/Critic 均更新，checkpoint 重载一致。工作站 NVIDIA EGL 以该 checkpoint 采两路各 4 步，14.70 秒完成导出，24 张图像逐像素一致，向量、EE、时间戳与合成背景均通过核对。[训练记录](../../output/marvin/mujoco/handover/debug/rl-stage3-handover-mechanism-20261207T090144/smoke.json) · [导出回读](../../output/marvin/mujoco/handover/debug/rl-stage3-gpu-20261207T090218/pilot/collection.json)。
- **合格 RL pilot 仍待验收**：Stack、Handover 的机制 checkpoint 均为 0/2 合格，只记录到起始阶段；产物留在 debug，不进训练。Teacher 回放只作为正对照，不属于 RL pilot。训出能完成任务的 RL 策略、2/2 合格 RL pilot 和正式采数统一在 §6.2 验收；不阻塞阶段三 dev 收尾。

#### 3.4 审查收敛清单

开发分支审查认可当前工程质量、零 `rclpy` 隔离、`dataset_io` 上提及物理证据链。

- **高风险整改已回归**：近盒交接、双臂动作重叠和盒口松手的阶段证据以实测夹持/位姿和连续落底静稳为准，不读取旧阶段标签，不改原可见性规则。GPU 的两条 Handover 动作复跑仍各有 11 个阶段，物理与可见性门禁均通过。[复跑 3100](../../output/marvin/mujoco/handover/debug/rl-stage3-review-phases-20261207T091502/pilot/physical-phase-replay-3100.json) · [复跑 3102](../../output/marvin/mujoco/handover/debug/rl-stage3-review-phases-20261207T091502/pilot/physical-phase-replay-3102.json)
- **采数与训练边界**：导出按声明槽选配方，混合批次只写合格局，逐批回读；拒收原始记录留在 debug。GPU Stack `--policy-family pi05` 全拒收对照保留 24 张 PNG 和拒收统计，没有创建 Parquet。[拒收对照](../../output/marvin/mujoco/stack/debug/rl-stage3-review-20261207T091527/pilot/collection.json) 第 0 帧位姿检查及同步/异步 NEXT_STEP reset、终止/截断 GAE 已覆盖；合并回归 **158 项通过**。尚未实测 500～2000 局吞吐与峰值内存。

规范工作在 `norm/rl-teacher-contact-task` 执行，基于开发提交 `d134117`：

- [x] `RLEnv.configure_task()` 在 reset 前注册任务回调和可见性目标；采数从同次 reset/step 的公开 `info` 读取逐帧可见性。保留第 0 帧 qpos 检查，不改原门槛。
- [x] `cli.py`、`collector.py` 改用可读的配方、路径及预算摘要，完整记录继续写 JSON；两入口仅允许解析后位于 `debug/` 下的输出子目录。输出保护 6 项通过，含软链接逃逸和直接写入 debug 根目录的拒绝路径。
- [x] 整理 LeRobot dataset import；Handover 插件布局未就绪时返回 `TASK_NOT_READY`，不使用 `assert`。
- [x] `StackReward`、任务环境和右臂配置移入 `marvin/stack/rl_environment.py`。通用 `previous_command` 解码、虚拟 TCP 残差、动作/观测身份留在公共基座；`bc_ppo.py` 保留任务无关的在线统计和 BC/PPO 机制。原临时试训入口归档至 debug。seed 1000/1001 无训练复验 686/687 帧，**2/2 物理成功、七轴零超界、零 anti-windup 触发**；旧通用机制 checkpoint 仍可输出 16 维绝对 SI。
- [x] 对抽离的 `export_quality.py`、`parquet.py` 分别在 `runtime` 与 `lerobot` 容器运行 `scripts/test.sh`。Runtime **67 通过、0 跳过**，含真实 ROS MCAP → PNG/哈希及质量门禁；LeRobot **66 通过、0 跳过**，启用重型 50 局合成数据转换（45/5），无损 Parquet 分片和像素回读通过。

**规范期联合回归**：RL 与 Stack/Handover 仿真最终快照通过 **101 项**，含动作/观测身份、物理阶段、GAE 和输出保护。工程开发与规范验收已确认，已合入 main；合格 RL pilot 与完整训练归 §6.2。

**规范期 GPU 实测（2026-12-08）**：用既有机制 checkpoint 在 RTX 5090 D 执行两路各 4 帧，无训练，7.59 秒。原基线的物理与可见性结论、阶段/观测映射、逐帧记录及 24 张 PNG 字节全部一致；仅每次运行自身的实例标识及其计划摘要不同。按预期 0/2 合格，仅保留 debug 原始证据，不生成 Parquet；这不是 §6.2 合格 RL pilot。[逐路对照](../../output/marvin/mujoco/stack/debug/rl-stage3-norm-api-20261208T032409/parity.json)

#### 3.5 Stack 的 BC 热启动 + 有界 PPO 短试训（历史预算与预检）

开发分支的高风险整改及待办同步已复核通过。以下为曾批准的 Stack 专用短试训预算及首轮动作预检记录；修改动作基准后的复验、BC-only 早停与离线探针见 §3.6。本预算不用于新的试训；完整 RL 与合格策略采数统一归 §6.2。

| 项目 | 修订方案 |
| :--- | :--- |
| 奖励 | PPO 保持 `γ=0.99`，shaping 改为不含折扣漂移的实测差分：`r = r_task + 2.0 × (Φ′ − Φ) + b − 1e−4 × mean(a²)`。`Φ∈[0,1]` 分段衡量 TCP 接近、夹持后抬升、向目标对齐、放置；同一阶段后退可扣分，进入下一阶段时不得因重标原点制造反向跳变。双指夹持、抬升、目标支撑、释放这四个事件首次经物理证实各奖 `+0.15`，同一回合不重复；不要固定在某高度就反复拿奖。原 evaluator 成功 `+1`、失败 `−1`、其余 `0`，预算截断不当失败；使用实际末态计算差分，不把重置帧或人为清零的势能计进奖励。保持原稀疏导出 reward/done 与所有成功、可见性门槛。开跑前对有进展、静止和回退轨迹分别核对分量、符号及量级。本差分是试训 shaping，不声称具备折扣下的策略不变性。 |
| 控制与网络 | 30 Hz，策略只输出右臂 7 维：世界系平移各轴 **±12 mm/步**、旋转各轴 ±0.015 rad/步、总开度目标增量 **±4 mm/步**。左臂及左夹爪保持该回合初始绝对 SI 目标，从 IK 活动自由度排除；仍输出原 16 维绝对 SI。沿用 `mink` 速度/关节限位和 `ServoDynamicsFilter`，±4 mm 是目标增量，不代表实际一帧可移动 4 mm。Actor/Critic 均为 2×128 Tanh、CPU FP32，Actor 用 TanhNormal；PPO 的 Actor/Critic Adam 学习率分别为 `2.5e−5/3e−4`、`λ=0.95`、clip `0.2`、梯度范数上限 `1`。 |
| 示教与归一化 | 仅用已核对合格的两条 Stack Teacher 录制 **seed 1000/1001**（各 690 条动作）。按同 seed 重仿真，用实测观测和对齐后的绝对动作；通过右 TCP FK 和夹爪开度把目标转成同一 7 维有界动作，不读取历史阶段标签。开跑前核对帧对齐与动作裁剪比例，任一轴超过 5% 样本越界就停下核对，不靠大量裁剪凑数据。Actor 用轻量 BC 拟合有界动作的确定性输出；Critic 在真实 PPO 中优化。Teacher 观测初始化逐维 running mean/std；PPO 只用实际训练观测在 rollout 边界更新，每个 rollout 及其 PPO 更新共用冻结的同一统计快照；裁剪 **±10**，标准差使用按单位的下限。评测、采数只读 checkpoint 的统计与特征顺序，不回流给训练。 |
| 训练记录 | BC 单独存档，不作为本轮正式合格采数候选。仅在可核验的真实 PPO 环境交互及优化之后使用 `policy_source = bc_warmstart_ppo`；checkpoint、导出侧车和报告同时记录示教种子、BC/Actor/Critic 更新数、实际环境步、归一化统计、固定左臂模式与动作上限。评测对照保留 BC-only 和 PPO-after-BC 两份成绩，不能以 BC-only 或 Teacher 回放冒充 PPO 的 2/2。 |
| 时间与步数 | **总墙钟上限 30 分钟**，含预检和示教重放 ≤5 分钟、BC ≤4 分钟（batch 128；240 次后拟合仍不足可放宽，最多 **480 次梯度更新**）、PPO ≤13 分钟且最多 **12,288 真实训练步 / 192 次梯度更新**（8 路 CPU、每路 1 线程；12 轮 × `8×128`，4 epoch，batch 256）、留出评估和 GPU 采数/回读 ≤8 分钟。每回合最多 900 决策；训练根 seed 72000，按 lane/回合派生独立 seed，与示教、评估、采数隔离。评估固定 seed 82000–82003，BC 后及 PPO 第 6/12 轮最多评 3 次、合计最多 10,800 步；采数只做一批，独立 seed 92000/92001、最多 1,800 步。RTX 5090 D 只用于两路 EGL 渲染采数；用已验证的临时环境，不改工作站现有服务。 |
| 停止与验收 | 每段上限或总上限先到即止，非有限值、无法恢复的仿真/IK 错误、动作对齐/归一化/重载不一致时停止，不加预算。只允许真实 PPO 更新后的 checkpoint 在留出原物理评估达到 **3/4** 后进入 EGL；目标是 **2/2 通过原物理和可见性门槛** 且无损 Parquet 回读一致；不达标就报卡在哪一阶段，不换 seed、不放宽门槛。所有试训产物隔离在 debug，不进入正式训练台账。 |

**批准后的防崩口径**：TanhNormal 初始 scale=0.10，始终限制在 0.05–0.15；PPO 第 1–2 轮只更新 Critic，之后 Actor/Critic 学习率分别 2.5e−5/3e−4，熵系数 1e−3。BC 硬上限仍为 4 分钟，240 次后拟合不足最多放宽至 480 次；BC-only 留出评估 <2/4 时停止，不启动 PPO。仅旋转轴超界时可试 ±0.045/±0.05 rad；非旋转轴超此前约定的 5% 直接停止。PPO、留出评估与 EGL 统一 `dr_training.yaml`，checkpoint 部署校验物理/几何 DR 一致性；历史 Teacher 重放仍重建录制时的名义物理。

**本次实测（2026-12-07）**：正式入口在 **10.89 秒**触发标签预检停止。seed 1000/1001 两条原 Teacher 轨迹重放物理成功，共 1,373 个对齐样本；按批准的 ±12 mm / ±0.015 rad / ±4 mm 换算后，X 5.39%、Z 8.67%、旋转 Y 12.24%、旋转 Z 10.34%、夹爪 53.02% 超界。不是仅旋转超界，所以未放宽旋转，也未裁剪后开训。夹爪 728 个超界样本中，568 个已有双指接触且闭合目标小于实测开度；典型夹持段是 30 mm 目标、约 48.3 mm 实测。逐帧下发目标的夹爪增量峰值仅 0.93 mm，问题不是错帧，而是持续目标与实测状态之间的差。相关容器回归 26 项通过。BC-only、`bc_warmstart_ppo`、学习策略各阶段到达率、GPU EGL 两路采数、Parquet 均未执行，不记作 0/2。拒绝将 Teacher 对照写成学习策略证据。[本次预检原始报告](../../output/marvin/mujoco/stack/debug/stack-bc-ppo-trial-20261207T093052/report.json)

#### 3.6 Stack 参考动作复验（不训练）

复验先解决动作表示和控制闭环，不修改任务成功、可见性门槛或既有数据。仅使用 Stack 已有 Teacher 录制的 seed 1000/1001，分别重置至对应名义物理，按同一决策时钟对齐实际下发的 16 维绝对 SI 目标。左右臂/夹爪边界、30 Hz、原 profile/物理/ServoDynamicsFilter、现有独立评估与采数 seed 保持不变；不读取旧阶段标签。

1. **分别核对“标签可表示”与“解码可执行”**：以当前实测值为参考的旧编码只作对照；新编码以同回合前一条已接受的指令为参考，臂 TCP 增量由连续指令的 FK 和世界系旋转差计算，夹爪用连续开度命令差，首帧以前一已知 reset 指令为锚点。逐轴统计原始量纲分布、峰值和越界率；报告若仅用解码限幅才可用，不将其算作通过。再用新编码实际经同一解码/IK/限位/伺服走两次仿真，对比记录目标、输出绝对 SI、实际位姿/开度、接触力、阶段和原物理结果。关节冗余可导致多个等价解，不能用重新编码或直接下发原绝对标签代替解码回放。
2. **臂的虚拟参考与抗积分饱和**：如比较虚拟 TCP，按已接受的增量更新虚拟目标，从物理观测检查位置/旋转参考的领先量；在持续跟踪滞后、IK/关节/速度饱和时限制积累或重锚，避免恢复时突然追赶。只在仿真保存和比对未截断增量、真实接受目标及限幅/重锚证据。夹爪另持独立的绝对目标，零增量保持该目标，不因两指接触/实测无法进一步闭合而重锚到实测开度；保留原合法开度、伺服和碰撞护栏。例：目标 30 mm、实测约 48.3 mm 时，−18.3 mm 是允许存在的夹持偏差，不是当前动作需要再走的 18.3 mm；不能靠降低目标夹持力换越界率。
3. **后续 BC/PPO 的可观测状态与版本一致性**：若使用指令递推，策略必须看到上一条实际接受的命令（或同一时刻命令减测量的有符号残差）；如另有持久虚拟 TCP，也要提供其等价相对状态。仅测量值并非充分状态：同为 48.3 mm 测量，30 mm 与 48.3 mm 的目标会产生不同控制力，零动作的结果不同。该附加观测至少应消除递推参考的隐状态，勿据此声称已覆盖物理/延迟队列的所有隐状态。逐 lane 在真实 reset 初始化锚点，截断下一步用本回合真实末态；BC、PPO、评测和采数在动作计算前用同一帧的测量及上一接受命令，禁止对同一仿真步预测两次而推进参考。记录特征顺序、单位、标准差下限/裁剪、动作参考类型和抗饱和参数，写入 checkpoint 观测/控制契约身份，重载不符即拒绝；新特征必须纳入同一套 BC/PPO 统计与部署只读归一化，零 ROS 和原部署态/VLA 输入不变。
4. **重新申请开训的门槛**：无训练复验必须证明各轴无裁剪越界率满足原 5% 门槛，并证明实际解码路径两条复验都完成 Stack 的原物理成功，且夹持开度/接触证据未退化。报告达不到的轴/阶段与失败原因；不扩大范围、不换 seed、不代用历史 Teacher 标签。复验不是学习策略的成功，不能计入 BC-only、PPO、EGL 采数或 Parquet 验收。即使复验达标，也需用户确认新版动作/观测契约、前置回归及原 30 分钟预算后，才能恢复 BC/PPO。若本轮只能确认表示边界或无法在原限制内稳定解码，训练保持停止。

**本轮无训练实测记录（2026-12-07）**：两条名义物理控制回放均通过；实际解码回放也均通过（seed 1000/1001：686/687 决策），不计为学习策略成绩。共 1,380 个编码样本，48.96 秒。原旋转 ±0.015 rad 时仅 `ry` 超界 8.04%（逐 seed 8.12% / 7.97%），p95/峰值 0.01762/0.01978 rad；限幅累加使末端相对原目标留约 0.163 rad 姿态误差。按既有许可试 ±0.045 rad 后，两条的七轴均 0% 超界，±12 mm 和夹爪 ±4 mm 不变。最终解码相对原目标 TCP 位置/旋转峰值分别 ≤2.51 µm / ≤3.89 µrad，夹爪命令误差 0；真仿真 TCP 路径相对原目标直放的峰值差 ≤0.221 mm，两个回合均保持关节速度限制。夹持时仍保留约 18.6 mm 的目标与实测开度差；这属于维持夹持的伺服差，不是 IK 积分漂移。[逐轴及逐 seed 原始报告](../../output/marvin/mujoco/stack/debug/stack-prev-command-20261207T093941/report.json)

已接通训练沙箱和 TeacherDeployment 的可选共享适配器，reset 以同回合初始实测姿态清空旧命令；checkpoint 记录 `action_reference: previous_command` 并校验对应观测身份，禁止混用。无优化身份/IK 回归 17 项通过。该次回放未启用 anti-windup，不改原回放结果。norm 的任务模块收口仍在 §3.4。

**获批后的前置复验与 Stack 短试训（2026-12-07）**：共享策略观测现包含上一条 16 维下发目标及虚拟 TCP 相对已下发 TCP 的 6 维有符号残差；两端校验 checkpoint 的参考身份、动作上限及 anti-windup。防饱和只限制机械臂虚拟目标残差（50 mm / 0.15 rad），不向实测开度重锚夹爪。seed 1000/1001 用 ±0.045 rad 回放 **2/2 物理成功、零次防饱和触发**，七轴仍 0% 超界，历史夹持差保留约 18.6 mm，前置耗时 23.03 秒。[前置复验](../../output/marvin/mujoco/stack/debug/stack-prev-antiwindup-20261207T094557/report.json)

正式试训耗时 **76.99 秒**，BC 240 次更新后离线留窗 MSE 为 0.000574（同两条示教内留窗，不代表闭环成功）。同样的留出种子 82000–82003：开启 `dr_training.yaml` 时物理成功 **0/4**，只到预抓取 4/4；无 DR 诊断也是 **0/4**，但到达抓取位 4/4，未到双指夹稳。两组抬升及后续阶段均 0/4；因此 DR 使到位变差，但不足以解释未夹稳。保留 `bc_only.pt` 供诊断。按 <2/4 门槛早停，未运行 PPO、未生成 `bc_warmstart_ppo` 候选，未执行两路 EGL/Parquet；不将这些未执行项计为 0/2。[正式试训与名义物理对照](../../output/marvin/mujoco/stack/debug/stack-bc-ppo-aw-trial-20261207T094643/report.json)

PPO、正式留出评估和 GPU 采数入口继续绑定同一物理/几何 DR 配方；本次实际只走到留出评估，无 DR 是独立诊断，不参与准入。

**离线探针结论（2026-12-07）**：无 DR 时单步增量 BC 闭环累积偏位，抓取段脱轨后持续张爪；固定失败位姿强制闭爪仍无法形成稳定双指接触。BC 从 240 增至 2,400 次更新，留窗 MSE 下降约 40%，但名义物理仍是抓取位 4/4、夹稳与成功 0/4。DR 首帧的归一化峰值为 **41.16σ（裁剪前）**：固定左臂 TCP 的 Y 及相关相对坐标在名义示教上近零方差，约 41 mm 的偏移被 1 mm 标准差下限放大，不能靠 ±10 裁剪解决。后续单臂任务剔除非活动臂的零方差特征，使用独立训练种子的 DR 初始观测校准 running mean/std，并在评估/采数冻结训练统计；留出种子不参与校准。这是后续设计经验，未在本分支试训验证。[夹稳探针](../../output/marvin/mujoco/stack/debug/stack-bc-grasp-probe-20261207T095642/grasp_summary.json) · [延长拟合](../../output/marvin/mujoco/stack/debug/stack-bc-fit-probe-20261207T095604/report.json) · [DR 首帧](../../output/marvin/mujoco/stack/debug/stack-bc-ood-probe-20261207T095611/report.json)

**dev 收尾决议（2026-12-08）**：保留 `previous_command` 递推、50 mm / 0.15 rad 机械臂 anti-windup、夹爪不回锚、虚拟 TCP 残差和在线统计；停止在已有 Stack 程序 Teacher 上追加专用 BC 纠偏示教与采样调权。阶段三 dev 工程目标已达成；正式合格 RL 策略与 2/2 RL pilot 采数仍未验收，转 §6.2。

#### 阶段三验收门禁
1. 零 ROS 环境的 reset/step、特权/部署态观测、原伺服/DR/时钟复用和有界并行步进通过对应容器实测；
2. RL 更新、有限 loss/gradient、真实优化、checkpoint 保存重载与动作部署接口短 smoke 通过，记录策略来源、实际步数和资源预算；
3. 少量并行采数、原物理/可见性门禁与拒收隔离、导出字段与无损像素、光照/木纹/背景合成均有工程对照，并按 `AGENTS.md §3.4～§3.5` 覆盖受影响链路。Teacher 正对照、RL 机制短测均不替代 §6.2 的合格 RL 策略 2/2 pilot；新任务准入仍在 §6.0。

---

### 阶段四：真机硬件收口、遥操与 Co-training 部署工具链

- **开发分支**：`dev/tianji-pi05-sim2real`（收敛分支 `norm/tianji-pi05-sim2real`）

- **M1 离线验收**：两任务保留现役 profile、2 点遥操 follower 及 1.0° 单周期保护；Pi05 草案未注册上线入口。按 30 Hz 的 15 点窗口为 500 ms，对齐 100 Hz 的 50 个控制 tick，未批准的低速参数保持未填。假 RealSense 覆盖曝光、白平衡的设置、读回和拒绝；无现场校准值。获批的只读零写修复通过天机与草案联合离线回归 **143 项**：夹爪不写启停寄存器，APEX 不在启停/重连使能或清故障，直接写入口拒绝；无有效或新鲜反馈时不发布，不写入兜底。
- **M2 离线验收**：两条明确标记为 `test_only` 的合成 MCAP 各有 5 组采集、4 条对齐执行标签，共 8 行。三摄以 `640×480 @ 30 Hz` 进入现有 `robot_dataset_io` Parquet 导出，保留 100 Hz 网格上的原始观测/执行时间戳，名义数据集时间保持 30 Hz。24 张嵌入 PNG 逐像素一致，16 轴实际参考与实测状态分开；终止只来自已录制且与成功结果一致的操作者完成标记，没有可校验的终止时间则不补造标签。未填任务阶段、接触力或 Real 来源；非合成模式拒收，完整训练入口也拒绝该合成数据。Runtime 34 项、LeRobot 46 项通过；同一局的直接导出与离线 CLI 产出逐字节一致。[录包预期与输入](../../output/marvin/tianji/stack/debug/m2-mcap-pilot/runtime-source-v5/expected.json) · [Parquet 数据清单](../../output/marvin/tianji/stack/debug/m2-mcap-pilot/lerobot-verified/verified/test_runtime_mcap_fixture_requ0/dataset/manifest.json)
- **M2 后续：完成键晚于最后可导出标签（仅代码核对，非现场结论）**。录制中按 Start，`TeleopAdapter.tick()` 先锁存完成请求；有活动段时请求停机，随后尝试把完成状态写入录包。会话在活动段停止、二次 Stop 围栏及稳定等待完成后收尾；若此前已松开使能键并停稳，则没有活动段需要等待，会话可很快结束。两条路径都没有明确等待一条**完成时刻之后的完整采集对**再关闭录制。因此按键可能晚于最后可用标签，忙/空闲收尾也不能保证完成标记先于录制关闭入包。导出只在录包中的成功完成时间落于 `观测时间 < 完成时间 ≤ 标签时间` 的有效区间时附加人工完成；若无其他录制终止证据，则保持拒收，不回填上一行。合成 MCAP 只验证了已对齐路径，真机上的触发概率和尾部采样尚未验证。
  - **操作者规则**：任务确实完成且在安全静止状态下，保持摇杆中立、松开使能键，不要拖到准备结束录制才按一次 Start；录制收尾后检查本局质检结果。若没有对齐的完成证据，保留原包排查或重录；不要为了补标签继续移动、重新使能、重按完成键或人工挪时间戳。该操作规则不能保证当前版本对齐。
  - **候选边界设计（未实施）**：锁存并提交一次带后端时钟的完成事件后再通知会话收尾；停机、刹停与急停路径照旧，在停止已确认且仅被动录制的前提下，用有上限的尾部采集等待一条真实的完整区间覆盖该事件（相邻观测、有效执行参考或录制可证的静止终态）。超时、反馈缺失、丢弃、急停或录制异常均不补造终止时间；待离线复现“完成已超出末标签、已停稳快路径、停机/录制异常优先”边界后，再评估是否实施。
- **M3 离线验收**：Pi05 新增 `--preflight-only` 并与后续训练复用同一来源门禁。逐来源核对 profile、`interface_digest`、轴序/SI 单位、相机名与顺序、分辨率/帧率及动作时钟；跨来源以 attempt、原始 episode 身份和可核验的 MCAP 摘要检查 train/validation 重叠。两份既有 Stack Sim 各 1 train + 1 validation，预检通过、重叠 0；将 Sim 或 M2 合成试测改称 Real 均拒收。真实源须有独立人工核定并固定摘要的录包、导出和 Parquet 数据链凭据，不能以配置字符串替代。本次无真机 Real 来源验收。LeRobot 定向回归 **77 通过**，刻意排除带优化器更新的单测。[预检](../../output/marvin/mujoco/stack/debug/pi05-stage4-m3/source-preflight.json) · [Sim 改标拒收](../../output/marvin/mujoco/stack/debug/pi05-stage4-m3/source-rejection.log) · [试测改标拒收](../../output/marvin/mujoco/stack/debug/pi05-stage4-m3/test-only-rejection.log)
- **M3 既有 Pi05 重载**：RTX 5090 D 上用被禁用 IPv4/IPv6 的独立探针，核对阶段二 Sim-only 两步包的权重与 `training_args.yaml` 摘要、统计形状和有限性，并以 `local_files_only=True` 加载固定版本 tokenizer。813 个张量严格重载；三摄合成输入一次推理得到有限 `[50,16]` 绝对 SI 输出。不是训练或真机闭环证据。[离线重载](../../output/marvin/mujoco/stack/debug/pi05_stage4_m3/offline-reload/report.json)
- **M4 四步漏斗短验收（仅仿真/隔离）**：固定 OOD seed 3000/3001 各渲染三路 `640×480`，跨种子三路均变化、seed 3000 逐像素可复现；已有 ACT 各输出有限 `[60,16]`，未执行动作。此处是独立 MuJoCo 软件渲染探针，没有跳过生产 NVIDIA EGL 门禁。 [OOD](../../output/marvin/mujoco/stack/debug/pi05_stage4_m4/ood-smoke/render-report.json) · [ACT 输出](../../output/marvin/mujoco/stack/debug/pi05_stage4_m4/ood-smoke/act-report.json)
  - **录包开环**：从既有 `test_only` MCAP 重导出并与原导出逐字节一致，使用既有 Pi05 在断网 GPU 进程逐帧预测首个目标，与 4 条执行参考按观测 ID/后端时间匹配。14 个旋转轴共 56 个轴样本：预测的 30 Hz 目标差中 17 个超过 1.0°，按实际每段 100 Hz tick 均摊仍有 8 个（峰值 6.252°/tick），实发参考均为 0。参考有 4 个显著动作，预测在这些轴均近零；方向一致率无有效分母。报告另含逐轴 SI 误差和幅值分布。均摊不等于真机步长，也不构成低速验收。 [开环报告](../../output/marvin/tianji/stack/debug/m4-open-loop/report.json)
  - **隔离端点**：350 ms 客户端期限内的有效延迟包完成；首包越界零提交、零位移；先接受一包再超时或越界，均 STOPPING → CANCELED，虚拟执行端 220 ms 后归零且与终态参考一致。并发租约均被拒绝，结束后可重新获取。真实 gRPC/ROS 走容器内回环，不是跨物理机器网络或真机制动数据。 [首包越界](../../output/marvin/tianji/stack/debug/m4-pressure/v4/oob_first/summary.json) · [超时](../../output/marvin/tianji/stack/debug/m4-pressure/v4/timeout_after_first/summary.json) · [后续越界](../../output/marvin/tianji/stack/debug/m4-pressure/v4/oob_after_first/summary.json)
  - **切片**：已归档超时窗 17 条执行反馈及开环超步窗 3 条记录，两份各 4 个原件摘要复核一致。Runtime 联合回归 **50 项通过**，含 4 项隔离端点压测。 [超时切片](../../output/marvin/tianji/stack/debug/m4-failure-timeout-v4/failure_slice.json) · [超步切片](../../output/marvin/tianji/stack/debug/m4-failure-open-loop-guard/failure_slice.json)
- **阶段四 norm（基于 dev 提交 `caf8a1c`）**：
  - [x] 两份 `policy_inference_draft.yaml` 已归入各自 `configs/`；绑定注释和单测同步更新，跨出 `shared/` 的 `devices.yaml` 路径验证通过。草案仍不可启动，不改 binding schema、现役 profile 或两点遥操 follower。
  - [x] Real 来源按通用契约核对硬件/人类示教、非合成且非试测、解析后的机器人/后端/任务及时间域、执行反馈与数据链；不再用具体实现或任务名判资格。新增未知来源、错配和非人类示教负例；可用通用契约承载后续拖动示教导入，不代表导入器已实现。
  - [x] 便携 v2 凭据固定原录包、标签及逐局已审核来源事实，以及转换清单、Parquet 和分割元数据。默认预检/训练不再读取 raw 路径或重算 MCAP；本地需要重审时用 `--preflight-only --audit-raw-recordings`。旧版凭据不自动升级为已审核凭据；无真机 Real 验收。 [无 raw 的两路 Sim 预检](../../output/marvin/mujoco/stack/debug/pi05_stage4_norm/lerobot/parquet-only-preflight.json) · [冒充 Real 拒收](../../output/marvin/mujoco/stack/debug/pi05_stage4_norm/lerobot/parquet-only-rejection.log)
  - [x] M3 跳过的 tiny Pi05 训练/保存/严格重载单测已补跑通过；仅合成小模型，无长训。 [短测日志](../../output/marvin/mujoco/stack/debug/pi05_stage4_norm/lerobot/tiny-train.log)
  - **norm 增量回归**：离线 LeRobot **235 项通过**（含 portable Real 凭据/原件审计、Pi05、既有 M2 数据、tiny 短训），共享草案/绑定/动作窗口/follower **63 项通过**。[LeRobot 联合回归](../../output/marvin/mujoco/stack/debug/pi05_stage4_norm/lerobot/combined.log) 本分支未改 `hardware/tianji/src` 或 `runtime/ros2`，按 `AGENTS.md §1.2` 复用 dev 天机 **143 项**、M4 Runtime **50 项**及 M2 Runtime **34 项**通过证据，不重复启动服务或连接真机。规范验收已确认，离线工程已合入 `main`（`7249882`）。
- **2026-12-09 现场上电只读/标定实测记录（工作站 `magicbook`，`hy@192.168.5.75`，仓库已 fast-forward 至 `7427907`）**：
  - **环境与并发边界**：驱动在内核 / `modinfo` / `nvidia-smi` 三处对齐为 **`595.112.07`**（RTX 5090 D `32607 MiB`，`sm_120`，32 线程，`60.5 GiB` RAM，`30.2 GiB` `/dev/shm`）；根分区 `/` 仅余 **`61 GiB`（已用 `94%`）**；容器 `TianJi_Robot`（`PID 7445`）持续占用 UDP `9101`（不占用串口与相机），所有只读检查全程以 `ApexClient(..., enable_udp=False)` 纯 TCP 执行且未中断 `PID 7445`，零双臂使能/运动/清故障。
  - **90C 夹爪零写只读与 `0x0100=0` 实测（未闭环）**：初始零写测试与写入后只读驱动测试均 `modbus_write_calls=0`、`healthy_after_start=true`、`10/10` 有效、`pos_mm=90.0`（`raw 0x060D~0x060E=[0, 0]`，`invert_stroke=true`）、`alarm(0x0612)=0`、`enable/disable/set` 均抛 `PermissionError`（RTT 均值 `29.4 / 29.3 ms`）。**关键未闭环发现**：按获批授权向左右 90C（`/dev/ttyUSB0` `8-1.1`、`/dev/ttyUSB1` `1-3.3`）各单次写入 `0x0100=0`（FC `0x06`，与 `ChangingtekClosedLoop.disable()` 一致）返回无异常，但等待 `0.4 s` 后回读 `0x0100` **仍为 `[1]`**（`0x0604=1`、`0x060C=10`），且远程未人工拨动手指；因此尚未取得 `0x0100=0` 禁用态及动态位移下的 `0x060D` 证据，双夹爪当前仍保持 `0x0100=[1]`。[实测记录](../../output/_system/debug/tianji_calibration/gripper_90c_disabled_0x060d_20261209.json)
  - **在线 `422 mm` FK 对账（通过）**：纯 TCP `9100`（`stand_shoulder_delta_y_mm=±36.5 mm`，每臂 6 姿态，`best_candidate_frame="root_direct"`）：左臂最大 `0.004306 mm`（均值 `0.002860 mm`）/ `0.001344°`，右臂最大 `0.003936 mm`（均值 `0.002805 mm`）/ `0.001704°`。[FK 对账报告](../../output/_system/debug/tianji_calibration/fk_reconcile_20261209_tcp.json)
  - **RealSense 手动曝光/白平衡锁定（通过）**：实验室 LED 照明下关闭 AE 后 `gain` 保持出厂默认（D435I `64`、D405 `16`），30 帧亮度波动 `luma_std <= 0.07`（无 50 Hz 频闪）。已写入 [`hardware/tianji/configs/devices.yaml`](../../hardware/tianji/configs/devices.yaml)：`cam_high`（`254522075303`）`exposure=170` / `white_balance=6500`（D435I CCT 上限，`luma=129.3–129.6` vs 自动 `131.2`）、`cam_left_wrist`（`260322278061`）`exposure=28000` / `white_balance=5400`（`luma=112.7–112.9` vs 自动 `112.1`）、`cam_right_wrist`（`260522272531`）`exposure=30000` / `white_balance=5200`（`luma=124.9–125.2` vs 自动 `127.4`）。三路通过生产 `RealSenseStream` 双轮并发验证（D405 `hardware_reset()` 后 `auto → locked` 与热重启 `locked → locked` 均零超时、精确回读、`30.0–30.8 Hz`、首帧即达稳态亮度；注：D405 在 `pipeline.start()` 后未取帧即 `stop()` 会导致 UVC 挂起，需通过 `hardware_reset()` 恢复）。[扫参汇总](../../output/_system/debug/real2sim_compare/live_20261209_locked/realsense_fine_sweep.json) · [并发锁定校验](../../output/_system/debug/real2sim_compare/live_20261209_locked/locked_validation.json)
  - **空桌 Real2Sim 静态对比（部分完成）**：以锁定参数与纯 TCP 关节/夹爪快照渲染 `422 mm` 空桌仿真对照，`mean_abs_diff` 较首帧冷启动（`live_20261209_tcp`）由 `96.87 / 51.39 / 48.83` 降至 **`32.71 / 40.34 / 36.10`**，双腕指尖轮廓贴合（左腕白指保留与 B1 反装固定指一致的轻微偏移）。实时 ROS Compare HUD 与右腕 ChArUco 重采（`3.204 px -> < 3.0 px`）保持待办。[锁定对比图](../../output/_system/debug/real2sim_compare/live_20261209_locked/compare_grid_real_sim_edge.png) · [对比统计](../../output/_system/debug/real2sim_compare/live_20261209_locked/compare_summary.json)
- **2026-12-10 工作站排期更新（用户确认，本次未远端探机）**：工作站独立 ACT 项目（`TianJi_Robot`）验收已完成，不再阻塞 `sim_dual_arm` 对天机真机与工作站的独占调试（该验收属外部项目，不替代本仓 §4.1 硬件核验与 §6.3 训练验收）。下次开机接入前：将工作站仓库由 `7427907` `git pull --ff-only` 至 `6e2595e`、确认 `TianJi_Robot` 已停用且 UDP `9101` 释放，并清理根分区 `/` 空间。

#### 4.1 真机通用硬件收口与采数接口
1. **硬件修复与复核**（收口 [real2sim-tianji-calibration.md §4](../experiments/real2sim-tianji-calibration.md#L117-L123) 留存待办）：
   - `[ ]` 复装左侧夹爪反向安装的固定手指，验证左右 90C 夹爪空载与负载开合对称（拆装前断电，勿依赖 `0x0100=0`）；
   - `[x]` 在 `tianji` 容器完成在线 `422 mm` 肩宽 FK 对账（2026-12-09 纯 TCP `9100`，`max_pos <= 0.0043 mm`）；
   - `[ ]` 核实 CTAG2F90-C 固件下 `0x0100=0` 回读仍为 `[1]` 的原因，并在真正禁用态下结合现场人工拨动复验 `0x060D` 读数新鲜度；无效则停止，不以使能兜底。
2. **锁定真机相机成像并复检 Compare HUD**：
   - `[x]` 在 `devices.yaml` 中锁定实验室照明下的三路 RealSense 曝光与白平衡并完成 `RealSenseStream` 双轮并发回读验证（更换照明后重测）；
   - `[ ]` 确认 `TianJi_Robot` 已停用且 UDP `9101` 空闲后，复核在线 Compare HUD（`640×480 @ 30 Hz`）实时重合度，并重采右腕 ChArUco 将重投影由 `3.204 px` 收敛至 `< 3.0 px`（静态锁定叠加已完成）。
3. **遥操录制与导出接口**：
   - 用必要的少量机制 pilot 验证 `scripts/record.sh teleop`（或手柄遥操）、阶段标记、原始录包、标签和同契约 `640×480 @ 30 Hz` 扩展 LeRobot 导出。新道具实测、重投影和新任务真机 pilot 在 §6.0，正式真机示教集及真正 Sim-Real 实测在 §6.2～§6.5。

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

## 6. 通用工程完成后：新任务准入、完整训练与最终实测

各阶段通用工程实现和短 smoke 验收完成后，先完成 §6.0 的具体任务工程与准入，再进入完整训练；阶段五按已选子主题纳入。§6.1 的环境/资产准备可独立进行，§6.2～§6.5 的训练与效果验收以 §6.0 通过为前提。任务参数、物理/可见性门禁和工程审查保持原要求，完整训练与真实效果尚未执行时继续保持待验收记录。

### 6.0 完整训练前：新双臂强接触任务确认、建模与短验收

1. **用户确认与实物实测**
   - [ ] 确认任务名称、左右臂操作流程、道具/夹具及接触目标；测量形状、尺寸/公差、质量、质心、材料/表面摩擦、夹持位置及受压后的夹持宽度，记录颜色/纹理/反光等外观。
   - [ ] 明确接触区域、法向/切向力窗、允许滑移和过载边界，以及成功/失败的到位深度或覆盖率、保持时间与容差；缺失项集中记录，参数由用户确认后再落地。
2. **平级任务插件、配方、评价器与奖励**
   - [ ] 新建 `simulation/mujoco/src/robot_backend_sim/marvin/<new_task>/` 的 `scene.py`、`environment.py`、`scene_config.py`、`evaluator.py`、`reward.py`、`plugin.py` 等，并在 `shared/scenarios/marvin/{mujoco,tianji}/<new_task>/` 配置 binding、profiles 与仿真/真机/训练/推理配方。
   - [ ] 按实测建模道具与夹具的接触刚度/柔顺参数（`solref`/`solimp`）、摩擦系数与几何公差。评价器和多阶段奖励消费同一份 `capture_task_observation(scene)` 及双指通用法向/切向接触力，保留语义句柄、零 `rclpy`、原动作窗口与16维绝对SI接口。
3. **先遥操，再任务 RL smoke 与少量 pilot**
   - [ ] 先通过仿真手柄遥操验证物理、接触稳定性、可完成性与评价器，再执行该任务固定小预算的 RL smoke，核对真实优化、保存重载和动作部署。
   - [ ] 使用阶段三通用采数入口完成该任务少量并行 EGL pilot，通过原物理/可见性门禁，核对 `640×480 @ 30 Hz`、背景合成、独立seed/episode、无损Parquet、语言、EE、通用力和实际策略来源/训练步数；现有 Stack/Handover 机制 smoke 独立保留。
4. **新道具真机对账与全训准入**
   - [ ] 用 `probe_gripper_caliper.sh --mode block` 实测新道具压缩夹持宽度并核验仿真参数；在 Compare HUD 核验新道具重投影，补齐任务相关标定和必要的少量真机遥操 pilot/同契约导出。
   - [ ] 按 `AGENTS.md §3.4～§3.5` 完成受影响链路与新任务的四步闭环审查，使用 pilot 隔离产物并回收临时进程。用户确认任务工程通过后，进入完整训练与正式采数；涉及跨端契约、核心物理或评价语义的破坏性改动仍先按 §0 请示。

### 6.1 恢复 Colab 与资产准备

- [ ] 确认可用云端 GPU、内存与固定训练预算；阶段内的短 smoke 允许继续使用工作站现有环境。
- [ ] [`train_pi05_colab.ipynb`](../colab/train_pi05_colab.ipynb) 已切换为 GitHub `git clone`、按 `pi05-assets.json` 固定 `revision` 从 Hugging Face 直下 `pi05_base` 与 `paligemma-3b-pt-224` tokenizer（弹窗掩码输入只读 `HF_TOKEN`，不落盘并校验 SHA-256）、默认 `HARDWARE="auto"` 与 `marvin/mujoco/stack` `smoke` 试训，Google Drive 仅用于数据集上传与模型/日志回传；待在真实 Colab GPU 完成首次试训验收。
- [ ] 同步当前源码、配方和所需数据，核对消费者实际加载路径；训练与推理保持本地资产及离线开关，资产获取只在显式准备步骤执行。

### 6.2 RL-as-Teacher 完整训练与正式数据

- [ ] 在 Colab 无渲染模式以32～64路并发完整训练特权 PPO/SAC，使用初始位姿、动力学、抓偏及外力扰动；在原物理评价器下验证成功率目标 `>= 90%`，归档自动重对位、防卡滞与滑落恢复行为。
- [ ] **合格 RL 策略与 2/2 pilot（待验收）**：用完整大并发训练产出的真实 RL checkpoint 通过原留出物理成功率门槛（Stack 小验收至少 3/4，完整训练仍执行上项 ≥90% 目标），再以匹配训练物理/几何 DR 的两路独立 NVIDIA EGL 采数，要求 **2/2 通过原物理成功与可见性门槛**并完成无损 Parquet 回读。记录来源、优化步数及 checkpoint 身份；Teacher 回放、未训成的机制 checkpoint、BC-only 均不能替代该验收。
- [ ] 上述 pilot 通过后，以8～16路 EGL、完整三层 DR 和分割背景合成采集500～2000条合格 `640×480 @ 30 Hz` 仿真轨迹；逐条保留物理/可见性门禁，校验无损 Parquet、语言、EE及通用接触力字段。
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
- [ ] **当前限制记录（2026-12-10 更新）**：工作站驱动/库不一致已解除（2026-12-09 核查对齐为 `595.112.07`，RTX 5090 D 识别为 `gpu_32g`、`automatic_workers=15`）；外部 ACT 项目（`TianJi_Robot`）验收已于 2026-12-10 完成，排期阻塞解除（实测前确认容器已停用、UDP `9101` 已释放，并将工作站仓库由 `7427907` 拉取至 `6e2595e`）。当前仍余两项环境/部署限制：根分区 `/` 在 2026-12-09 仅余 **`61 GiB`（`94%`）**（大规模采数与全训前需清理空间），以及本机跨 Wi-Fi 尾延迟（曾因约 529 ms RPC 触发 `UNDERRUN`）。既有阶段二 2 步 Pi05 smoke、保存/重载与三端同机有限 3 块闭环保持有效，完整训练与跨机长期稳定性仍待本节收口。[短smoke与同机证据](../../output/_system/debug/pi05_stage2/m10_workstation/acceptance.md) · [规范复验](../../output/_system/debug/pi05_stage2/norm/acceptance.md) · [跨机复验及原始失败](../../output/_system/debug/pi05_stage2/m9-workstation/acceptance.md)
- [ ] **漏斗1 — Sim2Sim视觉OOD**：用实际完整训练模型评测未见纹理、光源方向/色温、干扰物与外参微偏，核对完整成功率及失败分组。
- [ ] **漏斗2 — 真机录包离线开环（不上电）**：将留出的真机观测送入工作站策略服务，比对预测与人工遥操动作方向、幅值，排查视觉、归一化及符号问题。
- [ ] **漏斗3 — 延迟与安全护栏压测**：在最终部署上核对压缩传输、Pi05推理及异步预取的尾延迟，保持 `max_prediction_corrections`、单周期 `1.0°` 限幅与刹停包络。
- [ ] **漏斗4 — 真机低速限幅闭环及失败回流**：实施真正 Sim-Real 策略实测，归档Compare HUD/MCAP及失败切片；按视觉、毫米级对偏、接触卡滞/滑落归因，分别复核样本/背景、标定及柔顺接触参数，并按 `AGENTS.md §0` 审批涉及物理或评价语义的调整。

---

目录导航：[待办规划索引](README.md) · [文档总索引](../README.md) · [功能说明索引](../features/README.md) · [天机 Real2Sim 标定与实施方案](../features/天机Real2Sim标定与实施方案.md) · [天机标定实测档案](../experiments/real2sim-tianji-calibration.md) · [架构扩展与演进指南](../features/架构扩展与演进指南.md) · [根 README](../../README.md)
