# $\pi_{0.5}$ VLA、强化学习（RL）与双臂强接触 Sim2Real 实施总计划

本文是 `sim_dual_arm` 当前阶段的**唯一权威实施总计划（SSOT）**，整合了天机（TianJi）双臂平台已定型的 **Real2Sim 视觉与频率升级方案**、**$\pi_{0.5}$ VLA 训练/跨机推理与 Co-training 架构**、**独立强化学习端 `learning/rl/` 三位一体设计与 Colab 大内存方案**，以及**新双臂强接触任务（装配 / 擦拭）从仿真到真机闭环的分阶段交付路线与验收门禁**。

> **执行准则**：所有开发与收敛严格遵循仓库 [`AGENTS.md`](../../AGENTS.md)（`§0` 全局红线与双阶段 Git 闭环：`dev/<topic>` → 实测验收请示确认 → `norm/<topic>` → 回归验收请示确认 → `squash` 合入 `main`）。

---

## 1. 现状基线与总进度看板

### 1.1 已就位基线（当前 `main`）

- **四维正交解耦骨架**：`shared/robots/marvin/` 本体资产、`shared/scenarios/<robot>/<backend>/<task>/` 三层方案绑定、`output/<robot>/<backend>/<task>/{datasets,models,logs,debug}/` 产物隔离、`./env.sh` 四容器（`runtime`、`mujoco`、`lerobot`、`tianji`）。
- **天机 Real2Sim 几何与伺服对齐**：422 mm 物理肩宽 URDF、FK 对账 `< 0.004 mm`、90C 四连杆 + 软指垫解析几何、3 路 RealSense（`cam_high`、`cam_left_wrist`、`cam_right_wrist`）`cv2.remap` 去畸变居中重投影 `< 3 px`、双臂/夹爪 Sys-ID 伺服延迟步进层（`ServoDynamicsFilter`）、Mirror/Lockstep/Compare HUD 实时对照（实测档案见 [real2sim-tianji-calibration.md](../experiments/real2sim-tianji-calibration.md) 与 [纯手柄遥操与Real2Sim实时对照.md](../features/纯手柄遥操与Real2Sim实时对照.md)）。
- **现有策略与源码资产**：`learning/lerobot/` 已跑通 ACT 转换/训练/gRPC `PolicyService`；受保护离线源码 [`third_party/src/lerobot-act-v0.6.1/`](../../third_party/src/lerobot-act-v0.6.1/src/lerobot/policies/pi05/configuration_pi05.py) 已内置完整 PyTorch 版 `pi05`（流匹配、相对动作、`QUANTILES` 归一化、`224×224`、`RTCConfig`）；[`policy.proto`](../../shared/common/interfaces/policy/policy.proto) 已包含 `Observation.task_text` 与 `JPEG_RGB8` / `PNG_RGB8` 编码枚举；[`rendering.py`](../../simulation/mujoco/src/robot_backend_sim/common/render/rendering.py) 已内置 `render_segmentation`。

### 1.2 总进度跟踪表（每完成一阶段同步勾选与记录分支/证据）

| 阶段 | 核心目标 | 建议开发分支 | 状态 |
| :--- | :--- | :--- | :--- |
| **阶段一** | 机器人级通用底座：光照/阴影修复 + 木纹/背景墙/分割实景背景合成 + 全仓 `30 Hz / 640×480` 升级 + 三层 DR + 通用双指接触力提取 | `dev/sim-visual-30hz-640x480` | `[x] 开发与规范验收已确认，已合入 `main` |
| **阶段二** | 公共 `policy_serving` 上提 + 多槽位 `binding` + 扩展无损 Parquet + 内置 LeRobot `pi05` 适配、跨机 gRPC 推理与 Sim-Real Co-training 管线 | `dev/lerobot-pi05-serving-cotrain` | `[ ] 未开始` |
| **阶段三** | 零 ROS `rl_env` + `learning/rl/`（Colab 特权 RL-as-Teacher）+ 新双臂强接触任务建模 + 强 DR 并行 EGL 采数（500～2000 条） | `dev/rl-teacher-contact-task` | `[ ] 未开始` |
| **阶段四** | 真机左爪复装/道具标定 + 20～50 条真机遥操采数 + 云端 $\pi_{0.5}$ Co-training + 四步漏斗真机闭环验收 | `dev/tianji-pi05-sim2real` | `[ ] 未开始` |
| **阶段五（后续扩展）** | 独立视觉 RL 策略、宏步残差后训练器、真机 4 路视触觉转通用接触力融合、工作站“边拖边录 + 脚踏板”采集导入 | 按子主题独立立项 | `[ ] 规划预留` |

**阶段一验收记录（2026-12-04）**

- 实验室主机完成只读 Mirror / Compare HUD 实测。三路 `640×480` 真机图像在 10 秒内分别达到 `29.7 / 29.9 / 30.0 Hz`（高位、左腕、右腕）。296 组完整真机观测中有 290 组（`98.0%`）与仿真状态及三摄图像按同一源时间戳配对。[同步统计](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/metrics.json) · [高位对比](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/cam_high_side_by_side.png) · [左腕对比](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/cam_left_wrist_side_by_side.png) · [右腕对比](../../output/_system/debug/pi05_stage1_compare/live_20261204_udp/exact_pairs/cam_right_wrist_side_by_side.png)
- 用户确认接受实景背景差异，并采用留存标定数据优化后的最佳候选。右腕独立复验最大逐点重投影误差为 `3.204 px`，原定 `< 3 px` 门槛未通过。[标定复验记录](../experiments/real2sim-tianji-calibration.md#L115)
- 仿真视觉验收留存了光照修复、三场景背景合成和 DR 确定性对比图。[光照对比](../../output/_system/debug/pi05_stage1_lighting/comparison.png) · [三场景背景](../../output/_system/debug/pi05_stage1_background/three_scenes.png) · [DR 确定性](../../output/_system/debug/pi05_stage1_dr/determinism.png)
- Stack 和 Handover 各获两局合格试采，分别生成 ACT smoke 模型。两任务的 smoke 模型均运行闭环至超时并完成录制。以各自试采标签回放的闭环均返回 `TASK_SUCCEEDED`。[Stack 闭环产物](../../output/marvin/mujoco/stack/debug/pi05-candidate-pilot.qReuoOPw/) · [Handover 闭环产物](../../output/marvin/mujoco/handover/debug/pi05-candidate-pilot.0gs4IE3b/)
- 12 月 4 日候选版复验中，`mujoco` 通过 659 项，跳过 1 项缺少 SDK 的协议检查。`runtime` 通过 80 项，另补验 2 项协议检查。`lerobot` 增量验证通过 4 项。`tianji` 的 109 项离线验证于 12 月 3 日通过。
- `norm/sim-visual-30hz-640x480` 基于 `87b1740` 完成规范收敛。四端增量验证通过，MuJoCo 428 项、Runtime 367 项、LeRobot 198 项（含 50 条合成数据转换）、TianJi 离线 109 项。Stack 和 Handover 的四步闭环沿用开发阶段实测证据。
- 同种子下，空桌、Stack、Handover、训练 DR 和 OOD 的三摄共 15 路图像逐像素一致。禁止导入 `rclpy` 后，核心场景与渲染仍可运行。两任务的 `500/1000 ms` 执行窗均为 `2 ms` 和 `10 ms` 控制网格的整数倍。[渲染对比图](../../output/_system/debug/pi05_stage1_norm/visual/render_comparison.png) · [像素对比统计](../../output/_system/debug/pi05_stage1_norm/visual/render_comparison.json)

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
| **7. RL 三位一体与主线优先级** | 新建独立学习端 `learning/rl/`（基于 `TorchRL` + `TensorDict`，`./env.sh` 注册 `rl` 容器用于本地冒烟/推理），重点依托 **Colab 大内存 + GPU EGL** 进程内高并发运行。主线优先落地 **角色一（RL-as-Teacher 特权自动示教与并行采数）**；后续按需扩展 **角色二（独立视觉 RL 策略）** 与 **角色三（宏步残差后训练器）**。 |
| **8. 公共策略服务与多范式绑定** | 将 `PolicyService`、`ChunkedPolicyPipeline` 与 `PolicyModelAdapter` 上提至 `shared/common/python/policy_serving/`，供 `lerobot`（ACT / $\pi_{0.5}$）、`rl` 与未来 VLA 共用。`binding.yaml` 升级支持按范式命名的多槽位字典（`learning.act`、`learning.pi05`、`learning.rl`，在线 RL 槽位不强依赖前置 `dataset`），产物平级归入 `models/<范式前缀>_<YYYYMMDD_HHMMSS>/`（`act_*`、`pi05_*`、`rl_*`、`act_post_*`）。 |
| **9. 统一无损数据集契约** | 扩展版 LeRobot Parquet 分片作为唯一权威数据集格式：支持内嵌**无损 PNG 字节列**（256 MB 分片、像素 100% 无损），统一写入 `observation.state`、`observation.velocity`、`action`、**双臂末端 EE 6D 位姿**、`task` 自然语言指令、`reward` / `done` 以及可选通用接触力诊断列，既可直接供 ACT / $\pi_{0.5}$ / RL 消费，也可通过 `pyarrow` 无损转换为任意外部 VLA 格式。 |
| **10. 算力部署与微调范式** | **云端 GPU**（Colab A100/L4 或云卡）负责 RL-as-Teacher 训练/采数与 $\pi_{0.5}$ 微调；**实验室工作站大显存 GPU（24GB+）**运行 `PolicyService` gRPC 推理服务，`runtime` 通过局域网/本地直连。采用 **Sim 强 DR（500～2000 条）+ 少量 Real 遥操（20～50 条）混合 Co-training**，开启视觉塔保护（`freeze_vision_encoder` / 低学习率 / LoRA）。 |

### 全系统训练—同步—部署全景拓扑

```mermaid
flowchart TD
    subgraph Cloud["云端 GPU (Colab / 云卡, 无 Docker / 100% ROS-free)"]
        SimCore["纯 Python 物理、渲染、DR 与通用接触力核<br/>(robot_backend_sim 物理 + evaluator + reward)"]
        RLTeacher["RL-as-Teacher<br/>(无渲染 32-64 路特权 PPO/SAC)"]
        DataGen["多进程 EGL 640x480@30Hz 渲染 + DR + 分割背景合成<br/>-> 扩展无损 LeRobot Parquet (500-2000 条)"]
        Pi05Train["pi0.5 云端混合 Co-training<br/>(bfloat16 + 视觉塔保护 + Sim/Real 加权采样)"]
        RLFuture["后续扩展: 独立视觉 RL / 宏步残差后训练"]

        SimCore <-->|"特权位姿 + 通用接触力"| RLTeacher
        RLTeacher --> DataGen --> Pi05Train
        SimCore -.->|"可选扩展"| RLFuture
    end

    subgraph Sync["离线权重与产物同步 (Google Drive / rclone)"]
        RealData["少量真机遥操数据集 (20-50 条, 640x480@30Hz)"]
        Models["output/robot/backend/task/models/ (pi05_* | act_* | rl_*)"]
    end

    subgraph Lab["实验室工作站 (24GB+ GPU) 与本机/真机闭环"]
        Serve["公共 gRPC PolicyService (policy_serving :50051, 可选 JPEG/PNG)"]
        Runtime["runtime/ros2 (30Hz 异步流式调度 + 安全护栏)"]
        Backend["simulation/mujoco 仿真 或 hardware/tianji 真机"]

        Serve <-->|"局域网/本地 gRPC"| Runtime <-->|"ROS 2"| Backend
    end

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
- **阶段定位**：打通公共策略服务、无损数据集升级、内置 LeRobot PyTorch `pi05` 适配、跨机工作站推理与 Sim-Real Co-training 引擎，先用已升级至 `30 Hz / 640×480` 的现有基准任务（如 `stack`）验证全链路零 Bug。

#### 2.1 公共策略服务上提与多范式契约升级
- 将 [`learning/lerobot/src/dual_arm_learning/serving/`](../../learning/lerobot/src/dual_arm_learning/serving/server.py) 与 [`PolicyModelAdapter`](../../learning/lerobot/src/dual_arm_learning/adapters/base.py) 上提至公共包 `shared/common/python/policy_serving/`，供 `lerobot`（ACT / $\pi_{0.5}$）、`rl` 与未来自定义 VLA 共享同一 gRPC `PolicyService`、逐轴安全准入与时间融合逻辑。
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
- 在实验室工作站 GPU（24GB+）上实测 $\pi_{0.5}$ 单次 `Predict` 耗时（结合 `bfloat16`、`torch.compile`、`num_inference_steps` 调优至目标 `< 100 ms`），标定 `prefetch_lead_ns` 与 `action_execution_latency_ns`。

#### 2.5 云端 $\pi_{0.5}$ 微调与 Sim-Real 混合 Co-training 引擎
- 在 `learning/lerobot/` 与 `docs/colab/` 落地 $\pi_{0.5}$ 微调入口与 Colab 脚本/Notebook：
  - 支持多数据集源加权混合采样（例如 `sim: 0.75, real: 0.25`，支持对少量真机数据过采样）；
  - 支持任务自然语言指令同义改写池（Language Diversity），训练时按配置随机采样指令文本；
  - 默认开启 `bfloat16`、`gradient_checkpointing: true` 与视觉塔保护（`freeze_vision_encoder: true` 或低学习率 / LoRA），防止海量仿真图把预训练 VLM 视觉表征训过拟合；
  - 图像增广在现有亮度/对比度/噪声/模糊基础上，补充 RealSense 风格色温/白平衡偏移、JPEG 压缩伪影与随机局部遮挡。

#### 阶段二验收门禁
1. 云端（Colab / 云卡）跑通 `pi05` 的 `smoke` 与小规模 Co-training 混合采样验证，模型产物通过离线打包与加载自检；
2. 实验室工作站 24GB+ GPU 启动 `serve_policy.sh`（加载 `pi05`），通过局域网/本地 `runtime` + `mujoco` 在 `30 Hz / 640×480` 下跑通闭环推理，实测端到端延迟稳定在安全预取窗内；
3. 在阶段一的 Sim2Sim 视觉 OOD 测试档下验证 `pi05` + DR 相比无 DR 基线有明显泛化提升。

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

#### 3.3 特权 RL-as-Teacher 训练与大规模 EGL 并行采数
- **特权 PPO/SAC 训练**：在 Colab 无渲染模式下以 32～64 路并发训练特权策略（动作空间支持双臂末端笛卡尔增量经 `mink` IK 转平滑 16 维关节块），并在训练中注入大范围初始位姿随机、强动力学 DR 与轻微抓偏/外力扰动，迫使示教器学会**自动重对位、防卡滞与滑落恢复**。
- **大规模无损采数**：训成后在 Colab 开启 8～16 路 EGL 离屏渲染（`640×480 @ 30 Hz`）+ 完整三层 DR + 分割实景背景合成，并行采样 **500～2000 条**全部通过物理门禁与可见性校验的轨迹，边采边写出阶段二的扩展版无损 LeRobot Parquet 分片（同步写入多样化 `task` 指令文本、EE 6D 位姿与通用接触力诊断列）。

#### 阶段三验收门禁
1. 新双臂强接触任务先通过仿真手柄遥操验证物理与评价器无异常；
2. 特权 RL-as-Teacher 在强动力学与几何 DR 下闭环成功率达标（目标 `>= 90%`），且具备明确的对偏/接触恢复行为；
3. 导出的 500～2000 条 `640×480 @ 30 Hz` 数据集通过完整性校验、随机抽帧视觉复核（光照/木纹/分割背景自然无穿帮）与 `AGENTS.md §3.5` 对应检查。

---

### 阶段四：真机硬件收口、少样本遥操、Co-training 与四步漏斗闭环

- **开发分支**：`dev/tianji-pi05-sim2real`（收敛分支 `norm/tianji-pi05-sim2real`）

#### 4.1 真机前置硬件收口与少样本采数
1. **硬件修复与复核**（收口 [real2sim-tianji-calibration.md §4](../experiments/real2sim-tianji-calibration.md#L117-L123) 留存待办）：
   - 复装左侧夹爪反向安装的固定手指，验证左右 90C 夹爪空载与负载开合对称；
   - 在 `tianji` 容器重跑在线 `scripts/reconcile_fk.sh`，归档 `422 mm` 肩宽实时对账档案；
   - 用 `probe_gripper_caliper.sh --mode block` 实测新任务实物道具的压缩夹持宽度并核验仿真回填参数。
2. **锁定真机相机成像并复检 Compare HUD**：
   - 在 `devices.yaml` 中锁定实验室照明下的三路 RealSense 曝光与白平衡；
   - 在 Compare HUD（`640×480 @ 30 Hz`）下核验双臂与新道具的重投影重合度。
3. **采集少量真机锚定示教**：
   - 使用已打通的 `scripts/record.sh teleop`（或手柄遥操）在真机上采集 **20～50 条**高质量双臂示教（覆盖不同初始摆放与指令变体），导出为同契约 `640×480 @ 30 Hz` 扩展版 LeRobot 数据集。

#### 4.2 云端 Sim-Real Co-training 与四步漏斗验收
1. **云端混合微调 $\pi_{0.5}$**：以阶段三的 500～2000 条强 DR 仿真数据 + 20～50 条真机数据在云端混合微调（推荐批次配比 70%～80% Sim + 20%～30% 过采样 Real，开启视觉塔保护），导出最优 `models/pi05_<ts>/` 同步至实验室工作站。
2. **漏斗 1 — Sim2Sim 视觉 OOD 压力测试**：在训练未见过的桌面纹理、光源方向/色温、随机干扰物与外参微偏配置下评测仿真闭环成功率，确认不依赖特定仿真视觉特征。
3. **漏斗 2 — 真机录包离线开环检查（不上电）**：将留出的真机实拍观测直接送入工作站 `PolicyService`，比对预测动作块与人工遥操动作的方向与幅值相关性，提前排查视觉 OOD、归一化或符号 bug。
4. **漏斗 3 — 跨机延迟与安全护栏压测**：在工作站验证 `640×480` 压缩传输 + $\pi_{0.5}$ 推理 + 异步预取总延迟稳定达标，校紧 `max_prediction_corrections`、单周期 `1.0°` 限幅与刹停包络。
5. **漏斗 4 — 真机低速限幅闭环 & Real2Sim2Real 失败切片回流**：
   - 降低初始速度倍率试跑真机单局闭环；
   - 收集失败局的 Compare HUD / MCAP 切片进行归因迭代：
     - 视觉误判 → 补充对应背景图 / DR 范围或极少量同类真机样本；
     - 毫米级对偏 → 核对腕相机外参或加大腕视角权重 / 补对偏恢复数据；
     - 接触卡滞/滑落 → 微调仿真柔顺接触参数（`solref`/`solimp`/摩擦）并重采恢复轨迹。

---

### 阶段五（后续规划预留）：独立视觉 RL、宏步残差后训练与视触觉力融合

待阶段四主线跑通并稳定后，基于上述同一公共架构按需独立立项推进：

1. **角色二：平级独立视觉 RL 策略（Standalone Peer Policy）**：基于 `learning/rl/` 实现非对称动作块 Actor-Critic（Critic 消费特权状态与通用接触力，Actor 消费部署态缩放 RGB + 16 维关节状态；注：`640×480` 原始图单步 3 路约 `2.76 MB`，视觉 RL Replay Buffer 统一按 `224×224` `uint8` 缓存以将 10 万步常驻内存控制在 `~45 GB` 以内，适配 Colab 50+ GB RAM），并利用 Colab 内置物理闭环成功率在线选模。
2. **角色三：策略宏步残差后训练器（Macro-Step Chunk-Residual SAC）**：只读加载已有 `act_*` 或 `pi05_*` 基准动作块，残差 Actor 输出受逐轴安全包络约束的修正块 `Δq`，以 `M = 10~20` 步宏决策由 Off-Policy SAC 提升接触对位精度与恢复能力，产物输出为 `models/act_post_*` 或 `models/pi05_post_*`。
3. **真机 4 路 DeepTouch 视触觉转通用接触力融合**：在 `hardware/tianji/` 标定并部署视触觉图像到 3D 法向/切向力的轻量化估计器，对齐阶段一建立的通用手指接触力语义接口，随后探索将通用接触力接入 $\pi_{0.5}$ 或残差控制闭环。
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

目录导航：[待办规划索引](README.md) · [文档总索引](../README.md) · [功能说明索引](../features/README.md) · [天机 Real2Sim 标定与实施方案](../features/天机Real2Sim标定与实施方案.md) · [天机标定实测档案](../experiments/real2sim-tianji-calibration.md) · [架构扩展与演进指南](../features/架构扩展与演进指南.md) · [根 README](../../README.md)
