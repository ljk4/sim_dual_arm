# RL-as-Teacher 学习端

纯 Python 特权 Teacher 通过 Gymnasium 环境直连 MuJoCo，使用 TorchRL / TensorDict PPO 和 mink IK。Actor 的双臂笛卡尔增量在各环境进程内转换为16维绝对 SI 目标，由已有 RobotIO / ServoDynamicsFilter 步进。物体、TCP、接触力和奖励共享一次结构化 TaskObservation。

## 目录结构

| 目录 | 说明 |
| :--- | :--- |
| `src/dual_arm_rl/` | RL 核心包（`cli.py`、`ppo.py`、`bc_ppo.py`、`env_factory.py`、`teacher.py`、`collector.py`、`collection.py`、`export.py`） |
| `scripts/` | 容器内单职责脚本：`train.sh`、`collect.sh`、`test.sh` |
| `configs/` | 容器环境配置 |
| `docker/` | `Dockerfile`、`docker-compose.yml`（默认 CPU）与 `egl.compose.yml`（`RL_EGL=1` 启用 NVIDIA EGL） |

宿主机显式构建并进入独立环境：

```bash
./env.sh build rl
./env.sh rl
```

容器内 `/app` 执行有限工程 smoke，显式选择方案和预算：

```bash
scripts/train.sh --robot marvin --backend mujoco --task stack \
  --mechanism-smoke --num-envs 2 --rollout-steps 16 --episode-steps 8 \
  --updates 2 --batch-size 32 --time-budget-s 120 \
  --output /data/marvin/mujoco/stack/debug/rl_smoke
```

也可用 `--config <simulation_backend_recipe>` 替代三元组选项。启动输出 binding、实际配方、产物路径及有效参数。`teacher.pt` 保存 Actor/Critic、优化器、随机状态、语义布局、策略来源和实际训练步数；`smoke.json` 记录有限 loss/gradient、Actor/Critic 更新量、重载一致性和部署输出。

`--mechanism-smoke` 使用动作变化惩罚检查优化链路，任务成功验收保持待定。阶段三完成公共环境、学习、部署及通用采数/导出工程；新强接触任务的流程、道具实测、建模、奖励/评价器、仿真手柄验证和任务短 smoke 集中在总计划 §6.0，完成后进入 §6.2 的完整训练与规模采数。

`TeacherDeployment` 读取本地仿真特权状态，输出绝对 SI 动作。部署态观测接口只暴露 RGB、16维关节位置与语言；公共 PolicyService 保持原输入契约。现有服务接入视觉 Actor 属后续阶段。

默认 Compose 使用 CPU `runc`，源码与 shared 只读，只有 `/data` 可写。各向量环境独立持有 model/data/seed/episode，终态后显式局部 reset，采样不纳入 reset-only 帧。

## 并行 EGL pilot

宿主机先用 `nvidia-smi` 确认驱动正常，再执行 `RL_EGL=1 ./env.sh rl` 进入使用 NVIDIA EGL 的 RL 容器。渲染与分割统计复用仿真端的 SceneRenderer，Actor 仍使用 CPU。容器内用现有 checkpoint 运行两路短测：

```bash
scripts/collect.sh --robot marvin --backend mujoco --task stack \
  --checkpoint /data/marvin/mujoco/stack/debug/rl_smoke/teacher.pt \
  --purpose pilot --episodes 2 --num-envs 2 --max-steps 4 --time-budget-s 75 \
  --output "/data/marvin/mujoco/stack/debug/rl_pilot_$(date +%Y%m%d_%H%M%S)"
```

`--policy-family` 选择 binding 已声明的学习槽。只有一个数据配方，或多个槽共享同一配方时，可省略该参数；多个不同配方须明确选槽或传入 `--dataset-config`。传入 `--dr-profile` 或 `--background-config` 可为本次运行选用已有的 DR 或背景配方。

Stack 和 Handover 从实测接触、位姿、支撑和夹爪开度记录阶段事件；`episode.json` 包含物理事件时间和该阶段首次渲染帧的观测编号。缺少门禁要求的阶段或画面时按拒绝处理。合格局才写入 `parquet/` 并逐批回读校验；拒收原始记录单独保存在本次 debug 输出的 `rejected/` 中。若没有合格局，只生成原始诊断和 `collection.json`，不创建 Parquet。用该报告的 `qualified_episodes`、`rejected_episodes` 和 `rejection_gate_counts` 核对结果。

扰动通过 `RLEnv.reset(options={"object_offsets": {name: [dx, dy, dz, rx, ry, rz]}})` 和 `set_external_wrenches({name: [fx, fy, fz, tx, ty, tz]})` 显式提供，采用世界坐标与 SI 单位；reset 清除外力。初始三层 DR 和观测噪声复用场景配置。IK 在私有模型中冻结非机械臂自由度，保留臂轴限位和速度限制。Stack 和 Handover 已用既有 Teacher 动作回放验证阶段记录与可见性门禁；合格的 RL 策略 pilot 仍待完成。具体新任务的碰撞约束、奖励和成功判据在 §6.0 落地。

测试按仓库 `tests/README.md` 将源码送入 `rl` 容器 `/tmp`，使用 `scripts/test.sh` 执行 `tests/unit/rl/` 和 `tests/unit/simulation/test_rl_{env,ik}.py`。Colab 入口为 `docs/colab/scripts/setup_colab_rl.sh` 和 `docs/colab/train_rl_colab.ipynb`，依赖只在显式准备时安装，训练与重载保持本地离线。
