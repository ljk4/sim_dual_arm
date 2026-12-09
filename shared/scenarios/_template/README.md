# 新方案模板（_template）

在 `shared/scenarios/<robot>/<backend>/<task>/` 下新建 `binding.yaml`，以
[`binding.example.yaml`](binding.example.yaml) 为模板，填写实际档案、配方与接口路径。

## 方案、本体资产与实现

- 机器人本体：`shared/robots/<robot>/`，持有跨后端/跨任务复用的 URDF、meshes、公共档案与扩展接口。
- 方案：`shared/scenarios/<robot>/<backend>/<task>/`，持有任务级档案（如 `profiles/robot/profile.json`）、配方引用与任务专用接口。
- 实现：`simulation/`、`runtime/`、`learning/`、`hardware/`，提供实际能力。
- `binding.yaml` 只做选择：实现名、档案路径、配方路径。限位、相机尺寸、训练参数等数值仍留在档案和配方中，不复制进 binding。

当前已实现并被入口接受的取值：

| 字段 | 当前取值 | 接受位置 |
| --- | --- | --- |
| `backend.kind` / `backend.implementation` | `simulation` / `mujoco`、`hardware` / `tianji` | runtime 采集/推理选择与仿真/天机后端 |
| `runtime.implementation` | `ros2` | runtime 采集/推理选择 |
| `learning.act.implementation` / `learning.act.adapter` | `lerobot` / `act` | learning 转换、训练与推理服务 |
| `learning.pi05.implementation` / `learning.pi05.adapter` | `lerobot` / `pi05` | learning 转换、训练与推理服务（`--policy-family pi05`） |

`learning` 按策略范式命名槽位（如 `learning.act`、`learning.pi05`），其中集中声明 `implementation`、`adapter`、`dataset`、`training` 与 `policy_service`。学习阶段的公共结构门禁检查所选槽位的 `adapter` 与 `training`；具体转换和训练入口检查其所需的数据集配方。槽位结构允许在线 RL 省略 `dataset`（独立 RL 入口见 [`learning/rl/README.md`](../../../learning/rl/README.md)）。Runtime 推理仅校验控制与接口配方，学习端策略服务显式选择相应槽位。

`hardware/tianji` 驱动与 `robot_api_msgs` ROS 2 后端已落地并接入 `shared/scenarios/marvin/tianji/{stack,handover}/`（详见[天机硬件后端](../../../hardware/tianji/README.md)）。

## 目录

```text
shared/scenarios/<robot>/<backend>/<task>/
├── binding.yaml            # 方案选择文件
├── profiles/               # 本方案拥有的任务级机器人/观测/动作档案
├── configs/                # 被选中的数值配方（由所属端维护）
└── extensions/             # 任务专用接口
```

除 `binding.yaml` 外，只有本方案独立拥有的文件才建立对应目录；机器人公共资产与公共档案统一保存在 `shared/robots/<robot>/`，并通过 `source_roots` 显式声明。

## 路径基准

- binding 内的所有路径相对 binding 文件所在目录解析，与调用者 cwd 无关。
- `source_roots` 必须相对 binding 目录；`profiles.*`、`recipes.*`、`learning.<family>.{dataset,training,policy_service}`、`interfaces.extension_ros[*]` 必须位于 binding 目录或某个 `source_root` 之内。例如 `marvin/mujoco/stack` 与 `marvin/mujoco/handover` 通过 `source_roots: ["../../../../robots/marvin"]` 声明对 `shared/robots/marvin/` 的访问根，引用其公共观测/动作/控制档案和 `marvin_teacher_api_msgs`。
- `artifact_roots` 可写绝对路径，容器数据根为 `/data`。学习端校验显式模型路径位于 binding 目录、source root 或 artifact root 内。
- `profiles.*`、`recipes.*` 与各学习槽位的配方引用必须是文件，`interfaces.extension_ros[*]` 必须是目录。
- `--robot <robot> --backend <backend> --task <task>` 查找 `<shared-root>/scenarios/<robot>/<backend>/<task>/binding.yaml`；`shared-root` 取显式参数、`SHARED_ROOT` 或容器内 `/shared`。档案 schema 固定从 `<shared-root>/common/interfaces/schemas` 读取。
- 配方内部的 profile、场景、控制路径相对配方文件自身解析；容器内的 `/app`、`/shared`、`/data`、`/build` 为挂载路径。

## 权威配置与模型引用

- 档案唯一权威来源是 `shared/robots/<robot>/profiles/` 或本方案 `profiles/`；结构约束位于 `shared/common/interfaces/schemas/`。binding 加载时会校验 robot/observation/action 三者的绑定关系。
- 配方由所属端维护。binding 只记录选中文件的路径，不接受 `extends`、`defaults` 等继承字段。
- 被选中的配方必须引用 binding 声明的同一个 robot profile。各端启动或选择时会交叉校验 `robot.profile` 一致性。
- 策略服务在同范式仅 1 个完整包时自动选中；多模型并存时须显式传 `--latest` 或 `--model <短目录名或路径>`（互斥），学习端校验 `model.safetensors` 内的模型和档案身份。

## 校验与运行

各端入口在内存中展开 binding 选定的配方（支持通过 `--variant <name|path>` 叠加单层 `extends` 变体，完整参数见 [脚本入口与使用指南](../../../docs/features/脚本入口与使用指南.md)）：

```bash
# mujoco 容器（工作目录 /app）
scripts/backend.sh --robot <robot> --backend <backend> --task <task> --role teacher \
  --seed 0 --run-id teacher-backend
scripts/viewer.sh --robot <robot> --backend <backend> --task <task>  # 宿主机推荐 ./env.sh viewer ...
scripts/backend.sh --robot <robot> --backend <backend> --task <task> --role policy \
  --seed 0 --run-id policy-backend

# runtime 容器（工作目录 /app）；一次构建覆盖全部接口包与 Policy SDK（写入 output/build/）
scripts/build_sdk.sh
scripts/record.sh teacher --robot <robot> --backend <backend> --task <task> \
  --purpose pilot --episodes 1 --max-failures 1
scripts/run_policy.sh -i --robot <robot> --backend <backend> --task <task> --seed 0

# lerobot 容器（工作目录 /app）
scripts/convert.sh --robot <robot> --backend <backend> --task <task>
scripts/train.sh --robot <robot> --backend <backend> --task <task> --mode smoke
scripts/serve_policy.sh --robot <robot> --backend <backend> --task <task> --latest
```

数据（`datasets/lerobot/<name>/`）、模型（`models/<family>_<YYYYMMDD_HHMMSS>[_<tag>][_<ckpt>]/`）、日志和诊断分别写入 `output/<robot>/<backend>/<task>/{datasets,models,logs,debug}/`。

## 更换内容时改哪里

| 更换内容 | 配置切换（现有实现） | 需要新增实现 |
| --- | --- | --- |
| checkpoint | 用 `--model` 指定新的模型目录 | 观测、动作或分块契约变化时同步适配器、处理器与档案 |
| 学习算法 | 已有第二个适配器实现时，选择 `learning.<family>` 槽位及其 `adapter`、`dataset`、`training`、`policy_service` 配方引用 | 在 `learning/` 实现适配器与 bundle 校验（如 RL），再在 binding 选择 |
| 机器人 | 改 `profiles.*` 及 control/stream/follower/scene/task 配方引用 | 在 `shared/robots/<robot>/` 添加资产与档案，并在对应仿真/硬件后端补全驱动与插件 |
| 执行后端 | 改 `backend.implementation` 与后端配方 | 新增 `simulation/<backend>/` 或 `hardware/<backend>/` 并实现 `robot_api_msgs` |
| 任务 | 改 `backend.task_type`、task 配方与扩展引用 | 任务逻辑在所属端实现；任务专用接口放 `extensions/` |
| 新观测/动作能力 | 在现有协议内用已支持的字段组合出新档案 | 在 `shared/common/interfaces` 演进公共协议，并在生产/消费两端实现 |

目录导航：[方案目录](../) · [marvin/mujoco/stack 方案](../marvin/mujoco/stack/README.md) · [文档索引](../../../docs/README.md)
