# LeRobot ACT / Pi05 学习与策略服务

提供无 ROS 依赖的无损 LeRobot 数据集转换、ACT / Pi05 离线训练、Sim-Real 加权 Co-training 与公共 gRPC Policy 推理服务（默认监听 `127.0.0.1:50051`）。

## 目录结构

| 目录 / 文件 | 说明 |
| :--- | :--- |
| `src/dual_arm_learning/` | 学习端 Python 包，包含 `dataset/`（数据转换）、`dataset_recipe.py`（多源/变换配方）、`training/`（ACT 训练与通用数据工具）、`pi05_training.py`、`pi05_package.py` 与 `adapters/`（模型适配器）；`cli.py`、`policy_cli.py`、`policy_config.py` 与 `scenario.py` 负责 CLI、方案变体、模型加载与服务入口 |
| [`shared/common/python/policy_serving/`](../../shared/common/python/policy_serving/) | 算法无关的公共 gRPC 策略服务、动作块流水线、逐轴安全准入与时间融合；学习端将模型适配器注入公共服务 |
| `configs/` | 容器环境配置 `container.env` |
| `docker/` | `Dockerfile`、[`docker-compose.yml`](docker/docker-compose.yml)（`network_mode: host`）与 [`learning-source.json`](docker/learning-source.json)（固定 LeRobot 版本、Python 版本与基础镜像声明） |
| `scripts/` | 容器内单职责入口脚本：`convert.sh`、`train.sh`、`serve_policy.sh`、`test.sh` |

---

## 本机容器快速使用与常用脚本

首次在本机使用学习端前，先按 [`third_party/README.md`](../../third_party/README.md) 准备 `third_party/` 离线源码与权重，在 `runtime` 容器内执行 `scripts/build_sdk.sh` 生成 Policy SDK（输出至 `output/build/generated/policy-sdk/`），再构建并进入 `lerobot` 容器：

```bash
./env.sh build lerobot
./env.sh lerobot
```

在 `lerobot` 容器内执行，使用 `--robot <robot> --backend <backend> --task <task>`（可配 `--variant <name|path>` 叠加单层 `extends` 变体）或 `--config <recipe>` 选择配方。完整参数说明统一见 [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md)：

- `scripts/convert.sh`：将合格采集数据转换为内嵌无损 PNG 的训练/验证 LeRobot Parquet 数据集，单片上限为 256 MiB（输出到 `output/<robot>/<backend>/<task>/datasets/lerobot/<name>/`，默认 `base`）。
  `--dataset <name>` 与转换的 `--output-root`、训练的 `--data-root` 分别互斥。显式 `--config` 的命名选择位于所配数据目录的同级；多源 Pi05 在 YAML 逐源指定目录，不接受单个 `--dataset`。
  划分由 `SHA-256("<split_seed>:<原始录制 episode_id>")` 与验证阈值决定；相同策略下，重排或取子集不会换边。两局 pilot 在转换变体中将留出录制 ID 写入 `pinned_validation_ids`，保持其余轨迹在训练侧；任何一侧为空都会报错。
- `scripts/train.sh`：默认 ACT，`--policy-family pi05` 选择 Pi05。用 `--tag <label>` 标记实验；模型目录为 `models/<family>_<YYYYMMDD_HHMMSS>[_<tag>][_<ckpt>]/`，每包只有 `model.safetensors` 与 `training_args.yaml`。ACT `full` 可用 `--sample-filter <rule.yaml>` 替换锚点规则，或用 `--no-sample-filter` 禁用；两者互斥，Pi05 不使用这套过滤。
- 配方可设 `checkpoint.export: [best, last]` 与/或 `checkpoint.save_every_steps: 1000`。`best` 需要实际验证，不支持无验证模式；周期快照后缀为 `_s<step>`。不声明选项时仍只产出最小单包。日志、指标与终态摘要单独写入 `logs/training/`。容器没有 `.git` 时可注入 `TRAINING_GIT_COMMIT`，否则血缘记录为 `unknown`。
- `scripts/serve_policy.sh`：同范式只有一个完整模型时自动选中；多个时须传 `--model <短目录名或路径>` 或 `--latest`（互斥）。短名仅在当前场景的 `models/` 查找；显式路径也可指向 `model.safetensors`。
  `--port <1..65535>` 覆盖配方监听端口，不改监听地址；默认日志路径附加 `_p<端口>`，同秒启动可分别保存配置与日志。
- 策略可以要求 Profile 相机的有序子集，Runtime 仅在推理请求中投影，原始采集和录制仍全视角；跨端握手继续校验完整 Profile 与 ObservationSchema。
- 配方可选择 `model.preprocess.mask_cameras` 遮挡模型输入，以及按顺序执行 `model.postprocess`。两者默认为空。最终安全检查固定执行；`--save-predictions` 的 `raw`、`postprocessed`、`admitted` 是诊断数据，不是实际执行回执。
- `scripts/test.sh`：运行容器内 `pytest` 测试。

数据集包含三路 RGB、16 维 `observation.state` / `observation.velocity`、16 维绝对 SI `action`、双臂 `observation.ee_pose`、`task` 文本与 `reward` / `done`。EE 为使用同一 URDF 与 TCP 配置、由测得关节位置计算的根坐标系 `xyz + rotvec`，每臂 6 维。`done` 按 `label_time` 对齐录包中的 `TaskState.terminal`；跨过首个成功任务状态的标签 `reward=1`，其余为 `0`。缺少图像、关节、运动学或任务状态来源时拒绝转换。

多源与有序变换配方（`sources` / `source_domain` / `max_episodes` / `apply_transforms_to_validation` / `transforms`，支持 `camera_subset`、`trim_static_physical`、`temporal_resample`（`uniform_downsample` / `adaptive_slow`）与 `action_align`）：
- `camera_subset`、`uniform_downsample` 与 `action_align` 对 train/validation 两侧生效；`trim_static_physical` 与 `adaptive_slow` 默认仅作用于训练集（可通过 `apply_transforms_to_validation: true` 开启验证集变换）；派生产物不能复用 Real v2 凭据。
- `temporal_resample/adaptive_slow` 的 `control_constraints` 可内联或指向 YAML，格式均为 `{max_step_si: {<轴名>: <正数>}}`。必须覆盖 profile 全部轴，旋转轴用 rad、线性轴用 m。这是相邻保留锚点的位移限制，不是 `marvin_control.yaml` 的控制器加速度/容差配置。
- `action_align` 用观测时间加 `action_lead_ns` 精确查找已有动作标签，不做取整、就近替代或插值。名义 30 Hz 的 33,333,333 ns 在 100 Hz 控制网格上可能实际为 30/40 ms，在 500 Hz 上可能为 32/34 ms，不能直接用名义值做精确重对齐。若原始动作已按采集相邻帧对齐，可省略该变换；要重对齐，先核对录制时钟上存在所需偏移。
- 仅裁剪相机不改变动作时钟；样本过滤仍严格检查相邻采集节拍。

可选诊断列 `observation.contact_force` 为 `float32 (4,3)`，固定行序为 `left finger1 / left finger2 / right finger1 / right finger2`，列序为 `each_gripper_local` 坐标系的 `XYZ`，单位 N；X 是带符号闭合轴合力，Y/Z 是切向合力。该列独立于 ACT / Pi05 的模型输入，仅用于诊断保存。

四指测量来自 `TaskObservation`，在同一 30 Hz `Capture` 冻结，经后端日志的标量字段 `contact_force_json` 录包并导出，按 `episode / epoch / state_seq / observed_time` 精确对应观测。接触力使用观测采样时间，独立于 `reward` / `done` 的 `label_time` 对齐与 terminal 状态保持。所有来源逐帧具有测量时写出该列，全部缺失时省略，部分缺失则拒绝转换；旧录包缺少真值时不能补造零测量。

```bash
scripts/convert.sh --robot marvin --backend mujoco --task stack
scripts/train.sh --robot marvin --backend mujoco --task stack --mode full
scripts/serve_policy.sh --robot marvin --backend mujoco --task stack --latest
```

> `convert.sh` 和 `train.sh` 启动时会打印配置文件与有效参数，终端使用原地刷新的单行进度条，详细日志写入启动时提示的日志文件。完整参数说明见 [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md)。

---

## Pi05 离线训练与策略服务

按[第三方资产说明](../../third_party/README.md)准备 `/third_party/weights/pi05_base/` 与 `/third_party/weights/paligemma-3b-pt-224-tokenizer/`，并将合格录制转换为上述无损数据集。在 `lerobot` 容器内执行：

```bash
scripts/train.sh --policy-family pi05 \
  --robot marvin --backend mujoco --task stack --mode smoke

scripts/serve_policy.sh --policy-family pi05 \
  --robot marvin --backend mujoco --task stack --latest \
  --tokenizer-dir /third_party/weights/paligemma-3b-pt-224-tokenizer \
  --num-inference-steps 5
```

Stack 的 [pi05_training.yaml](../../shared/scenarios/marvin/mujoco/stack/configs/learning/pi05_training.yaml) 通过 `sources` 字典选择数据来源。每个来源声明 `dataset`（数据集配方路径）、`root`（已转换数据集根目录）、`domain`（`sim` 或 `real`）、`weight`（正采样权重）和 `task_texts`（同义指令池）。混合训练可分别设置仿真与真机来源，例如 `sim.weight: 0.75`、`real.weight: 0.25`。源权重归一化后按各源有效 50 步 anchor 数量校正，再通过有放回采样实现少量真机数据过采样。模型共享的归一化统计来自所有来源 `train` 划分的未加权并集。

先用 `scripts/train.sh --policy-family pi05 --config <训练配方> --preflight-only` 做无训练验收。它报告逐来源的 profile 摘要、`interface_digest`、轴序与 SI 单位、相机顺序、分辨率、频率及划分结果。语义 profile 可以分别验证；混采仍要求设备无关接口摘要、帧率与动作时钟相同。

`domain: real` 只是声明。真实来源还须在该源配置中设置 `provenance_attestation` 和操作者独立核定的 `provenance_attestation_sha256`。使用 v2 JSON 凭据：`dataset_manifest_sha256` 固定转换清单，`dataset_data_sha256` 固定训练/留出 Parquet 与两组 `meta/info.json`、`meta/stats.json`；`episodes` 按 attempt ID 固定原始 Runtime/标签摘要及经复核的 `runtime-capture-v1` 来源事实和 MCAP 摘要。合成、试测或不具备已审核来源证据的数据不能作为 Real。凭据验证的是经人工审核的数据链，不替代设备认证。

默认预检和训练只读已转换数据与固定的凭据，Colab 可不挂载原始 MCAP。原始录包及标签仍保留在本地，需要重审时在无训练命令上追加 `--audit-raw-recordings`；从保留在清单路径的原件逐一复核，而不会进入训练。旧版仅含文件摘要、未携带已审核事实的凭据不能用于无原件准入。

Pi05 默认采用 `bfloat16`、`gradient_checkpointing: true`、`freeze_vision_encoder: true` 与 `train_expert_only: true`，冻结视觉塔和 VLM，训练动作专家及其投影层。每个 `pi05_<时间戳>/` 模型目录保留最小两文件：`model.safetensors` 包含权重、归一化统计、处理器与观测/动作契约，`training_args.yaml` 记录训练设置；tokenizer 由独立的本地离线资产目录提供。

局域网直连时，在策略配方中将 `service.bind_address` 设为 `0.0.0.0`，在 Runtime 配方中将 `policy.endpoint` 指向 `<工作站IP>:50051`。`policy.image_encoding` 可选 `RAW_RGB8`、`PNG_RGB8` 或 `JPEG_RGB8`，JPEG 质量由 `policy.jpeg_quality` 设置。`prefetch_lead_ns` 与 `action_execution_latency_ns` 应按实际图像传输、模型推理和执行延迟测量结果配置。

云端训练使用 [train_pi05_colab.ipynb](../../docs/colab/train_pi05_colab.ipynb)。Notebook 直接从 GitHub 克隆仓库，并在显式准备步骤中按 [pi05-assets.json](docker/pi05-assets.json) 锁定的版本从 Hugging Face 直下 `lerobot/pi05_base` 与 `google/paligemma-3b-pt-224` tokenizer（弹窗掩码输入只读 `HF_TOKEN`，不落盘）并校验 SHA-256；数据集上传与训练产物回传通过 [sync_drive_rclone.ipynb](../../docs/colab/sync_drive_rclone.ipynb)（`rclone` / Google Drive）完成，训练与模型重载阶段保持离线开关。

---

## 远端 GPU 机器部署与 SSH 隧道联调

除了三端容器全部跑在本机之外，也可以把**学习端放在远端 GPU 机器**（训练 + 策略推理），**本机只跑运行端与后端**，两者通过 SSH 隧道连接：

```text
本机: mujoco ◀──ROS 2──▶ runtime ──gRPC──▶ 127.0.0.1:50051
                                                  │
                                              SSH 隧道
                                                  ▼
远端:                                       127.0.0.1:50051 (lerobot)
```

### 第一步：搭建远端学习端环境（二选一）

#### 方式 A：云服务器（无 Docker，使用仓库 `uv` 初始化脚本）

适用于没有 Docker、只提供 NVIDIA 驱动与 CUDA 的云服务器。仓库内 [`setup_colab_learning.sh`](../../docs/colab/scripts/setup_colab_learning.sh) 根据 [`learning-source.json`](docker/learning-source.json) 一步完成全部初始化：准备并校验 `third_party/`、在 `output/_system/uv/` 与 `.venv/` 中安装 `uv` 与 Python 3.12、选择 PyTorch 与学习端依赖、生成 Policy SDK（`output/build/generated/policy-sdk/`）、写出 `.env.learning` 并执行自检。

以下全部命令在**远端仓库根目录**执行：

```bash
bash docs/colab/scripts/setup_colab_learning.sh
```

常用可选参数：
- `--cache-dir <dir>`：指定持久化缓存目录（复用已下载的 LeRobot 源码包与 ResNet18 权重）。
- `--torch-index-url <url>`：显式覆盖 PyTorch wheel 源。

激活 `.env.learning` 后即可直接运行学习端脚本（新开终端执行 `source .env.learning`）：

```bash
source .env.learning
bash learning/lerobot/scripts/convert.sh --robot marvin --backend mujoco --task stack
bash learning/lerobot/scripts/train.sh --robot marvin --backend mujoco --task stack --mode full
bash learning/lerobot/scripts/serve_policy.sh --robot marvin --backend mujoco --task stack --latest
```

#### 方式 B：GPU 工作站（有 Docker，使用项目容器）

适用于已安装 NVIDIA 驱动、Docker Compose 插件和 NVIDIA Container Toolkit 的工作站。所有命令在**远端仓库根目录**执行：

1. **准备第三方源码与权重**（详见 [`third_party/README.md`](../../third_party/README.md)）。
2. **创建宿主机输出目录、构建镜像、生成 Policy SDK 并进入容器**：
   `lerobot` 容器以只读方式将宿主机 `output/build/generated/policy-sdk/` 挂载至 `/opt/policy-sdk`：

   ```bash
   mkdir -p output/build/generated/policy-sdk
   ./env.sh build lerobot
   docker compose -f learning/lerobot/docker/docker-compose.yml run --rm --no-deps \
     -v "$PWD/output/build:/build" lerobot \
     python3 /shared/common/tools/scripts/generate_policy_sdk.py --output /build/generated/policy-sdk
   ./env.sh lerobot
   ```

3. **在 `lerobot` 容器内（工作目录 `/app`）运行转换、训练与策略服务**：

   ```bash
   scripts/convert.sh --robot marvin --backend mujoco --task stack
   scripts/train.sh --robot marvin --backend mujoco --task stack --mode full
   scripts/serve_policy.sh --robot marvin --backend mujoco --task stack --latest
   ```

### 第二步：本机通过 SSH 隧道联调（通用）

1. **同步数据或模型（在本机仓库根目录执行）**：

   ```bash
   # 将本机采集的原始数据传给远端用于转换和训练
   rsync -aR output/marvin/mujoco/stack/datasets/raw/ user@remote:/path/to/sim_dual_arm/

   # 或把本机已有模型传给远端用于推理
   rsync -aR output/marvin/mujoco/stack/models/act_YYYYMMDD_HHMMSS/ user@remote:/path/to/sim_dual_arm/

   # 训练完成后，将远端模型拉回本机
   rsync -aR user@remote:/path/to/sim_dual_arm/./output/marvin/mujoco/stack/models/act_YYYYMMDD_HHMMSS/ .
   ```

2. **远端启动策略服务并保持运行**：按方式 A 或方式 B 启动 `serve_policy.sh`（默认监听 `127.0.0.1:50051`）。
3. **本机建立 SSH 本地转发（在本机宿主机新终端保持运行）**：

   ```bash
   ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:50051:127.0.0.1:50051 user@remote
   ```

   > 若本机 `50051` 端口已被占用，可转发至其他本地端口（如 `-L 127.0.0.1:15051:127.0.0.1:50051`），并在推理命令中追加 `--policy-endpoint 127.0.0.1:15051`。

4. **本机启动后端与推理**：

   ```bash
   # 单局或交互推理（先在宿主机执行 ./env.sh runtime 进入容器后执行）
   scripts/run_policy.sh --robot marvin --backend mujoco --task stack \
     --seed 20000
   scripts/run_policy.sh -i --robot marvin --backend mujoco --task stack \
     --seed 20000

   # 批量并行评估与本地对照汇总（在本机宿主机仓库根目录执行）
   ./eval_parallel.sh --robot marvin --backend mujoco --task stack \
     --episodes 10 --workers auto
   ./eval_summary.sh --robot marvin --backend mujoco --task stack --output-format markdown
   ```

---

## Google Colab 云端数据转换与训练

如使用 Google Colab 高 RAM 运行时与 Google Drive 进行数据集转换、缓存与模型中转，可配合以下 Notebook：

- [`docs/colab/sync_drive_rclone.ipynb`](../../docs/colab/sync_drive_rclone.ipynb)：在本机 Python 环境中通过 `rclone` 上传仅含合格 `export/`（不含 MCAP）的 `raw_exports.tar` 或已转换的 `lerobot.tar`，查看云端清单以及拉回转换数据集、训练模型与日志。
- [`docs/colab/train_act_colab.ipynb`](../../docs/colab/train_act_colab.ipynb)：在 Colab 运行时中调用 [`setup_colab_learning.sh`](../../docs/colab/scripts/setup_colab_learning.sh) 自动配置环境，支持利用 `/dev/shm` 内存盘执行大内存数据转换并自动回传 `lerobot.tar`，随后在 GPU 运行时完成资源探测、按 batch 比例自适应缩放训练步数、周期绘制损失曲线并将模型回传至 Google Drive。
- [`docs/colab/train_pi05_colab.ipynb`](../../docs/colab/train_pi05_colab.ipynb)：从 GitHub 克隆当前源码，按固定 `revision` 从 Hugging Face 直下并校验 Pi05 基础权重与 tokenizer（弹窗掩码输入只读 `HF_TOKEN`），默认通过 `HARDWARE="auto"` 自动适配 GPU 精度与梯度累积，经 Google Drive 拉取数据集并回传两文件模型与训练日志。

---

目录导航：[上级目录](../../README.md) · [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md) · [第三方源码说明](../../third_party/README.md) · [Colab ACT 训练](../../docs/colab/train_act_colab.ipynb) · [Colab Pi05 训练](../../docs/colab/train_pi05_colab.ipynb)
