# 配置第三方源码与权重

初次使用学习端前，在**仓库根目录**准备固定版本 LeRobot 源码，以及所用策略的离线权重。资产位于 `third_party/src/` 与 `third_party/weights/`，均已加入 `.gitignore`，可长期保留复用。

## 1. 准备 LeRobot 源码

目标目录为 `third_party/src/lerobot-act-v0.6.1/`，版本锁定于 [`learning/lerobot/docker/learning-source.json`](../learning/lerobot/docker/learning-source.json) 中的提交 `7e241bd630a3719a56157a497ce5d08f244784f1`。在仓库根目录执行：

```bash
mkdir -p third_party/src/lerobot-act-v0.6.1
curl -fL https://github.com/huggingface/lerobot/archive/7e241bd630a3719a56157a497ce5d08f244784f1.tar.gz \
  | tar -xz --strip-components=1 -C third_party/src/lerobot-act-v0.6.1
```

首次准备使用空目标目录；已有源码与权重作为离线资产保留。

## 2. 下载并校验 ResNet18 权重

ACT 视觉骨干使用 TorchVision 官方 `ResNet18_Weights.IMAGENET1K_V1` 权重（`third_party/weights/resnet18-f37072fd.pth`）。下载并执行 SHA-256 校验（输出 `OK` 即通过）：

```bash
mkdir -p third_party/weights
curl -fL -o third_party/weights/resnet18-f37072fd.pth \
  https://download.pytorch.org/models/resnet18-f37072fd.pth
echo "f37072fd47e89c5e827621c5baffa7500819f7896bbacec160b1a16c560e07ec  third_party/weights/resnet18-f37072fd.pth" | sha256sum -c -
```

## 3. 准备 Pi05 权重与 PaliGemma tokenizer

Pi05 使用 [LeRobot PyTorch 基础权重](https://huggingface.co/lerobot/pi05_base)及 [PaliGemma tokenizer](https://huggingface.co/google/paligemma-3b-pt-224)，按以下目录保存：

| 宿主机目录 | 必需文件 |
| :--- | :--- |
| `third_party/weights/pi05_base/` | `config.json`、`model.safetensors`、`policy_preprocessor.json`、`policy_postprocessor.json` |
| `third_party/weights/paligemma-3b-pt-224-tokenizer/` | `config.json`、`tokenizer_config.json`、`special_tokens_map.json`、`added_tokens.json`、`tokenizer.json`、`tokenizer.model` |

固定版本分别为 `lerobot/pi05_base@22c30e5b34f9e7ab738b1b34fc2fc5ecfe2d28f0` 和 `google/paligemma-3b-pt-224@35e4f46485b4d07967e7e9935bc3786aad50687c`。基础权重文件大小为 `14,467,165,872` 字节，tokenizer 文件合计约 `22 MB`。

在可联网的资产准备环境使用 [Hugging Face CLI](https://huggingface.co/docs/huggingface_hub/guides/download)。PaliGemma 的访问账户须先在模型页接受 Gemma 条款，并通过 `hf auth login` 登录。以下命令只获取上述固定版本的指定文件：

```bash
asset_staging=$(mktemp -d /tmp/pi05-assets.XXXXXXXX)
hf download lerobot/pi05_base \
  config.json model.safetensors policy_preprocessor.json policy_postprocessor.json \
  --revision 22c30e5b34f9e7ab738b1b34fc2fc5ecfe2d28f0 \
  --local-dir "$asset_staging/pi05_base"
hf download google/paligemma-3b-pt-224 \
  config.json tokenizer_config.json special_tokens_map.json added_tokens.json \
  tokenizer.json tokenizer.model \
  --revision 35e4f46485b4d07967e7e9935bc3786aad50687c \
  --local-dir "$asset_staging/paligemma-3b-pt-224-tokenizer"
echo "0eb11ca9587678c1d2ef8cf32807c29f8ce53a2bfdfc1aa4a4c96f16fca59b0f  $asset_staging/pi05_base/model.safetensors" \
  | sha256sum -c -
```

校验输出 `OK` 后，在宿主机为尚未准备的资产新建上表目标目录，将指定的 4 个权重文件和 6 个 tokenizer 文件分别独立复制进去。迁入后的基础权重使用同一 SHA-256 校验：

```bash
echo "0eb11ca9587678c1d2ef8cf32807c29f8ce53a2bfdfc1aa4a4c96f16fca59b0f  third_party/weights/pi05_base/model.safetensors" \
  | sha256sum -c -
```

已有 Hugging Face cache 也可作为离线来源。其 `snapshots/<revision>/` 下的文件通常是指向 `hub/blobs/` 的相对符号链接：容器直接使用缓存时，将整个 `hub/` 目录只读挂载；整理到上表目录时，使用 `cp --dereference --reflink=auto --no-clobber` 复制指定文件的内容，保留独立文件身份与原缓存。这样容器可从完整的本地路径读取资产。

训练与推理按本地路径读取离线资产，设置 `HF_HUB_OFFLINE=1`、`HF_DATASETS_OFFLINE=1`、`TRANSFORMERS_OFFLINE=1`；tokenizer 通过 `local_files_only=True` 加载。模型准备与运行参数见 [学习端说明](../learning/lerobot/README.md)。

## 4. 在学习容器中验证（可选）

使用 Docker 运行学习端时，`third_party/` 会只读挂载为 `/third_party/`。构建并进入容器后可确认源码与权重已就绪：

```bash
./env.sh build lerobot
./env.sh lerobot
```

容器内执行（第一条应打印 `/third_party/src/lerobot-act-v0.6.1/src/lerobot/__init__.py`）：

```bash
source "$PROJECT_SETUP"
python3 -c 'import lerobot; print(lerobot.__file__)'
test -r /third_party/weights/resnet18-f37072fd.pth
```

Pi05 环境可进一步核验 tokenizer 的六个文件及本地加载：

```bash
python3 - <<'PY'
import json
from pathlib import Path
from transformers import AutoTokenizer

root = Path("/third_party/weights/paligemma-3b-pt-224-tokenizer")
for name in ("config.json", "tokenizer_config.json", "special_tokens_map.json",
             "added_tokens.json", "tokenizer.json", "tokenizer.model"):
    path = root / name
    with path.open("rb") as stream:
        assert stream.read(1), f"empty file: {path}"
    if path.suffix == ".json":
        json.loads(path.read_text())
tokenizer = AutoTokenizer.from_pretrained(str(root), local_files_only=True, use_fast=True)
print(f"Offline tokenizer OK: {type(tokenizer).__name__}")
PY
```

无 Docker、直接在仓库目录内用 `uv` 运行学习端时，请按 [`learning/lerobot/README.md`](../learning/lerobot/README.md) 配置目录内环境。

## 其他外部资产位置

- **Marvin 机器人本体资产**：维护于 [`shared/robots/marvin/`](../shared/robots/marvin/README.md)，随 `shared/` 只读挂载至各容器 `/shared/robots/marvin/`。

目录导航：[上级目录](../README.md)
