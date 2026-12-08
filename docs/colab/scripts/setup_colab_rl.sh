#!/usr/bin/env bash
# Explicit dependency preparation for the ROS-free RL environment without Docker.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd -P)"
TORCH_INDEX_URL=""

usage() {
  cat <<'EOF'
Usage: setup_colab_rl.sh [OPTIONS]

Create learning/rl/.venv and install the fixed RL requirements and local
ROS-free packages. Write learning/rl/.venv/activate_project.sh for later runs.

Options:
  --repo-root <dir>        Repository root (default: detected from script path)
  --torch-index-url <url>  Explicit PyTorch wheel index (default: PyPI)
  -h, --help              Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --repo-root|--torch-index-url)
      [[ $# -ge 2 ]] || { echo "error: $1 requires a value" >&2; exit 2; }
      if [[ "$1" == "--repo-root" ]]; then
        REPO_ROOT="$2"
      else
        TORCH_INDEX_URL="$2"
      fi
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "error: unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

REPO_ROOT="$(cd "$REPO_ROOT" && pwd -P)"
REQUIREMENTS="$REPO_ROOT/learning/rl/docker/requirements.txt"
VENV_DIR="$REPO_ROOT/learning/rl/.venv"
VENV_PYTHON="$VENV_DIR/bin/python"
ENV_FILE="$VENV_DIR/activate_project.sh"
[[ -f "$REQUIREMENTS" ]] || { echo "error: missing $REQUIREMENTS" >&2; exit 1; }

python3 - <<'PY'
import sys
if sys.version_info < (3, 12):
    raise SystemExit("error: local project packages require Python >= 3.12")
PY

echo "RL dependency preparation | repository=$REPO_ROOT"
echo "requirements=$REQUIREMENTS | venv=$VENV_DIR | torch_index=${TORCH_INDEX_URL:-PyPI}"
if [[ ! -x "$VENV_PYTHON" ]]; then
  python3 -m venv "$VENV_DIR"
fi
export PIP_DISABLE_PIP_VERSION_CHECK=1

if [[ -n "$TORCH_INDEX_URL" ]]; then
  TORCH_REQUIREMENT="$(python3 - "$REQUIREMENTS" <<'PY'
from pathlib import Path
import sys
for line in Path(sys.argv[1]).read_text(encoding="utf-8").splitlines():
    if line.startswith("torch=="):
        print(line)
        break
else:
    raise SystemExit("requirements must pin torch with ==")
PY
)"
  "$VENV_PYTHON" -m pip install --quiet --index-url "$TORCH_INDEX_URL" "$TORCH_REQUIREMENT"
fi

"$VENV_PYTHON" -m pip install --quiet \
  --constraint "$REQUIREMENTS" --requirement "$REQUIREMENTS" \
  -e "$REPO_ROOT/shared/common/python/contracts" \
  -e "$REPO_ROOT/shared/common/python/dataset_io" \
  -e "$REPO_ROOT/shared/common/python/trajectory" \
  -e "$REPO_ROOT/shared/common/python/run_logging" \
  -e "$REPO_ROOT/shared/common/python/policy_serving" \
  -e "$REPO_ROOT/shared/common/python/teleop"

# printf %q preserves repository paths when this file is sourced later.
{
  printf 'source %q\n' "$VENV_DIR/bin/activate"
  printf 'export PROJECT_ROOT=%q\n' "$REPO_ROOT"
  printf 'export SHARED_ROOT=%q\n' "$REPO_ROOT/shared"
  printf 'export DATA_ROOT=%q\n' "$REPO_ROOT/output"
  printf 'export BUILD_ROOT=%q\n' "$REPO_ROOT/output/build"
  printf 'export PROJECT_USE_ROS=0\n'
  printf 'export MUJOCO_GL=egl\nexport PYOPENGL_PLATFORM=egl\n'
  printf 'export HF_HUB_OFFLINE=1\nexport HF_DATASETS_OFFLINE=1\nexport TRANSFORMERS_OFFLINE=1\n'
  printf 'export OMP_NUM_THREADS=1\nexport MKL_NUM_THREADS=1\n'
  printf 'export PYTHONDONTWRITEBYTECODE=1\nexport PYTHONUNBUFFERED=1\n'
  printf 'export PYTHONPATH=%q\n' \
    "$REPO_ROOT/learning/rl/src:$REPO_ROOT/simulation/mujoco/src:$REPO_ROOT/learning/lerobot/src:$REPO_ROOT/shared/common/python/contracts/src:$REPO_ROOT/shared/common/python/dataset_io/src:$REPO_ROOT/shared/common/python/trajectory/src:$REPO_ROOT/shared/common/python/run_logging/src:$REPO_ROOT/shared/common/python/policy_serving/src:$REPO_ROOT/shared/common/python/teleop/src:$REPO_ROOT/third_party/src/lerobot-act-v0.6.1/src:$REPO_ROOT/output/build/generated/policy-sdk"
} > "$ENV_FILE"

"$VENV_PYTHON" - <<'PY'
from importlib.metadata import version
for package in ("torch", "torchrl", "tensordict", "gymnasium", "mujoco", "mink"):
    print(f"{package}={version(package)}")
PY
echo "RL dependencies ready | source $ENV_FILE"
