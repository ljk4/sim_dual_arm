#!/usr/bin/env bash
# Host-only Docker orchestration; business policy evaluation stays inside runtime.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${PROJECT_CONTAINER:-0}" == "1" ]]; then
  printf '并行评估入口需要在宿主机执行，用于管理独立 simulation 容器。\n' >&2
  exit 2
fi
export PYTHONPATH="$ROOT_DIR/shared/common/tools:$ROOT_DIR/shared/common/python/contracts/src${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m host.eval_parallel "$@"
