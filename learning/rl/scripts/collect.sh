#!/usr/bin/env bash
# Collect and export a bounded RL pilot in the independent learning environment.
set -euo pipefail
APP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-${SHARED_ROOT:-$APP_ROOT/../../shared}/common/tools/docker/setup.sh}"
exec python3 -m dual_arm_rl.collector "$@"
