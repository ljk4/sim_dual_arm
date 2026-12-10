#!/usr/bin/env bash
# Import an external LeRobot v3.0 dataset into a named lossless dataset slot.
set -euo pipefail

APP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-${SHARED_ROOT:-$APP_ROOT/../../shared}/common/tools/docker/setup.sh}"

ROOT="${PROJECT_ROOT:-$APP_ROOT}"

exec python3 -m dual_arm_learning.dataset.external_lerobot --project-root "$ROOT" --progress "$@"
