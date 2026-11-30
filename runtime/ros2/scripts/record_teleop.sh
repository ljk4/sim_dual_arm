#!/usr/bin/env bash
# Gamepad collection over the common Robot API, inside the runtime container.
set -euo pipefail
APP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-${SHARED_ROOT:-$APP_ROOT/../../shared}/common/tools/docker/setup.sh}"
if [[ " $* " != *" --help "* && " $* " != *" -h "* ]]; then
  python3 "${SHARED_ROOT:-/shared}/common/tools/scripts/dev_workspace.py" check \
    --project-root / --build-root "${ROS_SDK_ROOT:-/build/ros-dev}" >/dev/null
fi
exec python3 -m dual_arm_runtime.teleop.record --project-root "${PROJECT_ROOT:-$APP_ROOT}" "$@"
