#!/usr/bin/env bash
# Start the TianJi ROS Robot API after explicit operator motion enablement.
set -euo pipefail
APP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-${SHARED_ROOT:-$APP_ROOT/../../shared}/common/tools/docker/setup.sh}"
if [[ " $* " != *" --help "* && " $* " != *" -h "* ]]; then
  python3 "${SHARED_ROOT:-/shared}/common/tools/scripts/dev_workspace.py" check \
    --project-root / --build-root "${ROS_SDK_ROOT:-/opt/ros-dev}" >/dev/null
fi
exec python3 -m robot_backend_hardware.tianji.backend "$@"
