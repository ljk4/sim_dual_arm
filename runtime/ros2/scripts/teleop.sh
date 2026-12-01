#!/usr/bin/env bash
# Non-recording gamepad teleoperation (single backend or Real2Sim Lockstep) inside the runtime container.
set -euo pipefail

APP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-${SHARED_ROOT:-$APP_ROOT/../../shared}/common/tools/docker/setup.sh}"

ROOT="${PROJECT_ROOT:-$APP_ROOT}"
ROS_SDK="${ROS_SDK_ROOT:-/build/ros-dev}"

if [[ " $* " != *" -h "* && " $* " != *" --help "* ]]; then
  python3 "${SHARED_ROOT:-$ROOT/shared}/common/tools/scripts/dev_workspace.py" check \
    --project-root "$ROOT" \
    --build-root "$ROS_SDK" >/dev/null
fi

exec python3 -m dual_arm_runtime.teleop.control_node --project-root "$ROOT" "$@"
