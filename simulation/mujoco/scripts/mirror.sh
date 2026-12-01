#!/usr/bin/env bash
# Real2Sim kinematic & visual MuJoCo shadow mirror inside the mujoco container.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-$ROOT/../../shared/common/tools/docker/setup.sh}"

ROS_SDK="${ROS_SDK_ROOT:-/opt/ros-dev}"

if [[ " $* " != *" -h "* && " $* " != *" --help "* ]]; then
  python3 "${SHARED_ROOT:-/shared}/common/tools/scripts/dev_workspace.py" check \
    --project-root / \
    --build-root "$ROS_SDK" >/dev/null
fi

exec python3 -m robot_backend_sim.common.ros.mirror_node "$@"
