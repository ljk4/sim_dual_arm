#!/usr/bin/env bash
# Run a policy episode or an operator-controlled interactive session.
set -euo pipefail

APP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-${SHARED_ROOT:-$APP_ROOT/../../shared}/common/tools/docker/setup.sh}"

ROOT="${PROJECT_ROOT:-$APP_ROOT}"
ROS_SDK="${ROS_SDK_ROOT:-/build/ros-dev}"
POLICY_SDK="${POLICY_SDK_ROOT:-/build/generated/policy-sdk}"

if [[ " $* " != *" -h "* && " $* " != *" --help "* ]]; then
  python3 "${SHARED_ROOT:-$ROOT/shared}/common/tools/scripts/dev_workspace.py" check \
    --project-root "$ROOT" \
    --build-root "$ROS_SDK" 1>/dev/null
  python3 "${SHARED_ROOT:-$ROOT/shared}/common/tools/scripts/policy_sdk.py" check \
    --project-root "$ROOT" \
    --sdk-root "$POLICY_SDK" >/dev/null
fi

run_mode=(--once)
for argument in "$@"; do
  if [[ "$argument" == "--loop" || "$argument" == "--once" ]]; then
    run_mode=()
    break
  elif [[ "$argument" == "--ros-args" ]]; then
    break
  fi
done

exec python3 -m dual_arm_runtime.runtime_node \
  --project-root "$ROOT" \
  "${run_mode[@]}" \
  "$@"
