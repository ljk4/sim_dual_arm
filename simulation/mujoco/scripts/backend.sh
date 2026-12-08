#!/usr/bin/env bash
# Unified MuJoCo Robot API backend launcher (teacher, policy, teleop, or direct --config).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${PROJECT_SETUP:-$ROOT/../../shared/common/tools/docker/setup.sh}"

DATA_ROOT="${DATA_ROOT:-/data}"
ROS_SDK="${ROS_SDK_ROOT:-/opt/ros-dev}"

usage() {
  cat <<'EOF'
usage: scripts/backend.sh [options]

Start the MuJoCo Robot API backend inside the mujoco container.

options:
  --robot <id>          robot id (omitting --task loads robot-level empty-table teleop scene)
  --backend <id>        backend id (default: mujoco when --task is omitted)
  --task <id>           optional task id under shared/scenarios/<robot>/<backend>/<task>/
  --role <role>         teacher | policy | teleop (default: teleop without --task, teacher with --task)
  --seed <int>          initial simulation seed (default: random)
  --run-id <id>         backend run id prefix
  --output-dir <path>   override backend log output directory
  --shared-root <path>  override shared scenarios root
  --variant <name|path> scenario recipe variant (requires the full robot/backend/task trio)
  --namespace <ns>      override robot.namespace
  --sync-state-from <ns> align initial pose from <ns>/state and expose <namespace>/sync_to_source
  --sync-timeout <sec>  seconds to wait for initial --sync-state-from state (default: 30)
  --no-visualization    disable MuJoCo state visualization topic
  --config <path>       direct backend YAML recipe (mutually exclusive with --robot/--backend/--task)
  -h, --help            show this help message
EOF
}

robot=""
backend=""
task=""
role=""
seed=""
run_id=""
output_dir=""
shared_root=""
variant=""
variant_given=false
namespace=""
sync_state_from=""
sync_timeout=""
no_visualization=false
direct_config=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --robot) robot="${2:?missing value for --robot}"; shift 2 ;;
    --robot=*) robot="${1#*=}"; shift ;;
    --backend) backend="${2:?missing value for --backend}"; shift 2 ;;
    --backend=*) backend="${1#*=}"; shift ;;
    --task) task="${2:?missing value for --task}"; shift 2 ;;
    --task=*) task="${1#*=}"; shift ;;
    --role) role="${2:?missing value for --role}"; shift 2 ;;
    --role=*) role="${1#*=}"; shift ;;
    --seed) seed="${2:?missing value for --seed}"; shift 2 ;;
    --seed=*) seed="${1#*=}"; shift ;;
    --run-id) run_id="${2:?missing value for --run-id}"; shift 2 ;;
    --run-id=*) run_id="${1#*=}"; shift ;;
    --output-dir) output_dir="${2:?missing value for --output-dir}"; shift 2 ;;
    --output-dir=*) output_dir="${1#*=}"; shift ;;
    --shared-root) shared_root="${2:?missing value for --shared-root}"; shift 2 ;;
    --shared-root=*) shared_root="${1#*=}"; shift ;;
    --variant) variant="${2:?missing value for --variant}"; variant_given=true; shift 2 ;;
    --variant=*) variant="${1#*=}"; variant_given=true; shift ;;
    --namespace) namespace="${2:?missing value for --namespace}"; shift 2 ;;
    --namespace=*) namespace="${1#*=}"; shift ;;
    --sync-state-from) sync_state_from="${2:?missing value for --sync-state-from}"; shift 2 ;;
    --sync-state-from=*) sync_state_from="${1#*=}"; shift ;;
    --sync-timeout) sync_timeout="${2:?missing value for --sync-timeout}"; shift 2 ;;
    --sync-timeout=*) sync_timeout="${1#*=}"; shift ;;
    --no-visualization) no_visualization=true; shift ;;
    --config) direct_config="${2:?missing value for --config}"; shift 2 ;;
    --config=*) direct_config="${1#*=}"; shift ;;
    -h|--help|help)
      usage
      exit 0
      ;;
    *)
      printf 'scripts/backend.sh: unknown argument %q\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ "$variant_given" == "true" && (
  -n "$direct_config" || -z "$robot" || -z "$backend" || -z "$task" || -z "$variant"
) ]]; then
  printf 'scripts/backend.sh: --variant requires a value and --robot/--backend/--task with no --config\n' >&2
  exit 2
fi

python3 "${SHARED_ROOT:-/shared}/common/tools/scripts/dev_workspace.py" check \
  --project-root / \
  --build-root "$ROS_SDK" >/dev/null

if [[ -n "$direct_config" ]]; then
  if [[ -n "$robot" || -n "$backend" || -n "$task" ]]; then
    printf 'scripts/backend.sh: --config cannot be combined with --robot/--backend/--task\n' >&2
    exit 2
  fi
  if [[ -n "$role" || -n "$shared_root" ]]; then
    printf 'scripts/backend.sh: --role and --shared-root require --robot\n' >&2
    exit 2
  fi
  target_dir="${output_dir:-$DATA_ROOT/_direct/logs/backend}"
  cmd=(python3 -m robot_backend_sim.common.ros.node --config "$direct_config" --output-dir "$target_dir")
  [[ -n "$seed" ]] && cmd+=(--seed "$seed")
  [[ -n "$run_id" ]] && cmd+=(--run-id "$run_id")
  [[ -n "$namespace" ]] && cmd+=(--namespace "$namespace")
  [[ -n "$sync_state_from" ]] && cmd+=(--sync-state-from "$sync_state_from")
  [[ -n "$sync_timeout" ]] && cmd+=(--sync-timeout "$sync_timeout")
  [[ "$no_visualization" == "true" ]] && cmd+=(--no-visualization)
  exec "${cmd[@]}"
fi

if [[ -z "$robot" ]]; then
  printf 'scripts/backend.sh: --robot is required (unless using --config)\n' >&2
  exit 2
fi

if [[ -n "$task" ]]; then
  if [[ -z "$backend" ]]; then
    printf 'scripts/backend.sh: --task requires --backend\n' >&2
    exit 2
  fi
  role="${role:-teacher}"
  output_dir="${output_dir:-$DATA_ROOT/$robot/$backend/$task/logs/backend}"
else
  backend="${backend:-mujoco}"
  role="${role:-teleop}"
  output_dir="${output_dir:-$DATA_ROOT/_direct/logs/backend}"
fi

ts="$(date +%Y%m%d_%H%M%S)"
base="${run_id:-${role}-backend}"
if [[ ! "$base" =~ (_[0-9]{8}_[0-9]{6}|-[0-9]{8}T[0-9]{6}Z)$ ]]; then
  run_id="${base}_${ts}"
else
  run_id="$base"
fi
if [[ -e "$output_dir/$run_id" ]]; then
  suffix=2
  while [[ -e "$output_dir/${run_id}_${suffix}" ]]; do
    suffix=$((suffix + 1))
  done
  run_id="${run_id}_${suffix}"
fi

cmd=(
  python3 -m robot_backend_sim.common.ros.node
  --robot "$robot"
  --backend "$backend"
  --role "$role"
  --run-id "$run_id"
  --output-dir "$output_dir"
)
[[ -n "$task" ]] && cmd+=(--task "$task")
[[ -n "$seed" ]] && cmd+=(--seed "$seed")
[[ -n "$shared_root" ]] && cmd+=(--shared-root "$shared_root")
[[ "$variant_given" == "true" ]] && cmd+=(--variant "$variant")
[[ -n "$namespace" ]] && cmd+=(--namespace "$namespace")
[[ -n "$sync_state_from" ]] && cmd+=(--sync-state-from "$sync_state_from")
[[ -n "$sync_timeout" ]] && cmd+=(--sync-timeout "$sync_timeout")
[[ "$no_visualization" == "true" ]] && cmd+=(--no-visualization)

exec "${cmd[@]}"
