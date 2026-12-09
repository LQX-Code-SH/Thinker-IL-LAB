#!/usr/bin/env bash
set -euo pipefail

ROBOT_ID="${ROBOT_ID:-tienkung_dex}"
POLICY_PATH="${POLICY_PATH:-}"
SERVER_CMD_PORT="${SERVER_CMD_PORT:-5570}"
SERVER_STATUS_PORT="${SERVER_STATUS_PORT:-5571}"
INFERENCE_TYPE="${INFERENCE_TYPE:-rme}"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --robot) ROBOT_ID="$2"; shift 2 ;;
    --policy) POLICY_PATH="$2"; shift 2 ;;
    --fps) FPS="$2"; shift 2 ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

export ROBOT_ID POLICY_PATH

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bash "${SCRIPT_DIR}/rme_preflight.sh"

echo "启动 RME 常驻推理: robot=${ROBOT_ID}, policy=${POLICY_PATH}, cmd=${SERVER_CMD_PORT}, status=${SERVER_STATUS_PORT}"

cd /ubt_IL/lerobot
exec /lerobot/.venv/bin/python -m lerobot.scripts.inference_server \
  --robot.type="${ROBOT_ID}" \
  --policy.path="${POLICY_PATH}" \
  --inference_type="${INFERENCE_TYPE}" \
  --server_cmd_port="${SERVER_CMD_PORT}" \
  --server_status_port="${SERVER_STATUS_PORT}" \
  "${EXTRA_ARGS[@]}"
