#!/usr/bin/env bash
set -euo pipefail

ROBOT_ID="${ROBOT_ID:-tienkung_dex}"
POLICY_PATH="${POLICY_PATH:-}"
DURATION="${DURATION:-10}"
FPS="${FPS:-30}"
JOINT_CONFIG="${JOINT_CONFIG:-tienkung_dex_brainco_13}"
HAND_VARIANT="${HAND_VARIANT:-brainco}"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --robot) ROBOT_ID="$2"; shift 2 ;;
    --profile) JOINT_CONFIG="$2"; shift 2 ;;
    --policy) POLICY_PATH="$2"; shift 2 ;;
    --duration) DURATION="$2"; shift 2 ;;
    --fps) FPS="$2"; shift 2 ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

export ROBOT_ID POLICY_PATH

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bash "${SCRIPT_DIR}/rme_preflight.sh"

echo "启动 RME rollout: robot=${ROBOT_ID}, joint_config=${JOINT_CONFIG}, hand=${HAND_VARIANT}, policy=${POLICY_PATH}"

cd /ubt_IL/lerobot
exec /lerobot/.venv/bin/lerobot-rollout \
  --robot.type="${ROBOT_ID}" \
  --robot.joint_config="${JOINT_CONFIG}" \
  --robot.hand_variant="${HAND_VARIANT}" \
  --policy.path="${POLICY_PATH}" \
  --duration_sec="${DURATION}" \
  --fps="${FPS}" \
  "${EXTRA_ARGS[@]}"
