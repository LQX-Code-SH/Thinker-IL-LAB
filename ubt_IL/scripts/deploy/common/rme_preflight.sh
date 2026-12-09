#!/usr/bin/env bash
set -euo pipefail

ROBOT_ID="${ROBOT_ID:-tienkung_dex}"
POLICY_PATH="${POLICY_PATH:-}"
LABVIEW_API="${LABVIEW_API:-http://127.0.0.1:8000/api/v1}"
RME_STATION_URL="${RME_STATION_URL:-http://127.0.0.1:8090}"
PROFILE_DIR="${LABVIEW_PROFILE_DIR:-/ubt_IL/config/profiles}"
PROFILE_PATH="${PROFILE_DIR}/${ROBOT_ID}.json"

fail() {
  echo "preflight 失败: $*" >&2
  exit 1
}

echo "检查 LabView ControlGate 与租约状态 (${ROBOT_ID})"
LEASE=$(curl -fsS "${LABVIEW_API}/rme/lease?robot_id=${ROBOT_ID}") || fail "LabView API 不可达"
echo "${LEASE}" | grep -q '"gate_allowed": *true' || fail "当前没有可操作租约"

echo "检查急停状态"
STATUS=$(curl -fsS "${LABVIEW_API}/rme/status?robot_id=${ROBOT_ID}") || fail "RME 状态接口不可达"
echo "${STATUS}" | grep -q '"estopped": *false' || fail "急停生效，禁止部署"

echo "检查 RME station"
curl -fsS "${RME_STATION_URL}/api/devices" >/dev/null || fail "RME station 不可达"

echo "检查机型 profile"
if [[ ! -f "${PROFILE_PATH}" ]]; then
  echo "profile 未找到: ${PROFILE_PATH}，使用内置默认映射"
else
  echo "profile 已找到: ${PROFILE_PATH}"
fi

if [[ -n "${POLICY_PATH}" && ! -d "${POLICY_PATH}" && ! -f "${POLICY_PATH}" ]]; then
  fail "policy_ref 不存在: ${POLICY_PATH}"
fi

echo "preflight 通过，允许启动 RME 部署"
