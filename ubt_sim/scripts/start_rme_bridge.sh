#!/bin/bash
set -euo pipefail

# 容器内只启动 RME 协议桥接（dry-run），不启动 Isaac Sim GUI。
# 用于容器化协议联调；完整仿真请在有 GPU/显示的环境执行 start_sim.sh。
exec /usr/bin/python3 /ubt_sim/teleoperation/bridges/rme/rme_sim_bridge.py \
    --config /ubt_sim/teleoperation/bridges/tienkung_dex/bridge_config.yaml \
    --joint-map /ubt_sim/teleoperation/bridges/rme/joint_map_tienkung_dex.yaml \
    --dry-run \
    --labview-api "${LABVIEW_API_URL:-http://127.0.0.1/api/v1}" \
    --beacon-target-port "${RME_SIM_BEACON_TARGET:-45679}" \
    --host "${RME_SIM_HOST:-127.0.0.1}"
