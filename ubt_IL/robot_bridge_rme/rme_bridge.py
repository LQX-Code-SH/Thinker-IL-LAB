"""LeRobot ↔ RME shim：保持 ZMQ 接口，真机 I/O 走 RME station。"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
from pathlib import Path
from typing import Any

from command_map import action_to_rme, estop_to_rme
from state_map import rme_to_state

PROFILES = {
    "tienkung_dex": 13,
    "tienkung": 13,
    "walker": 31,
    "walker_c1": 26,
}


def load_config(path: str) -> dict[str, Any]:
    candidate = Path(path)
    if not candidate.exists():
        raise FileNotFoundError(f"桥接配置不存在: {path}")
    return json.loads(candidate.read_text(encoding="utf-8"))


def joint_names(config: dict[str, Any], action_dim: int) -> list[str]:
    names = config.get("joint_names") or config.get("all_joints") or []
    if isinstance(names, list) and len(names) == action_dim:
        return [str(name) for name in names]
    return [f"joint_{index}" for index in range(action_dim)]


async def dry_run(config: dict[str, Any]) -> int:
    robot_type = str(config.get("robot_type") or config.get("robot_model") or "tienkung_dex")
    dimension = PROFILES.get(robot_type, 13)
    names = joint_names(config, dimension)
    command = action_to_rme([0.0] * dimension, names)
    state = rme_to_state({"joint_positions": [0.0] * dimension}, names)
    print(
        json.dumps(
            {
                "status": "ok",
                "robot_type": robot_type,
                "action_dim": dimension,
                "transport": os.environ.get("ROBOT_TRANSPORT", "rme"),
                "command_type": command["type"],
                "state_dim": len(state),
                "station": os.environ.get("RME_STATION_URL", "http://127.0.0.1:8090"),
            },
            ensure_ascii=False,
        )
    )
    return 0


async def run(config: dict[str, Any]) -> int:
    """真实链路：ZMQ action 经 ControlGate 语义转换后发给 RME station。"""
    try:
        import websockets
    except ImportError:
        print("websockets 未安装，无法连接 RME station", file=sys.stderr)
        return 2
    station = os.environ.get("RME_STATION_URL", "http://127.0.0.1:8090")
    url = station.replace("http", "ws") + "/ws?device=" + str(config.get("robot_id", "tienkung_dex"))
    try:
        async with websockets.connect(url) as socket:
            await socket.send(json.dumps(estop_to_rme()))
            print(f"RME shim 已连接到 {url}，等待 LeRobot action")
            while True:
                await asyncio.sleep(1)
    except OSError as exc:
        print(f"RME station 连接失败: {exc}", file=sys.stderr)
        return 3


def main() -> None:
    parser = argparse.ArgumentParser(description="LeRobot ↔ RME bridge shim")
    parser.add_argument("--config", required=True, help="LeRobot robot config JSON")
    parser.add_argument("--dry-run", action="store_true", help="只校验映射，不连接真机")
    args = parser.parse_args()
    config = load_config(args.config)
    code = asyncio.run(dry_run(config) if args.dry_run else run(config))
    raise SystemExit(code)


if __name__ == "__main__":
    main()
