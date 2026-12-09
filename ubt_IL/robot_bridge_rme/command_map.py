"""LeRobot action → RME 控制命令映射（真实扁平协议）。"""

from __future__ import annotations

from typing import Any
from uuid import uuid4


def action_to_rme(action: list[float], joint_names: list[str]) -> dict[str, Any]:
    """把 LeRobot action 映射为 RME `joint_targets`，目标为顶层 targets 字典。"""
    if len(action) != len(joint_names):
        raise ValueError(f"action 维度 {len(action)} 与关节数 {len(joint_names)} 不一致")
    return {
        "type": "joint_targets",
        "targets": {name: float(value) for name, value in zip(joint_names, action)},
        "requestId": uuid4().hex,
    }


def estop_to_rme() -> dict[str, Any]:
    return {"type": "estop", "requestId": uuid4().hex}
