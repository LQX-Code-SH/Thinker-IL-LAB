"""RME status → LeRobot observation.state 映射（真实 jointStates 字段）。"""

from __future__ import annotations

from typing import Any


def rme_to_state(frame: dict[str, Any], joint_names: list[str]) -> list[float]:
    """按 jointStates 中的关节名重排到 LeRobot 关节顺序。"""
    if not isinstance(frame, dict):
        return []
    states = frame.get("jointStates")
    if isinstance(states, dict):
        return [float(states.get(name, {}).get("position", 0.0)) for name in joint_names]
    legacy = frame.get("joint_positions")
    if isinstance(legacy, list) and len(legacy) == len(joint_names):
        return [float(value) for value in legacy]
    return []
