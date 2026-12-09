"""动作维度、关节顺序与限位校验。"""

from __future__ import annotations

import math
from typing import Any


def validate_action(
    action: list[float],
    joint_names: list[str],
    limits: dict[str, Any] | None = None,
) -> tuple[bool, str]:
    """确保 action 与 profile 声明的关节顺序和维度一致。"""
    if len(action) != len(joint_names):
        return False, f"action 维度 {len(action)} 与关节数 {len(joint_names)} 不一致"
    for index, value in enumerate(action):
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            return False, f"第 {index} 维不是有限数值"
    if limits:
        minimum = limits.get("min")
        maximum = limits.get("max")
        if isinstance(minimum, list) and len(minimum) == len(action):
            for index, value in enumerate(action):
                if value < minimum[index]:
                    return False, f"第 {index} 维低于限位下限 {minimum[index]}"
        if isinstance(maximum, list) and len(maximum) == len(action):
            for index, value in enumerate(action):
                if value > maximum[index]:
                    return False, f"第 {index} 维超过限位上限 {maximum[index]}"
    return True, "ok"


def align_to_joint_order(values: list[float], names: list[str], target_order: list[str]) -> list[float]:
    """按 profile 的关节顺序重排状态或动作，缺失关节用 0 补齐。"""
    index = {name: position for position, name in enumerate(names)}
    return [values[index[name]] if name in index else 0.0 for name in target_order]
