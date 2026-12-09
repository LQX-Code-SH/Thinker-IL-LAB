"""从 RME GUI 控制消息中捕获 action，失败时提供 state_delta 降级。

真实 RME 消息是扁平 JSON：`joint_targets` 的键是顶层 `targets`，
`play_trajectory` 的首帧在顶层 `frames[0].targets`。保留旧 payload 格式兼容。
"""

from __future__ import annotations

from typing import Any


class ActionCapture:
    """捕获 joint_targets、手型目标和轨迹首帧，并记录捕获来源。"""

    def __init__(self) -> None:
        self._previous_state: list[float] = []

    @staticmethod
    def _targets_to_vector(targets: Any, joint_names: list[str]) -> list[float] | None:
        if isinstance(targets, dict):
            return [float(targets[name]) for name in joint_names if name in targets]
        if isinstance(targets, list) and len(targets) == len(joint_names):
            return [float(value) for value in targets]
        return None

    def capture(
        self,
        message: dict[str, Any],
        joint_names: list[str],
    ) -> tuple[list[float] | None, str]:
        if not isinstance(message, dict):
            return None, "state_delta"
        payload = message.get("payload") if isinstance(message.get("payload"), dict) else {}
        targets = message.get("targets") or payload.get("targets") or payload.get("joint_targets")
        vector = self._targets_to_vector(targets, joint_names)
        if vector is not None and len(vector) < len(joint_names):
            hand = message.get("hand_targets") or payload.get("hand_targets")
            hand_vector = self._targets_to_vector(hand, joint_names[len(vector):])
            if hand_vector:
                vector = [*vector, *hand_vector]
        if vector is not None and len(vector) == len(joint_names):
            return vector, "capture"

        frames = message.get("frames") or payload.get("trajectory")
        if isinstance(frames, list) and frames:
            first = frames[0]
            if isinstance(first, dict):
                frame_targets = first.get("targets") or first.get("joint_targets")
                vector = self._targets_to_vector(frame_targets, joint_names)
                if vector is not None and len(vector) == len(joint_names):
                    return vector, "capture"

        return None, "state_delta"

    def state_delta(self, current: list[float]) -> list[float]:
        """以相邻状态帧差值降级为 action，首帧返回全零。"""
        if not self._previous_state or len(self._previous_state) != len(current):
            self._previous_state = list(current)
            return [0.0] * len(current)
        delta = [now - before for now, before in zip(current, self._previous_state)]
        self._previous_state = list(current)
        return delta

    def reset(self) -> None:
        self._previous_state = []
