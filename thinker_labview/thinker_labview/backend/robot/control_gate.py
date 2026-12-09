"""ControlGate：RME 控制消息的同源安全网关。

真实 RME 消息是顶层扁平 JSON，不带 version/owner/payload；owner 由本网关
从请求上下文注入，version 与 requestId 仅在出现时校验。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any
from urllib.parse import urlparse

from thinker_labview.backend.robot.lease import RobotLease
from thinker_labview.backend.robot.safety import validate_action
from thinker_labview.backend.services.action_capture import ActionCapture

CONTROL_TYPES = {
    "set_mode",
    "enable",
    "disable",
    "joint_targets",
    "play_trajectory",
    "stop",
    "hand_targets",
    "hand_clear_error",
    "set_home",
    "set_developer_mode",
    "set_leg_control",
    "camera_list",
    "camera_subscribe",
    "camera_unsubscribe",
    "camera_service",
}
PASS_TYPES = {
    "hello",
    "welcome",
    "status",
    "ack",
    "trajectory_done",
    "robot_event",
    "error",
    "cameras",
    "camera_frame",
}
ESTOP_TYPES = {"estop"}
MESSAGE_VERSION = 1


@dataclass
class GateResult:
    allowed: bool
    reason: str
    action: list[float] | None = None
    action_source: str = "none"


def origin_allowed(origin: str | None, host: str) -> bool:
    """只允许同源消息；缺失 Origin 的非浏览器调用在同源网关内继续校验。"""
    if origin is None or origin == "null":
        return True
    parsed = urlparse(origin)
    return parsed.hostname == host or parsed.netloc == ""


class ControlGate:
    """estop 始终放行；其余控制类消息必须持有当前租约。"""

    def __init__(self, lease: RobotLease, capture: ActionCapture | None = None) -> None:
        self._lease = lease
        self._capture = capture or ActionCapture()

    async def process(
        self,
        robot_id: str,
        message: dict[str, Any],
        joint_names: list[str],
        limits: dict[str, Any] | None = None,
        host: str = "",
        origin: str | None = None,
        owner: str = "",
    ) -> GateResult:
        if not isinstance(message, dict):
            return GateResult(False, "消息格式无效")
        version = message.get("version")
        if version is not None and version != MESSAGE_VERSION:
            return GateResult(False, f"不支持的消息版本: {version}")
        request_id = message.get("requestId")
        if request_id is not None and (not isinstance(request_id, str) or not request_id):
            return GateResult(False, "requestId 格式无效")
        if not origin_allowed(origin, host):
            return GateResult(False, f"跨站消息被拒绝: {origin}")

        message_type = message.get("type")
        if message_type in ESTOP_TYPES:
            return GateResult(True, "estop 始终放行")
        if message_type in PASS_TYPES:
            return GateResult(True, "非控制消息直接放行")
        if message_type not in CONTROL_TYPES:
            return GateResult(False, f"未知控制类型被拒绝: {message_type}")

        if not isinstance(owner, str) or not owner or not await self._lease.can_control(robot_id, owner):
            return GateResult(False, "无有效机器人租约，控制消息被过滤")

        action, source = self._capture.capture(message, joint_names)
        if action is not None:
            valid, reason = validate_action(action, joint_names, limits)
            if not valid:
                return GateResult(False, f"action 校验失败: {reason}")

        return GateResult(True, "已放行", action=action, action_source=source)
