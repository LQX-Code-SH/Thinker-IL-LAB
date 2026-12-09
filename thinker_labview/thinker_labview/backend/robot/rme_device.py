"""RmeRobotDevice：供 rollout 使用的 LeRobot Robot 风格设备。"""

from __future__ import annotations

from typing import Any, Awaitable, Callable

from thinker_labview.backend.robot.control_gate import ControlGate
from thinker_labview.backend.robot.lease import RobotLease
from thinker_labview.backend.schemas import RobotProfile
from thinker_labview.backend.robot.rme_client import rme_client

StatusFn = Callable[[str], Awaitable[dict[str, Any] | None]]


class RmeRobotDevice:
    """所有真机 I/O 经 ControlGate，且必须持有部署或推理租约。"""

    def __init__(
        self,
        robot_id: str,
        owner: str,
        lease: RobotLease,
        gate: ControlGate,
        profile: RobotProfile,
        status_fn: StatusFn | None = None,
    ) -> None:
        self._robot_id = robot_id
        self._owner = owner
        self._lease = lease
        self._gate = gate
        self._profile = profile
        self._status_fn = status_fn or rme_client.status

    async def connect(self, state: str = "deploying") -> bool:
        return await self._lease.acquire(self._robot_id, self._owner, state)

    async def get_observation(self) -> dict[str, Any]:
        frame = await self._status_fn(self._robot_id)
        if frame is None:
            return {}
        return {
            "observation.state": frame.get("joint_positions", []),
            "observation.images": frame.get("images", {}),
        }

    async def send_action(self, action: list[float]) -> tuple[bool, str]:
        message = {
            "type": "joint_targets",
            "targets": action,
        }
        result = await self._gate.process(
            robot_id=self._robot_id,
            message=message,
            owner=self._owner,
            joint_names=self._profile.joint_names,
            limits=self._profile.safety_limits,
        )
        return result.allowed, result.reason

    async def disconnect(self) -> bool:
        return await self._lease.release(self._robot_id, self._owner)
