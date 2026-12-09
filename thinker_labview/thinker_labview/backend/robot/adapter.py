"""RobotAdapter：统一状态、租约、录制、部署与停止接口。"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any

from thinker_labview.backend.schemas import RobotProfile, RobotStatus


class RobotAdapter(ABC):
    @property
    @abstractmethod
    def profile(self) -> RobotProfile:
        """返回机型 profile。"""

    @abstractmethod
    async def status(self) -> RobotStatus:
        """读取真机状态，不做状态写入。"""

    @abstractmethod
    async def acquire(self, owner: str, state: str) -> bool:
        """申请控制租约。"""

    @abstractmethod
    async def release(self, owner: str) -> bool:
        """释放控制租约。"""

    @abstractmethod
    async def send_action(self, owner: str, action: list[float]) -> tuple[bool, str]:
        """经 ControlGate 下发动作。"""

    @abstractmethod
    async def stop(self) -> None:
        """停止当前任务并释放资源。"""
