"""录制事件语义：stop、exit_early、rerecord。"""

from __future__ import annotations

from enum import Enum


class RecordEvent(str, Enum):
    STOP = "stop_recording"
    EXIT_EARLY = "exit_early"
    RERECORD = "rerecord_episode"


class RecordEventBus:
    """录制循环消费的事件队列，语义与 LeRobot 录制流程一致。"""

    def __init__(self) -> None:
        self._events: list[RecordEvent] = []

    def emit(self, event: RecordEvent) -> None:
        self._events.append(event)

    def drain(self) -> list[RecordEvent]:
        events = list(self._events)
        self._events.clear()
        return events

    @property
    def pending(self) -> bool:
        return bool(self._events)
