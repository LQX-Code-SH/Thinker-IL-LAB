"""WebSocket 广播：关节数据 latest-wins，任务事件有界队列。"""

from __future__ import annotations

import asyncio
from collections import deque
from typing import Any

from fastapi import WebSocket, WebSocketDisconnect


class ConnectionManager:
    """按 topic 管理订阅者，状态类消息只保留最新一帧。"""

    def __init__(self, queue_size: int = 256) -> None:
        self._subscribers: dict[str, set[WebSocket]] = {}
        self._latest: dict[str, dict[str, Any]] = {}
        self._queues: dict[str, deque[dict[str, Any]]] = {}
        self._queue_size = queue_size
        self._lock = asyncio.Lock()

    async def connect(self, websocket: WebSocket, topic: str) -> None:
        await websocket.accept()
        async with self._lock:
            self._subscribers.setdefault(topic, set()).add(websocket)
            latest = self._latest.get(topic)
            queued = list(self._queues.get(topic, ()))
        if latest is not None:
            await self._safe_send(websocket, latest)
        for event in queued:
            await self._safe_send(websocket, event)

    async def disconnect(self, websocket: WebSocket, topic: str) -> None:
        async with self._lock:
            subscribers = self._subscribers.get(topic)
            if subscribers is not None:
                subscribers.discard(websocket)
                if not subscribers:
                    self._subscribers.pop(topic, None)

    async def publish_state(self, topic: str, payload: dict[str, Any]) -> None:
        """状态通道只保留最新值，避免历史关节帧堆积。"""
        async with self._lock:
            self._latest[topic] = payload
            targets = list(self._subscribers.get(topic, ()))
            for websocket in targets:
                await self._safe_send(websocket, payload)

    async def publish_event(self, topic: str, payload: dict[str, Any]) -> None:
        """任务事件用有界队列，断线重连后可补偿最近的日志。"""
        async with self._lock:
            queue = self._queues.setdefault(topic, deque(maxlen=self._queue_size))
            queue.append(payload)
            targets = list(self._subscribers.get(topic, ()))
            for websocket in targets:
                await self._safe_send(websocket, payload)

    async def _safe_send(self, websocket: WebSocket, payload: dict[str, Any]) -> None:
        try:
            await websocket.send_json(payload)
        except (RuntimeError, WebSocketDisconnect) as exc:
            print(f"[event_bus] 发送失败，忽略该订阅者: {exc}")
