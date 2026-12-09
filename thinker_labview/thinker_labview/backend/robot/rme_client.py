"""RME 只读客户端：station devices、status、camera 与 UDP beacon。

协议按 RobotMotion-Editor 实际实现解析：station `/api/devices` 返回
`{ok, devices}`；`/ws?device=&channel=status|camera` 转发后端通道；
status 关节在 `jointStates`，camera 帧在 `camera_frame.data`（base64 JPEG）。
"""

from __future__ import annotations

import asyncio
import base64
import json
import time
from typing import Any

import httpx

from thinker_labview.backend.config import settings


class RmeClient:
    """只读取 RME 状态，不下发任何控制命令。"""

    def __init__(self) -> None:
        self._timeout = settings.rme_request_timeout

    def _ws_url(self, device_id: str, channel: str = "control") -> str:
        base = settings.rme_station_url.replace("http", "ws")
        return f"{base}{settings.rme_station_ws_path}?device={device_id}&channel={channel}"

    async def devices(self) -> list[dict[str, Any]]:
        async with httpx.AsyncClient(timeout=self._timeout) as client:
            try:
                response = await client.get(f"{settings.rme_station_url}/api/devices")
                response.raise_for_status()
                data = response.json()
            except (httpx.HTTPError, ValueError) as exc:
                print(f"[rme_client] devices 读取失败: {exc}")
                return []
        if isinstance(data, dict) and isinstance(data.get("devices"), list):
            return data["devices"]
        if isinstance(data, list):
            return data
        return []

    async def _ws_frame(self, url: str, want_type: str | None = None) -> Any:
        try:
            import websockets
        except ImportError:
            print("[rme_client] websockets 未安装，无法读取 RME 通道")
            return None
        try:
            async with websockets.connect(url, open_timeout=self._timeout) as socket:
                deadline = time.monotonic() + self._timeout
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        return None
                    raw = await asyncio.wait_for(socket.recv(), timeout=remaining)
                    if want_type is None:
                        return raw
                    try:
                        parsed = json.loads(raw)
                    except (TypeError, ValueError):
                        continue
                    if isinstance(parsed, dict) and parsed.get("type") == want_type:
                        return raw
        except (OSError, asyncio.TimeoutError, Exception) as exc:
            print(f"[rme_client] WebSocket 读取失败 {url}: {exc}")
            return None

    async def status(self, device_id: str) -> dict[str, Any] | None:
        frame = await self._ws_frame(self._ws_url(device_id, "status"), "status")
        if frame is None:
            return None
        try:
            parsed = json.loads(frame)
        except (TypeError, ValueError) as exc:
            print(f"[rme_client] status 帧解析失败: {exc}")
            return None
        if not isinstance(parsed, dict):
            return None
        states = parsed.get("jointStates")
        if isinstance(states, dict):
            parsed["joint_positions"] = [
                float(value.get("position", 0.0))
                for value in states.values()
                if isinstance(value, dict)
            ]
        return parsed

    async def camera_frame(self, device_id: str) -> bytes | None:
        frame = await self._ws_frame(self._ws_url(device_id, "camera"), "camera_frame")
        if frame is None:
            return None
        try:
            parsed = json.loads(frame)
        except (TypeError, ValueError):
            return None
        if not isinstance(parsed, dict) or parsed.get("type") != "camera_frame":
            return None
        data = parsed.get("data")
        if isinstance(data, str):
            return base64.b64decode(data)
        return None

    async def beacons(self, duration: float = 1.0) -> list[dict[str, Any]]:
        """监听 UDP beacon 获取设备发现信息。"""
        found: list[dict[str, Any]] = []
        try:
            transport, protocol = await asyncio.get_running_loop().create_datagram_endpoint(
                lambda: _BeaconProtocol(found),
                local_addr=("0.0.0.0", settings.rme_beacon_port),
            )
        except OSError as exc:
            print(f"[rme_client] beacon 端口占用: {exc}")
            return found
        await asyncio.sleep(duration)
        transport.close()
        return found


class _BeaconProtocol(asyncio.DatagramProtocol):
    def __init__(self, sink: list[dict[str, Any]]) -> None:
        self._sink = sink

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            payload = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            return
        if isinstance(payload, dict):
            self._sink.append({"address": addr[0], "port": addr[1], **payload})


rme_client = RmeClient()
