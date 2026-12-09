#!/usr/bin/env python3
"""RME-compatible bridge for ubt_sim：把仿真设备伪装成 RME 真机。

对外接口与 RobotMotion-Editor 的 dex_bridge 一致：
- UDP 45678 beacon（discover 响应 + 周期广播）
- WS 8081 control、8082 status、8083 camera
- 扁平 JSON 控制消息（joint_targets.targets / estop）
- status.jointStates、camera_frame.data(base64 JPEG)

内部复用现有 ZMQ 端口：cmd 5755（发扁平关节目标）、status 5756、
jpeg 5758。不依赖 Isaac Sim 侧改动。
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import os
import socket
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "control" / "tienkung_dex"))
from constants import (  # noqa: E402
    hand_channel_joints,
    hand_code_to_rad,
    normalize_joint_name,
)

PROTOCOL_VERSION = 1
CONTROL_TYPES = {
    "set_mode", "enable", "disable", "joint_targets", "play_trajectory",
    "stop", "hand_targets", "hand_clear_error", "set_home", "estop",
}

HEARTBEAT = "sim-rme-bridge"


def _log(message: str) -> None:
    print(f"[rme_sim_bridge] {message}", flush=True)


def load_yaml(path: str) -> dict[str, Any]:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}


def local_ips() -> list[str]:
    try:
        return socket.gethostbyname_ex(socket.gethostname())[2]
    except OSError:
        return ["127.0.0.1"]


class SimGate:
    """控制消息必须持有 LabView 租约；estop 始终放行。"""

    def __init__(self, api_url: str, robot_id: str, enabled: bool = True) -> None:
        self._api_url = api_url.rstrip("/")
        self._robot_id = robot_id
        self._enabled = enabled

    def check(self, message_type: str) -> tuple[bool, str]:
        if message_type == "estop":
            return True, "estop 始终放行"
        if not self._enabled:
            return True, "gate disabled"
        try:
            url = f"{self._api_url}/rme/lease?robot_id={self._robot_id}"
            context = None
            if url.startswith("https://"):
                import ssl
                context = ssl.create_default_context()
                context.check_hostname = False
                context.verify_mode = ssl.CERT_NONE
            with urllib.request.urlopen(url, timeout=1, context=context) as response:
                info = json.load(response)
            if not info.get("gate_allowed") or info.get("state") == "estopped":
                return False, "LabView 租约不可用或急停生效"
            return True, "已放行"
        except Exception as exc:
            return False, f"LabView ControlGate 不可达: {exc}"


class RmeSimBridge:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.config = load_yaml(args.config)
        self.joint_map = load_yaml(args.joint_map)
        self.gate = SimGate(args.labview_api, args.robot_id, not args.no_gate)
        self.started_at = time.time()
        self.enabled = False
        self.estop = False
        self.mode = "idle"
        self.joint_states: dict[str, dict[str, float]] = {}
        self.hands: dict[str, Any] = {}
        self.last_status: dict[str, Any] = {}
        self.last_camera: bytes | None = None
        self.clients: dict[str, set[Any]] = {"control": set(), "status": set(), "camera": set()}
        self.variant = args.variant
        self.cmd_socket = None
        self.status_socket = None
        self.camera_socket = None

    # ------------------------------ ZMQ ------------------------------
    def connect_zmq(self) -> None:
        import zmq

        context = zmq.Context.instance()
        zmq_cfg = self.config.get("zmq") or {}
        self.cmd_socket = context.socket(zmq.PUB)
        self.cmd_socket.bind(f"tcp://*:{zmq_cfg.get('cmd_port', 5755)}")
        self.status_socket = context.socket(zmq.SUB)
        self.status_socket.connect(f"tcp://127.0.0.1:{zmq_cfg.get('status_port', 5756)}")
        self.status_socket.setsockopt(zmq.SUBSCRIBE, b"")
        self.status_socket.setsockopt(zmq.RCVHWM, 1)
        self.camera_socket = context.socket(zmq.SUB)
        self.camera_socket.connect(f"tcp://127.0.0.1:{zmq_cfg.get('jpeg_image_port', 5758)}")
        self.camera_socket.setsockopt(zmq.SUBSCRIBE, b"")
        self.camera_socket.setsockopt(zmq.RCVHWM, 1)
        _log("ZMQ cmd/status/camera 已连接")

    def _zmq_poll(self) -> None:
        import zmq

        poller = zmq.Poller()
        if self.status_socket:
            poller.register(self.status_socket, zmq.POLLIN)
        if self.camera_socket:
            poller.register(self.camera_socket, zmq.POLLIN)
        while True:
            try:
                for sock, _ in poller.poll(timeout=100):
                    raw = sock.recv(flags=zmq.NOBLOCK)
                    if sock is self.status_socket:
                        self._update_status(json.loads(raw.decode("utf-8")))
                    elif sock is self.camera_socket:
                        self.last_camera = self._strip_jpeg_header(raw)
            except Exception as exc:
                _log(f"ZMQ 读取异常: {exc}")
            time.sleep(0.001)

    @staticmethod
    def _strip_jpeg_header(raw: bytes) -> bytes:
        """仿真 JPEG 端口可能带 12 字节 struct.pack('dI', ts, seq) 头。"""
        return raw[12:] if len(raw) > 12 and raw[2:4] == b"\xff\xd8" else raw

    def _update_status(self, status: dict[str, Any]) -> None:
        self.last_status = status
        names = status.get("joint_names") or []
        positions = status.get("joint_pos") or []
        velocities = status.get("joint_vel") or []
        reverse = self.joint_map.get("state_to_sdk") or {}
        states: dict[str, dict[str, float]] = {}
        for index, sim_name in enumerate(names):
            sdk_name = reverse.get(sim_name)
            if not sdk_name or index >= len(positions):
                continue
            states[sdk_name] = {
                "position": float(positions[index]),
                "velocity": float(velocities[index]) if index < len(velocities) else 0.0,
                "effort": 0.0,
            }
        self.joint_states = states

    # ------------------------------ payload ------------------------------
    def beacon_payload(self) -> str:
        return json.dumps({
            "type": "robot-beacon", "protocol": PROTOCOL_VERSION,
            "id": self.args.device_id, "name": self.args.name,
            "model": self.args.model, "displayName": self.args.display_name,
            "vendor": "UBTECH",
            "ips": ["127.0.0.1"] if self.args.host == "127.0.0.1" else local_ips(),
            "wsPort": self.args.ws_port, "statusPort": self.args.status_port,
            "cameraPort": self.args.camera_port, "beaconPort": self.args.beacon_port,
            "state": "ready" if self.enabled else "idle", "hands": self.variant,
            "t": int(time.time() * 1000),
        })

    def welcome_payload(self, channel: str = "control") -> dict[str, Any]:
        mapping = self.joint_map.get("joint_targets") or {}
        joints = [
            {"name": sdk, "type": "revolute", "lower": -3.14, "upper": 3.14,
             "group": "arm" if "shoulder" in sdk or "elbow" in sdk or "wrist" in sdk else "body",
             "controllable": True}
            for sdk in mapping
        ]
        return {
            "type": "welcome", "protocol": PROTOCOL_VERSION,
            "id": self.args.device_id, "name": self.args.name,
            "model": self.args.model, "vendor": "UBTECH",
            "displayName": self.args.display_name, "adapter": "sim-rme-bridge",
            "capabilities": {"jointTargets": True, "handTargets": True, "trajectory": False,
                             "camera": True, "developerMode": False},
            "channel": channel, "wsPort": self.args.ws_port,
            "statusPort": self.args.status_port, "cameraPort": self.args.camera_port,
            "beaconPort": self.args.beacon_port, "joints": joints,
            "controllableGroups": self.joint_map.get("controllable_groups") or ["arm", "head", "waist"],
            "legLocked": True, "legControl": False, "homePose": {},
            "releaseAfterS": 0, "hands": {"vendor": self.variant, "sides": {}},
            "cameras": [{"name": "head", "format": "jpeg"}],
            "developerMode": {"supported": False},
            "uptimeMs": int((time.time() - self.started_at) * 1000),
        }

    def status_payload(self) -> dict[str, Any]:
        return {
            "type": "status", "id": self.args.device_id, "name": self.args.name,
            "state": "estop" if self.estop else ("ready" if self.enabled else "idle"),
            "mode": self.mode, "enabled": self.enabled, "estop": self.estop,
            "developerMode": {"supported": False},
            "controllableGroups": self.joint_map.get("controllable_groups") or [],
            "legLocked": True, "legControl": False,
            "jointStates": self.joint_states, "hands": self.hands,
            "trajectory": None, "t": int(time.time() * 1000),
        }

    # ------------------------------ 控制 ------------------------------
    def _ack(self, msg: dict[str, Any], accepted: bool = True, **extra: Any) -> dict[str, Any]:
        result = {"type": "ack", "for": msg.get("type"), "accepted": accepted, **extra}
        if msg.get("requestId") is not None:
            result["requestId"] = msg["requestId"]
        return result

    async def handle_control(self, ws: Any, msg: dict[str, Any]) -> None:
        kind = msg.get("type")
        allowed, reason = self.gate.check(kind)
        if not allowed:
            await ws.send(json.dumps(self._ack(msg, False, reason=reason)))
            return

        if kind in ("hello", "get_status"):
            payload = self.welcome_payload("control") if kind == "hello" else self.status_payload()
        elif kind == "estop":
            self.estop = bool(msg.get("enabled", True))
            self.enabled = not self.estop
            payload = self._ack(msg, True, estop=self.estop)
        elif kind in ("enable", "disable"):
            self.enabled = kind == "enable" and not self.estop
            self.mode = "execute" if self.enabled else "idle"
            payload = self._ack(msg, True, enabled=self.enabled)
        elif kind == "set_mode":
            self.mode = str(msg.get("mode") or "execute")
            payload = self._ack(msg, True, mode=self.mode)
        elif kind == "stop":
            self.enabled = False
            payload = self._ack(msg, True)
        elif kind == "joint_targets":
            payload = self._send_joint_targets(msg)
        elif kind == "hand_targets":
            payload = self._send_hand_targets(msg)
        else:
            payload = self._ack(msg, False, reason=f"仿真桥接不支持: {kind}")
        await ws.send(json.dumps(payload))
        await self.broadcast(self.status_payload(), "status")
        await self.broadcast(self.status_payload(), "control")

    def _send_joint_targets(self, msg: dict[str, Any]) -> dict[str, Any]:
        targets = msg.get("targets")
        if not isinstance(targets, dict):
            return self._ack(msg, False, reason="targets 必须是 {关节名: 弧度} 字典")
        mapping = self.joint_map.get("joint_targets") or {}
        sim_targets = {mapping[name]: float(value) for name, value in targets.items() if name in mapping}
        if not sim_targets:
            return self._ack(msg, False, reason="没有可映射的关节目标")
        if self.cmd_socket is not None:
            self.cmd_socket.send_json(sim_targets)
        return self._ack(msg, True, sent=len(sim_targets))

    def _send_hand_targets(self, msg: dict[str, Any]) -> dict[str, Any]:
        targets = msg.get("targets") or {}
        side = str(msg.get("side") or "right")
        channels = targets.get(side) if isinstance(targets, dict) else targets
        if not isinstance(channels, list):
            return self._ack(msg, False, reason="hand targets 格式无效")
        table = hand_channel_joints(self.variant, side)
        sim_targets: dict[str, float] = {}
        for index, code in enumerate(channels):
            if index >= len(table) or not table[index]:
                continue
            sim_targets[table[index][0]] = hand_code_to_rad(self.variant, index, int(code), table[index][0])
        if self.cmd_socket is not None and sim_targets:
            self.cmd_socket.send_json(sim_targets)
        return self._ack(msg, True, sent=len(sim_targets))

    # ------------------------------ WS ------------------------------
    async def handle_socket(self, ws: Any, channel: str) -> None:
        self.clients[channel].add(ws)
        await ws.send(json.dumps(self.welcome_payload(channel)))
        if channel == "camera" and self.last_camera is not None:
            await self._send_camera(ws)
        try:
            async for raw in ws:
                if channel != "control":
                    continue
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                if isinstance(msg, dict):
                    await self.handle_control(ws, msg)
        except Exception as exc:
            import traceback
            _log(f"{channel} 客户端断开: {exc}")
            traceback.print_exc()
        finally:
            self.clients[channel].discard(ws)

    async def broadcast(self, payload: dict[str, Any], channel: str) -> None:
        text = json.dumps(payload)
        for ws in list(self.clients[channel]):
            try:
                await ws.send(text)
            except Exception:
                self.clients[channel].discard(ws)

    async def _send_camera(self, ws: Any) -> None:
        if self.last_camera is None:
            return
        data = base64.b64encode(self.last_camera).decode("ascii")
        await ws.send(json.dumps({"type": "camera_frame", "camera": "head", "format": "jpeg",
                                  "width": self.args.camera_width, "height": self.args.camera_height,
                                  "data": data, "t": int(time.time() * 1000)}))

    async def camera_broadcast_loop(self) -> None:
        last = None
        while True:
            if self.last_camera is not None and self.last_camera is not last:
                last = self.last_camera
                for ws in list(self.clients["camera"]):
                    try:
                        await self._send_camera(ws)
                    except Exception:
                        self.clients["camera"].discard(ws)
            await asyncio.sleep(0.05)

    async def status_broadcast_loop(self) -> None:
        while True:
            await self.broadcast(self.status_payload(), "status")
            await asyncio.sleep(0.05)

    # ------------------------------ UDP ------------------------------
    async def udp_loop(self) -> None:
        loop = asyncio.get_running_loop()
        # 同机部署时 station 可能占用另一个 beacon 端口监听；本端仍按标准端口
        # 响应 discover，同时向目标端口单播 beacon。
        transport, _ = await loop.create_datagram_endpoint(
            lambda: _BeaconProtocol(self), local_addr=("0.0.0.0", self.args.beacon_port),
            allow_broadcast=True,
        )
        target_port = self.args.beacon_target_port or self.args.beacon_port
        targets = {("127.0.0.1", target_port)}
        for ip in local_ips():
            if ip != "127.0.0.1":
                targets.add((".".join(ip.split(".")[:3]) + ".255", target_port))
        try:
            while True:
                payload = self.beacon_payload().encode("utf-8")
                for addr in targets:
                    try:
                        transport.sendto(payload, addr)
                    except OSError:
                        pass
                await asyncio.sleep(2.0)
        finally:
            transport.close()

    # ------------------------------ 启动 ------------------------------
    async def serve(self) -> None:
        if not self.args.dry_run:
            self.connect_zmq()
            loop = asyncio.get_running_loop()
            loop.run_in_executor(None, self._zmq_poll)
        else:
            self.enabled = True
            self.joint_states = {name: {"position": 0.0, "velocity": 0.0, "effort": 0.0}
                                 for name in (self.joint_map.get("joint_targets") or {})}
        import websockets

        servers = [
            await websockets.serve(lambda ws, c=ch: self.handle_socket(ws, c), self.args.host, port,
                                   ping_interval=None)
            for ch, port in (("control", self.args.ws_port), ("status", self.args.status_port),
                             ("camera", self.args.camera_port))
        ]
        _log(f"WS 就绪 control={self.args.ws_port} status={self.args.status_port} camera={self.args.camera_port}")
        tasks = [asyncio.create_task(self.udp_loop()), asyncio.create_task(self.status_broadcast_loop()),
                 asyncio.create_task(self.camera_broadcast_loop())]
        try:
            await asyncio.gather(*tasks)
        finally:
            for server in servers:
                server.close()


class _BeaconProtocol(asyncio.DatagramProtocol):
    def __init__(self, bridge: RmeSimBridge) -> None:
        self._bridge = bridge

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            msg = json.loads(data.decode("utf-8", "ignore"))
        except ValueError:
            return
        if msg.get("type") == "discover":
            transport = getattr(self, "transport", None)
            if transport is not None:
                transport.sendto(self._bridge.beacon_payload().encode("utf-8"), addr)

    def connection_made(self, transport: Any) -> None:
        self.transport = transport


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ubt_sim RME-compatible bridge")
    parser.add_argument("--config", required=True)
    parser.add_argument("--joint-map", required=True)
    parser.add_argument("--model", default="tienkung_dex")
    parser.add_argument("--device-id", default="sim-tienkung-dex")
    parser.add_argument("--name", default="TienKung Dex (Simulation)")
    parser.add_argument("--display-name", default="TienKung Dex 仿真")
    parser.add_argument("--variant", default="brainco", choices=["brainco", "inspire"])
    parser.add_argument("--robot-id", default="tienkung_dex")
    parser.add_argument("--labview-api", default=os.environ.get("LABVIEW_API_URL", "http://127.0.0.1:8000/api/v1"))
    parser.add_argument("--no-gate", action="store_true", help="仅 dry-run 使用，禁用租约校验")
    parser.add_argument("--host", default=os.environ.get("RME_SIM_HOST", "127.0.0.1"))
    parser.add_argument("--ws-port", type=int, default=8081)
    parser.add_argument("--status-port", type=int, default=8082)
    parser.add_argument("--camera-port", type=int, default=8083)
    parser.add_argument("--beacon-port", type=int, default=45678)
    parser.add_argument("--beacon-target-port", type=int, default=0,
                        help="同机部署时 station 旁听的 beacon 端口，默认与 beacon-port 相同")
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=360)
    parser.add_argument("--dry-run", action="store_true", help="不连接 ZMQ，用零状态验证协议")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.no_gate and not args.dry_run:
        _log("拒绝在非 dry-run 模式下禁用 ControlGate")
        raise SystemExit(2)
    asyncio.run(RmeSimBridge(args).serve())


if __name__ == "__main__":
    main()
