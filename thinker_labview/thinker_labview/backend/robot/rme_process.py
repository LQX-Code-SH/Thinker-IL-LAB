"""RME 容器服务健康检查：不负责在宿主机启动进程。"""

from __future__ import annotations

import socket

from thinker_labview.backend.config import settings

SERVICE_PORTS = {
    "rme_gui": 3000,
    "rme_station": 8090,
    "control": settings.rme_control_port,
    "status": settings.rme_status_port,
    "camera": settings.rme_camera_port,
    "beacon": settings.rme_beacon_port,
}


def _port_open(port: int, host: str = "127.0.0.1") -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(0.2)
        return sock.connect_ex((host, port)) == 0


async def check_services(host: str = "127.0.0.1") -> dict[str, bool]:
    """在 app 容器内检查 RME 服务端口，生产由 Compose 管理生命周期。"""
    return {name: _port_open(port, host) for name, port in SERVICE_PORTS.items()}


async def ready(host: str = "127.0.0.1") -> bool:
    services = await check_services(host)
    return services["rme_gui"] and services["rme_station"]
