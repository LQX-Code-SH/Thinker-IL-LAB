"""系统状态、端口检查与环境提示。"""

from __future__ import annotations

import socket

import psutil
from fastapi import APIRouter

from thinker_labview.backend.config import settings
from thinker_labview.backend.schemas import DependencyStatus, SystemStatus

router = APIRouter(prefix="/system", tags=["system"])


def _port_open(port: int, host: str = "127.0.0.1") -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(0.2)
        return sock.connect_ex((host, port)) == 0


def _gpu_info() -> list[dict[str, object]]:
    try:
        import torch
    except ImportError:
        return []
    if not torch.cuda.is_available():
        return []
    return [
        {"index": i, "name": torch.cuda.get_device_name(i)}
        for i in range(torch.cuda.device_count())
    ]


@router.get("/status", response_model=SystemStatus)
async def status() -> SystemStatus:
    ports = [
        {"name": "labview", "port": settings.port, "listening": _port_open(settings.port)},
        {"name": "rme-station", "port": 8090, "listening": _port_open(8090)},
        {"name": "rme-control", "port": settings.rme_control_port, "listening": _port_open(settings.rme_control_port)},
        {"name": "rme-status", "port": settings.rme_status_port, "listening": _port_open(settings.rme_status_port)},
        {"name": "rme-camera", "port": settings.rme_camera_port, "listening": _port_open(settings.rme_camera_port)},
        {"name": "rme-beacon", "port": settings.rme_beacon_port, "listening": _port_open(settings.rme_beacon_port)},
    ]
    dependencies = [
        DependencyStatus(name="dataset_dir", available=settings.data_dir.exists(), detail=str(settings.data_dir)),
        DependencyStatus(name="model_dir", available=settings.model_dir.exists(), detail=str(settings.model_dir)),
        DependencyStatus(name="rme_root", available=settings.rme_root.exists(), detail=str(settings.rme_root)),
        DependencyStatus(name="docker_socket", available=(settings.execution_target != "docker") or __import__("pathlib").Path(settings.docker_socket).exists(), detail=settings.docker_socket),
    ]
    return SystemStatus(
        cpu_percent=psutil.cpu_percent(interval=None),
        memory_percent=psutil.virtual_memory().percent,
        gpu=_gpu_info(),
        ports=ports,
        dependencies=dependencies,
    )
