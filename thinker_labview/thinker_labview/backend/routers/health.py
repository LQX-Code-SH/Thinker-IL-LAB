"""健康检查与版本信息。"""

from __future__ import annotations

import asyncio

import httpx
from fastapi import APIRouter

from thinker_labview import __version__
from thinker_labview.backend import __name__ as app_name
from thinker_labview.backend.config import settings
from thinker_labview.backend.schemas import HealthResponse

router = APIRouter(prefix="/health", tags=["health"])


async def probe_rme() -> bool:
    """只读探测 RME station，不假设 RME GUI 会主动上报状态。"""
    if not settings.rme_enabled:
        return False
    timeout = httpx.Timeout(settings.rme_request_timeout)
    async with httpx.AsyncClient(timeout=timeout) as client:
        try:
            response = await client.get(f"{settings.rme_station_url}/api/devices")
            return response.status_code == 200
        except (httpx.HTTPError, asyncio.TimeoutError) as exc:
            print(f"[health] RME station 不可达: {exc}")
            return False


@router.get("", response_model=HealthResponse)
async def health() -> HealthResponse:
    reachable = await probe_rme()
    return HealthResponse(
        status="ok",
        version=__version__,
        transport=settings.robot_transport,
        execution_target=settings.execution_target,
        rme_reachable=reachable,
        detail=(
            f"{app_name} 正常运行；RME station "
            f"{'已连接' if reachable else '未连接'}"
        ),
    )
