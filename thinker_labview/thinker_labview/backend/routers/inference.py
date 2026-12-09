"""rollout 与常驻推理接口。"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

from thinker_labview.backend.schemas import DeployRequest, RuntimeStatus
from thinker_labview.backend.services.inference_service import inference_service

router = APIRouter(prefix="/inference", tags=["inference"])


@router.post("/start", response_model=RuntimeStatus)
async def start(request: DeployRequest) -> RuntimeStatus:
    return await inference_service.start(request)


@router.get("", response_model=list[RuntimeStatus])
async def list_runtime() -> list[RuntimeStatus]:
    return inference_service.list()


@router.get("/{runtime_id}", response_model=RuntimeStatus)
async def runtime(runtime_id: str) -> RuntimeStatus:
    info = inference_service.get(runtime_id)
    if info is None:
        raise HTTPException(status_code=404, detail=f"运行实例不存在: {runtime_id}")
    return info


@router.get("/{runtime_id}/logs")
async def logs(runtime_id: str, limit: int = 200) -> list[str]:
    return inference_service.logs(runtime_id, limit)


@router.post("/{runtime_id}/stop", response_model=RuntimeStatus)
async def stop(runtime_id: str) -> RuntimeStatus:
    info = inference_service.get(runtime_id)
    if info is None:
        raise HTTPException(status_code=404, detail=f"运行实例不存在: {runtime_id}")
    await inference_service.stop(runtime_id)
    return info
