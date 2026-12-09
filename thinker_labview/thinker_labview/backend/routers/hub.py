"""Hub 登录状态、上传任务与进度接口。"""

from __future__ import annotations

from typing import Any

from fastapi import APIRouter, HTTPException

from thinker_labview.backend.schemas import HubTask, HubUploadRequest
from thinker_labview.backend.services.hub_service import hub_service

router = APIRouter(prefix="/hub", tags=["hub"])


@router.get("/status")
async def status() -> dict[str, Any]:
    return await hub_service.login_status()


@router.post("/upload", response_model=HubTask)
async def upload(request: HubUploadRequest) -> HubTask:
    return await hub_service.upload(request.kind, request.source, request.repo_id, request.private)


@router.get("/tasks", response_model=list[HubTask])
async def tasks() -> list[HubTask]:
    return hub_service.list()


@router.get("/tasks/{task_id}", response_model=HubTask)
async def task(task_id: str) -> HubTask:
    info = hub_service.get(task_id)
    if info is None:
        raise HTTPException(status_code=404, detail=f"上传任务不存在: {task_id}")
    return info
