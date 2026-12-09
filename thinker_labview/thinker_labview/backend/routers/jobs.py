"""训练任务、日志、指标与 checkpoint 接口。"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

from thinker_labview.backend.schemas import JobCreateRequest, JobInfo, JobMetrics
from thinker_labview.backend.services.job_registry import job_registry

router = APIRouter(prefix="/jobs", tags=["jobs"])


@router.post("", response_model=JobInfo)
async def create_job(request: JobCreateRequest) -> JobInfo:
    return await job_registry.start(request)


@router.get("", response_model=list[JobInfo])
async def list_jobs() -> list[JobInfo]:
    return job_registry.list()


@router.get("/{job_id}", response_model=JobInfo)
async def job(job_id: str) -> JobInfo:
    info = job_registry.get(job_id)
    if info is None:
        raise HTTPException(status_code=404, detail=f"任务不存在: {job_id}")
    return info


@router.get("/{job_id}/logs")
async def logs(job_id: str, limit: int = 200) -> list[str]:
    return job_registry.logs(job_id, limit)


@router.get("/{job_id}/metrics", response_model=list[JobMetrics])
async def metrics(job_id: str) -> list[JobMetrics]:
    return job_registry.metrics(job_id)


@router.get("/{job_id}/checkpoints")
async def checkpoints(job_id: str) -> list[str]:
    return job_registry.checkpoints(job_id)


@router.post("/{job_id}/stop", response_model=JobInfo)
async def stop(job_id: str) -> JobInfo:
    stopped = await job_registry.stop(job_id)
    info = job_registry.get(job_id)
    if info is None:
        raise HTTPException(status_code=404, detail=f"任务不存在: {job_id}")
    if not stopped:
        raise HTTPException(status_code=409, detail="任务已结束，无法停止")
    return info


@router.delete("/{job_id}")
async def delete(job_id: str) -> dict[str, bool]:
    return {"deleted": await job_registry.remove(job_id)}
