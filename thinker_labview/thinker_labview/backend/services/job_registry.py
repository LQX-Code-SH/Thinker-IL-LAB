"""训练任务注册、日志指标采集与 ContainerJobRunner。"""

from __future__ import annotations

import asyncio
import re
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Awaitable, Callable
from uuid import uuid4

from thinker_labview.backend.config import settings
from thinker_labview.backend.schemas import JobCreateRequest, JobInfo, JobMetrics, JobState
from thinker_labview.backend.services.training import build_command, with_container_prefix

Publisher = Callable[[str, dict[str, Any]], Awaitable[None]]

NUMBER = r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)"
SEP = r"\s*[:=]?\s*"
LOSS_RE = re.compile(rf"(?:'loss'|\bloss\b){SEP}{NUMBER}")
LR_RE = re.compile(rf"(?:'learning_rate'|\blearning_rate\b|\blr\b){SEP}{NUMBER}")
GRAD_RE = re.compile(rf"(?:'grad_norm'|\bgrad_norm\b){SEP}{NUMBER}")
STEP_RE = re.compile(rf"(?:'step'|\bstep\b){SEP}{NUMBER}")


class JobRegistry:
    def __init__(self, publisher: Publisher | None = None) -> None:
        self._jobs: dict[str, JobInfo] = {}
        self._processes: dict[str, asyncio.subprocess.Process] = {}
        self._logs: dict[str, deque[str]] = {}
        self._metrics: dict[str, deque[JobMetrics]] = {}
        self._publisher = publisher

    async def start(self, request: JobCreateRequest) -> JobInfo:
        job_id = uuid4().hex[:10]
        now = datetime.now()
        output = request.output_dir or f"/ubt_IL/model/{request.dataset}_act"
        job = JobInfo(
            job_id=job_id,
            state="queued",
            stage="准备训练容器",
            progress=0.0,
            dataset=request.dataset,
            output_dir=output,
            created_at=now,
            updated_at=now,
        )
        self._jobs[job_id] = job
        self._logs[job_id] = deque(maxlen=settings.log_queue_size)
        self._metrics[job_id] = deque(maxlen=settings.log_queue_size)

        argv = build_command(request)
        if settings.execution_target == "docker":
            argv = with_container_prefix(argv)
        process = await asyncio.create_subprocess_exec(
            *argv,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
            text=True,
        )
        self._processes[job_id] = process
        job.state = "running"
        job.stage = "训练中"
        asyncio.create_task(self._pump(job_id, process))
        await self._emit(job_id, {"type": "job", "state": "running", "job_id": job_id})
        return job

    def set_publisher(self, publisher: Publisher | None) -> None:
        self._publisher = publisher

    async def _pump(self, job_id: str, process: asyncio.subprocess.Process) -> None:
        job = self._jobs[job_id]
        if process.stdout is not None:
            async for line in process.stdout:
                text = line.rstrip()
                self._logs[job_id].append(text)
                metrics = self._parse_metrics(job_id, text)
                if metrics is not None:
                    self._metrics[job_id].append(metrics)
                    job.progress = min(0.99, metrics.step / 20000 if metrics.step else job.progress)
                    await self._emit(job_id, {"type": "metrics", "job_id": job_id, **metrics.model_dump()})
                await self._emit(job_id, {"type": "log", "job_id": job_id, "line": text})
        code = await process.wait()
        job.state = "succeeded" if code == 0 else "failed"
        job.stage = "训练完成" if code == 0 else f"训练失败（退出码 {code}）"
        job.updated_at = datetime.now()
        if code != 0:
            job.error = f"训练进程退出码 {code}"
        await self._emit(job_id, {"type": "job", "job_id": job_id, "state": job.state, "stage": job.stage})

    def _parse_metrics(self, job_id: str, line: str) -> JobMetrics | None:
        step = STEP_RE.search(line)
        loss = LOSS_RE.search(line)
        lr = LR_RE.search(line)
        grad = GRAD_RE.search(line)
        if not (step or loss or lr or grad):
            return None
        return JobMetrics(
            job_id=job_id,
            step=int(float(step.group(1))) if step else 0,
            loss=float(loss.group(1)) if loss else None,
            learning_rate=float(lr.group(1)) if lr else None,
            grad_norm=float(grad.group(1)) if grad else None,
        )

    async def _emit(self, job_id: str, payload: dict[str, Any]) -> None:
        if self._publisher is not None:
            await self._publisher(f"jobs.{job_id}", payload)

    async def stop(self, job_id: str) -> bool:
        process = self._processes.get(job_id)
        job = self._jobs.get(job_id)
        if process is None or job is None or process.returncode is not None:
            return False
        process.terminate()
        job.state = "stopped"
        job.stage = "已停止"
        job.updated_at = datetime.now()
        await self._emit(job_id, {"type": "job", "job_id": job_id, "state": "stopped"})
        return True

    def get(self, job_id: str) -> JobInfo | None:
        return self._jobs.get(job_id)

    def list(self) -> list[JobInfo]:
        return sorted(self._jobs.values(), key=lambda item: item.created_at, reverse=True)

    def logs(self, job_id: str, limit: int = 200) -> list[str]:
        return list(self._logs.get(job_id, []))[-limit:]

    def metrics(self, job_id: str) -> list[JobMetrics]:
        return list(self._metrics.get(job_id, []))

    def checkpoints(self, job_id: str) -> list[str]:
        job = self._jobs.get(job_id)
        if job is None:
            return []
        root = Path(job.output_dir) / "checkpoints"
        if not root.exists():
            return []
        return sorted(path.name for path in root.iterdir() if path.is_dir())

    async def remove(self, job_id: str) -> bool:
        await self.stop(job_id)
        return self._jobs.pop(job_id, None) is not None


job_registry = JobRegistry()
