"""rollout 与常驻推理的生命周期管理。"""

from __future__ import annotations

import asyncio
from collections import deque
from datetime import datetime
from typing import Any, Awaitable, Callable
from uuid import uuid4

from thinker_labview.backend.schemas import DeployRequest, RuntimeStatus
from thinker_labview.backend.services.profile_service import DEFAULT_DEX_PROFILE, profile_service

Publisher = Callable[[str, dict[str, Any]], Awaitable[None]]


class InferenceService:
    def __init__(self, publisher: Publisher | None = None) -> None:
        self._runtimes: dict[str, RuntimeStatus] = {}
        self._processes: dict[str, asyncio.subprocess.Process] = {}
        self._logs: dict[str, deque[str]] = {}
        self._publisher = publisher

    def set_publisher(self, publisher: Publisher | None) -> None:
        self._publisher = publisher

    async def start(self, request: DeployRequest) -> RuntimeStatus:
        runtime_id = uuid4().hex[:10]
        script = "rme_rollout.sh" if request.mode == "rollout" else "rme_inference_server.sh"
        profile = profile_service.get(request.robot_id) or DEFAULT_DEX_PROFILE
        argv = [
            "bash",
            f"/ubt_IL/scripts/deploy/common/{script}",
            "--robot",
            request.robot_id,
            "--profile",
            profile.rme_model,
            "--policy",
            request.policy_ref,
        ]
        if request.duration_sec is not None:
            argv += ["--duration", str(request.duration_sec)]
        if request.fps is not None:
            argv += ["--fps", str(request.fps)]

        status = RuntimeStatus(
            runtime_id=runtime_id,
            robot_id=request.robot_id,
            mode=request.mode,
            state="starting",
            policy_ref=request.policy_ref,
            started_at=datetime.now(),
        )
        self._runtimes[runtime_id] = status
        self._logs[runtime_id] = deque(maxlen=1000)
        try:
            process = await asyncio.create_subprocess_exec(
                *argv,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                text=True,
            )
        except OSError as exc:
            status.state = "failed"
            status.error = f"部署脚本启动失败: {exc}"
            return status
        self._processes[runtime_id] = process
        status.state = "running"
        asyncio.create_task(self._pump(runtime_id, process))
        return status

    async def _pump(self, runtime_id: str, process: asyncio.subprocess.Process) -> None:
        status = self._runtimes[runtime_id]
        if process.stdout is not None:
            async for line in process.stdout:
                text = line.rstrip()
                self._logs[runtime_id].append(text)
                if self._publisher is not None:
                    await self._publisher(f"inference.{runtime_id}", {"type": "log", "line": text})
        code = await process.wait()
        status.state = "succeeded" if code == 0 else "failed"
        if code != 0:
            status.error = f"推理进程退出码 {code}，请检查 rme_preflight.sh 输出"

    async def stop(self, runtime_id: str) -> bool:
        process = self._processes.get(runtime_id)
        status = self._runtimes.get(runtime_id)
        if process is None or status is None or process.returncode is not None:
            return False
        process.terminate()
        status.state = "stopped"
        return True

    def get(self, runtime_id: str) -> RuntimeStatus | None:
        return self._runtimes.get(runtime_id)

    def list(self) -> list[RuntimeStatus]:
        return list(self._runtimes.values())

    def logs(self, runtime_id: str, limit: int = 200) -> list[str]:
        return list(self._logs.get(runtime_id, []))[-limit:]


inference_service = InferenceService()
