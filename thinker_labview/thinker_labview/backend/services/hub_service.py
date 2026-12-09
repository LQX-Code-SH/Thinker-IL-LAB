"""Hugging Face Hub 登录检查与数据集/模型上传。"""

from __future__ import annotations

import asyncio
import os
from pathlib import Path
from typing import Any
from uuid import uuid4

from thinker_labview.backend.schemas import HubTask


class HubService:
    """凭据只在进程内使用，不写入日志或任务记录。"""

    def __init__(self) -> None:
        self._tasks: dict[str, HubTask] = {}

    @property
    def token(self) -> str | None:
        return os.environ.get("HF_TOKEN") or None

    async def login_status(self) -> dict[str, Any]:
        token = self.token
        if not token:
            return {"logged_in": False, "user": None, "detail": "HF_TOKEN 未配置"}
        try:
            from huggingface_hub import HfApi
        except ImportError:
            return {"logged_in": False, "user": None, "detail": "huggingface_hub 未安装"}

        def whoami() -> str:
            info = HfApi().whoami(token=token)
            return str(info.get("name", "unknown"))

        try:
            user = await asyncio.to_thread(whoami)
        except Exception as exc:
            print(f"[hub_service] 登录检查失败: {type(exc).__name__}")
            return {"logged_in": False, "user": None, "detail": "登录检查失败，请确认 token 是否有效"}
        return {"logged_in": True, "user": user, "detail": "已登录"}

    async def upload(self, kind: str, source: str, repo_id: str, private: bool = False) -> HubTask:
        task_id = uuid4().hex[:10]
        task = HubTask(task_id=task_id, kind=kind, repo_id=repo_id, state="uploading", progress=0.0)
        self._tasks[task_id] = task
        asyncio.create_task(self._run_upload(task, source, private))
        return task

    async def _run_upload(self, task: HubTask, source: str, private: bool) -> None:
        token = self.token
        if not token:
            task.state = "failed"
            task.error = "HF_TOKEN 未配置"
            return
        if not Path(source).exists():
            task.state = "failed"
            task.error = f"上传源不存在: {source}"
            return
        try:
            from huggingface_hub import HfApi
        except ImportError:
            task.state = "failed"
            task.error = "huggingface_hub 未安装"
            return

        def run() -> None:
            api = HfApi(token=token)
            api.create_repo(repo_id=task.repo_id, repo_type=task.kind, private=private, exist_ok=True)
            api.upload_folder(folder_path=source, repo_id=task.repo_id, repo_type=task.kind)

        try:
            await asyncio.to_thread(run)
            task.state = "done"
            task.progress = 1.0
        except Exception as exc:
            task.state = "failed"
            print(f"[hub_service] 上传失败: {type(exc).__name__}")
            task.error = "上传失败，请检查仓库权限或网络"

    def get(self, task_id: str) -> HubTask | None:
        return self._tasks.get(task_id)

    def list(self) -> list[HubTask]:
        return list(self._tasks.values())


hub_service = HubService()
