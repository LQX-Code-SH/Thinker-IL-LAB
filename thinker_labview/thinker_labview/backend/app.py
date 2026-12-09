"""FastAPI 组装：路由注册、静态前端挂载、RME 同源反代与事件订阅。"""

from __future__ import annotations

from contextlib import asynccontextmanager
from pathlib import Path

import httpx
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from thinker_labview import __version__
from thinker_labview.backend.config import settings
from thinker_labview.backend.event_bus import ConnectionManager
from thinker_labview.backend.routers import datasets, health, hub, inference, jobs, recording, rme, system
from thinker_labview.backend.services.inference_service import inference_service
from thinker_labview.backend.services.job_registry import job_registry

manager = ConnectionManager(queue_size=settings.event_queue_size)


@asynccontextmanager
async def lifespan(app: FastAPI):
    for path in (settings.data_dir, settings.output_dir, settings.model_dir, settings.config_dir):
        path.mkdir(parents=True, exist_ok=True)
    app.state.manager = manager
    job_registry.set_publisher(manager.publish_event)
    inference_service.set_publisher(manager.publish_event)
    print(f"[labview] 启动 {settings.app_name} v{__version__}, transport={settings.robot_transport}")
    yield
    print("[labview] 已停止")


app = FastAPI(title=settings.app_name, version=__version__, lifespan=lifespan)

app.include_router(health.router, prefix=settings.api_prefix)
app.include_router(system.router, prefix=settings.api_prefix)
app.include_router(rme.router, prefix=settings.api_prefix)
app.include_router(datasets.router, prefix=settings.api_prefix)
app.include_router(jobs.router, prefix=settings.api_prefix)
app.include_router(hub.router, prefix=settings.api_prefix)
app.include_router(recording.router, prefix=settings.api_prefix)
app.include_router(inference.router, prefix=settings.api_prefix)


@app.get(f"{settings.api_prefix}/info")
async def info() -> dict[str, object]:
    return {
        "name": settings.app_name,
        "version": __version__,
        "api_prefix": settings.api_prefix,
        "transport": settings.robot_transport,
        "execution_target": settings.execution_target,
    }


@app.websocket(f"{settings.api_prefix}/ws/{{topic}}")
async def events(websocket: WebSocket, topic: str) -> None:
    await manager.connect(websocket, topic)
    try:
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        await manager.disconnect(websocket, topic)


async def _proxy(request: Request, base_url: str, path: str) -> Response:
    """将 /rme 与 /rme-station 反向代理到容器内的 RME 服务。"""
    url = f"{base_url.rstrip('/')}/{path.lstrip('/')}"
    async with httpx.AsyncClient(timeout=settings.rme_request_timeout) as client:
        try:
            upstream = await client.request(
                method=request.method,
                url=url,
                params=dict(request.query_params),
                headers={"host": request.headers.get("host", "localhost")},
                content=await request.body(),
            )
        except httpx.HTTPError as exc:
            return JSONResponse(
                status_code=502,
                content={"detail": f"RME 上游不可达: {exc}"},
            )
    excluded = {"content-length", "transfer-encoding", "connection"}
    headers = {k: v for k, v in upstream.headers.items() if k.lower() not in excluded}
    return Response(content=upstream.content, status_code=upstream.status_code, headers=headers)


@app.api_route("/rme-station/{path:path}", methods=["GET", "POST", "PUT", "DELETE"])
async def rme_station_proxy(request: Request, path: str) -> Response:
    return await _proxy(request, settings.rme_station_url, path)


@app.api_route("/rme/{path:path}", methods=["GET", "POST", "PUT", "DELETE"])
async def rme_gui_proxy(request: Request, path: str) -> Response:
    return await _proxy(request, settings.rme_gui_url, path)


_frontend = settings.frontend_dir
if _frontend is None:
    candidate = Path(__file__).resolve().parents[1] / "frontend" / "dist"
    _frontend = candidate if candidate.exists() else None

if _frontend is not None and (_frontend / "assets").exists():
    app.mount("/assets", StaticFiles(directory=_frontend / "assets"), name="assets")

    @app.get("/{full_path:path}", response_class=HTMLResponse, include_in_schema=False)
    async def spa(full_path: str) -> FileResponse:
        return FileResponse(_frontend / "index.html")
else:
    @app.get("/", response_class=HTMLResponse, include_in_schema=False)
    async def frontend_not_built() -> HTMLResponse:
        return HTMLResponse(
            "<html><body style='font-family:sans-serif;background:#0B1220;color:#E5E7EB;padding:40px'>"
            "<h1>Thinker-IL-LabView</h1>"
            "<p>后端已就绪，前端产物尚未构建。请在 thinker_labview/frontend 执行 npm run build。</p>"
            "<p>API 文档位于 /docs，健康检查位于 /api/v1/health。</p>"
            "</body></html>"
        )
