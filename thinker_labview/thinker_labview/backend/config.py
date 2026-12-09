"""统一配置：路径、RME 集成、端口、超时与安全参数。"""

from __future__ import annotations

import os
from pathlib import Path

from pydantic import Field
from pydantic_settings import BaseSettings, SettingsConfigDict


class Settings(BaseSettings):
    model_config = SettingsConfigDict(env_prefix="LABVIEW_", env_file=".env", extra="ignore")

    app_name: str = "Thinker-IL-LabView"
    api_prefix: str = "/api/v1"
    host: str = "0.0.0.0"
    port: int = 8000

    data_dir: Path = Field(default=Path("/ubt_IL/dataset"))
    output_dir: Path = Field(default=Path("/ubt_IL/output"))
    model_dir: Path = Field(default=Path("/ubt_IL/model"))
    config_dir: Path = Field(default=Path("/ubt_IL/config"))
    cert_dir: Path = Field(default=Path("/certs"))
    frontend_dir: Path | None = None

    rme_root: Path = Field(default=Path("/opt/RobotMotion-Editor"))
    robot_transport: str = Field(default="rme")
    execution_target: str = Field(default="docker")
    rme_gui_url: str = Field(default="http://127.0.0.1:3000")
    rme_station_url: str = Field(default="http://127.0.0.1:8090")
    rme_station_ws_path: str = Field(default="/ws")
    rme_control_port: int = Field(default=8081)
    rme_status_port: int = Field(default=8082)
    rme_camera_port: int = Field(default=8083)
    rme_beacon_port: int = Field(default=45678)
    rme_request_timeout: float = Field(default=5.0)

    train_container: str = Field(default="thinker-labview-train")
    train_python: str = Field(default="/lerobot/.venv/bin/python")
    docker_socket: str = Field(default="/var/run/docker.sock")

    log_queue_size: int = Field(default=1000)
    event_queue_size: int = Field(default=256)
    job_poll_interval: float = Field(default=1.0)

    @property
    def profile_dir(self) -> Path:
        return Path(__file__).parent / "robot" / "profiles"

    @property
    def rme_enabled(self) -> bool:
        return self.robot_transport.lower() == "rme"


def get_settings() -> Settings:
    """读取环境变量并做最小校验，配置错误在启动时暴露。"""
    settings = Settings()
    if settings.robot_transport not in {"rme", "legacy_ros2"}:
        raise RuntimeError(f"不支持的 ROBOT_TRANSPORT: {settings.robot_transport}")
    if settings.execution_target not in {"host", "docker", "board"}:
        raise RuntimeError(f"不支持的 ExecutionTarget: {settings.execution_target}")
    for path in (settings.data_dir, settings.output_dir, settings.model_dir):
        path.mkdir(parents=True, exist_ok=True)
    return settings


settings = get_settings()
