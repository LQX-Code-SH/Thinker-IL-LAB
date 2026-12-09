"""WebGUI 内部 API 的 Pydantic 模型（/api/v1，与 ROS2 interfaces 无关）。"""

from __future__ import annotations

from datetime import datetime
from typing import Any, Literal

from pydantic import BaseModel, Field

LeaseState = Literal["idle", "rme_control", "deploying", "inferencing", "replaying", "estopped"]
JobState = Literal["queued", "running", "succeeded", "failed", "stopped"]


class HealthResponse(BaseModel):
    status: Literal["ok", "degraded"]
    version: str
    transport: str
    execution_target: str
    rme_reachable: bool
    detail: str = ""


class DependencyStatus(BaseModel):
    name: str
    available: bool
    detail: str


class SystemStatus(BaseModel):
    cpu_percent: float
    memory_percent: float
    gpu: list[dict[str, Any]] = Field(default_factory=list)
    ports: list[dict[str, Any]] = Field(default_factory=list)
    dependencies: list[DependencyStatus] = Field(default_factory=list)


class RobotProfile(BaseModel):
    robot_id: str
    display_name: str
    transport: Literal["rme", "legacy_ros2"]
    execution_target: str
    rme_model: str
    rme_device_id: str = ""
    hand_type: str
    action_dim: int
    joint_names: list[str]
    camera_bindings: dict[str, Any] = Field(default_factory=dict)
    safety_limits: dict[str, Any] = Field(default_factory=dict)
    maturity: Literal["validated", "dry_run", "sdk_pending"] = "dry_run"


class RmeDevice(BaseModel):
    device_id: str
    model: str
    state: str
    connected: bool


class RobotStatus(BaseModel):
    robot_id: str
    connected: bool
    estopped: bool
    lease: LeaseState
    lease_owner: str | None = None
    joint_positions: list[float] = Field(default_factory=list)
    joint_names: list[str] = Field(default_factory=list)
    heartbeat_age_ms: int | None = None
    note: str = ""


class LeaseInfo(BaseModel):
    state: LeaseState
    owner: str | None
    reason: str
    can_control: bool
    gate_allowed: bool = False


class DatasetInfo(BaseModel):
    name: str
    path: str
    codebase_version: str
    fps: int
    total_episodes: int
    total_frames: int
    robot_type: str
    observation_dim: int
    action_dim: int
    cameras: list[str] = Field(default_factory=list)
    joint_names: list[str] = Field(default_factory=list)


class EpisodeInfo(BaseModel):
    episode_index: int
    num_frames: int
    duration_sec: float
    task_index: int = 0
    video_path: str | None = None
    thumbnail_url: str | None = None


class JobCreateRequest(BaseModel):
    dataset: str
    config_path: str | None = None
    output_dir: str | None = None
    steps: int | None = None
    batch_size: int | None = None
    save_freq: int | None = None
    resume: bool = False


class JobInfo(BaseModel):
    job_id: str
    state: JobState
    stage: str
    progress: float
    dataset: str
    output_dir: str
    created_at: datetime
    updated_at: datetime
    error: str | None = None
    checkpoints: list[str] = Field(default_factory=list)


class JobMetrics(BaseModel):
    job_id: str
    step: int
    loss: float | None = None
    learning_rate: float | None = None
    grad_norm: float | None = None


class DeployRequest(BaseModel):
    robot_id: str
    policy_ref: str
    mode: Literal["rollout", "inference_server"]
    duration_sec: int | None = None
    fps: int | None = None


class RuntimeStatus(BaseModel):
    runtime_id: str
    robot_id: str
    mode: str
    state: Literal["starting", "running", "stopped", "failed"]
    policy_ref: str
    started_at: datetime
    error: str | None = None


class RecordRequest(BaseModel):
    robot_id: str
    rme_device_id: str = ""
    dataset_name: str
    task_name: str
    fps: int = 30
    max_frames: int = 1200


class RecordStatus(BaseModel):
    recording: bool
    robot_id: str
    dataset_name: str
    frames: int
    action_source: Literal["capture", "state_delta"]
    warning: str | None = None


class LeaseAcquireRequest(BaseModel):
    robot_id: str
    owner: str
    state: Literal["rme_control", "deploying", "inferencing", "replaying"]


class LeaseReleaseRequest(BaseModel):
    robot_id: str
    owner: str


class ControlMessageRequest(BaseModel):
    robot_id: str
    owner: str
    message: dict[str, Any]


class EstopRequest(BaseModel):
    robot_id: str
    enabled: bool = True


class GateDecision(BaseModel):
    allowed: bool
    reason: str
    action: list[float] | None = None
    action_source: str = "none"


class HubUploadRequest(BaseModel):
    kind: Literal["dataset", "model"]
    source: str
    repo_id: str
    private: bool = False


class HubTask(BaseModel):
    task_id: str
    kind: str
    repo_id: str
    state: Literal["uploading", "done", "failed"]
    progress: float
    error: str | None = None
