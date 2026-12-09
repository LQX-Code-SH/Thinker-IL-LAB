"""RME 状态、devices、租约与 ControlGate 网关接口。"""

from __future__ import annotations

from fastapi import APIRouter, Request

from thinker_labview.backend.robot.control_gate import ControlGate
from thinker_labview.backend.robot.lease import lease_registry
from thinker_labview.backend.robot.rme_client import rme_client
from thinker_labview.backend.robot.rme_process import check_services
from thinker_labview.backend.schemas import (
    ControlMessageRequest,
    EstopRequest,
    GateDecision,
    LeaseAcquireRequest,
    LeaseInfo,
    LeaseReleaseRequest,
    RobotProfile,
    RobotStatus,
)
from thinker_labview.backend.services.profile_service import DEFAULT_DEX_PROFILE, profile_service

router = APIRouter(prefix="/rme", tags=["rme"])
gate = ControlGate(lease_registry)


def _profile_for(robot_id: str) -> RobotProfile:
    return profile_service.get(robot_id) or DEFAULT_DEX_PROFILE


@router.get("/status", response_model=RobotStatus)
async def status(robot_id: str = "tienkung_dex") -> RobotStatus:
    profile = _profile_for(robot_id)
    state = await lease_registry.info(robot_id)
    devices = await rme_client.devices()
    connected = any(device.get("id") == robot_id for device in devices)
    frame = await rme_client.status(robot_id) if connected else None
    positions = frame.get("joint_positions", []) if frame else []
    return RobotStatus(
        robot_id=robot_id,
        connected=connected,
        estopped=state["state"] == "estopped",
        lease=state["state"],
        lease_owner=state["owner"],
        joint_positions=positions if isinstance(positions, list) else [],
        joint_names=profile.joint_names,
        heartbeat_age_ms=frame.get("age_ms") if frame else None,
        note="RME station 未连接，真机状态不可用" if not connected else "状态来自 RME station",
    )


@router.get("/devices")
async def devices() -> list[dict[str, object]]:
    return await rme_client.devices()


@router.get("/profiles", response_model=list[RobotProfile])
async def profiles() -> list[RobotProfile]:
    loaded = profile_service.list()
    return loaded if loaded else [DEFAULT_DEX_PROFILE]


@router.get("/lease", response_model=LeaseInfo)
async def lease_info(robot_id: str = "tienkung_dex") -> LeaseInfo:
    info = await lease_registry.info(robot_id)
    return LeaseInfo.model_validate(info)


@router.post("/lease/acquire", response_model=LeaseInfo)
async def acquire(request: LeaseAcquireRequest) -> LeaseInfo:
    await lease_registry.acquire(request.robot_id, request.owner, request.state)
    return LeaseInfo.model_validate(await lease_registry.info(request.robot_id))


@router.post("/lease/release", response_model=LeaseInfo)
async def release(request: LeaseReleaseRequest) -> LeaseInfo:
    await lease_registry.release(request.robot_id, request.owner)
    return LeaseInfo.model_validate(await lease_registry.info(request.robot_id))


@router.post("/estop", response_model=LeaseInfo)
async def estop(request: EstopRequest) -> LeaseInfo:
    await lease_registry.set_estop(request.robot_id, request.enabled)
    return LeaseInfo.model_validate(await lease_registry.info(request.robot_id))


@router.post("/control", response_model=GateDecision)
async def control(request: ControlMessageRequest, http_request: Request) -> GateDecision:
    """控制消息经 ControlGate 过滤后才允许转发到 RME station。"""
    profile = _profile_for(request.robot_id)
    result = await gate.process(
        robot_id=request.robot_id,
        message=request.message,
        owner=request.owner,
        joint_names=profile.joint_names,
        limits=profile.safety_limits,
        host=http_request.url.hostname or "",
        origin=http_request.headers.get("origin"),
    )
    return GateDecision(
        allowed=result.allowed,
        reason=result.reason,
        action=result.action,
        action_source=result.action_source,
    )


@router.get("/services")
async def services() -> dict[str, bool]:
    return await check_services()
