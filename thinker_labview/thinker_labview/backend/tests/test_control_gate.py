import pytest

from thinker_labview.backend.robot.control_gate import ControlGate
from thinker_labview.backend.robot.lease import RobotLease

JOINTS = [f"joint_{index}" for index in range(13)]
LIMITS = {"min": [0.0] * 13, "max": [1.0] * 13}


def targets(values: list[float]) -> dict[str, object]:
    return {"type": "joint_targets", "targets": values}


@pytest.mark.asyncio
async def test_estop_always_allowed_without_lease() -> None:
    gate = ControlGate(RobotLease())
    result = await gate.process("dex", {"type": "estop"}, JOINTS, LIMITS)
    assert result.allowed
    assert "estop" in result.reason


@pytest.mark.asyncio
async def test_control_denied_without_lease() -> None:
    gate = ControlGate(RobotLease())
    result = await gate.process("dex", targets([0.5] * 13), JOINTS, LIMITS, owner="gui")
    assert not result.allowed
    assert "租约" in result.reason


@pytest.mark.asyncio
async def test_capture_action_when_holding_lease() -> None:
    lease = RobotLease()
    await lease.acquire("dex", "gui", "rme_control")
    gate = ControlGate(lease)
    result = await gate.process(
        "dex", targets([0.5] * 13), JOINTS, LIMITS, host="localhost", owner="gui"
    )
    assert result.allowed
    assert result.action_source == "capture"
    assert result.action == [0.5] * 13


@pytest.mark.asyncio
async def test_optional_version_and_request_id() -> None:
    gate = ControlGate(RobotLease())
    assert not (await gate.process("dex", {"type": "estop", "version": 2}, JOINTS)).allowed
    assert not (await gate.process("dex", {"type": "estop", "requestId": 123}, JOINTS)).allowed
    assert (await gate.process("dex", {"type": "estop", "requestId": "r-1"}, JOINTS)).allowed


@pytest.mark.asyncio
async def test_unknown_type_rejected() -> None:
    gate = ControlGate(RobotLease())
    result = await gate.process("dex", {"type": "set_model"}, JOINTS, owner="gui")
    assert not result.allowed
    assert "未知控制类型" in result.reason


@pytest.mark.asyncio
async def test_cross_origin_rejected() -> None:
    gate = ControlGate(RobotLease())
    result = await gate.process(
        "dex", {"type": "estop"}, JOINTS, host="labview.local", origin="https://evil.example"
    )
    assert not result.allowed


@pytest.mark.asyncio
async def test_limit_violation_rejected() -> None:
    lease = RobotLease()
    await lease.acquire("dex", "gui", "rme_control")
    gate = ControlGate(lease)
    result = await gate.process("dex", targets([1.2] * 13), JOINTS, LIMITS, owner="gui")
    assert not result.allowed
    assert "限位" in result.reason
