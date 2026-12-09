import pytest

from thinker_labview.backend.robot.control_gate import ControlGate
from thinker_labview.backend.robot.lease import RobotLease
from thinker_labview.backend.robot.rme_device import RmeRobotDevice
from thinker_labview.backend.services.profile_service import DEFAULT_DEX_PROFILE

JOINTS = DEFAULT_DEX_PROFILE.joint_names


async def fake_status(robot_id: str) -> dict[str, object]:
    return {"joint_positions": [0.0] * 13, "images": {}}


@pytest.mark.asyncio
async def test_device_requires_lease_and_gate() -> None:
    lease = RobotLease()
    gate = ControlGate(lease)
    device = RmeRobotDevice("dex", "policy", lease, gate, DEFAULT_DEX_PROFILE, fake_status)

    allowed, _ = await device.send_action([0.5] * 13)
    assert allowed is False

    assert await device.connect("deploying")
    observation = await device.get_observation()
    assert observation["observation.state"] == [0.0] * 13
    allowed, reason = await device.send_action([0.5] * 13)
    assert allowed is True
    assert reason == "已放行"

    await lease.set_estop("dex", True)
    allowed, _ = await device.send_action([0.5] * 13)
    assert allowed is False
    await lease.set_estop("dex", False)
    assert await device.connect("deploying")
    assert await device.disconnect()
