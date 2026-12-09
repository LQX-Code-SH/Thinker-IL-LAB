import pytest

from thinker_labview.backend.robot.lease import RobotLease


@pytest.mark.asyncio
async def test_acquire_release_and_mutex() -> None:
    lease = RobotLease()
    assert await lease.acquire("dex", "rme-gui", "rme_control")
    assert not await lease.acquire("dex", "deployer", "deploying")
    info = await lease.info("dex")
    assert info["owner"] == "rme-gui"
    assert info["can_control"] is False

    assert await lease.release("dex", "rme-gui")
    assert await lease.acquire("dex", "deployer", "deploying")
    assert (await lease.info("dex"))["state"] == "deploying"


@pytest.mark.asyncio
async def test_estop_blocks_all_owners() -> None:
    lease = RobotLease()
    await lease.acquire("dex", "rme-gui", "rme_control")
    await lease.set_estop("dex", True)
    info = await lease.info("dex")
    assert info["state"] == "estopped"
    assert await lease.can_control("dex", "rme-gui") is False
    assert not await lease.acquire("dex", "deployer", "deploying")

    await lease.set_estop("dex", False)
    assert (await lease.info("dex"))["state"] == "idle"
