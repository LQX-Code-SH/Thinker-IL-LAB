import json
from pathlib import Path

import pytest

from thinker_labview.backend.services.profile_service import DEFAULT_DEX_PROFILE
from thinker_labview.backend.services.rme_recorder import RmeRecorder

JOINTS = DEFAULT_DEX_PROFILE.joint_names


async def fake_status(robot_id: str) -> dict[str, object]:
    return {"joint_positions": [0.1] * 13}


async def fake_camera(robot_id: str) -> bytes | None:
    return None


@pytest.mark.asyncio
async def test_record_capture_and_state_delta(tmp_path: Path) -> None:
    recorder = RmeRecorder(root=tmp_path, status_fn=fake_status, camera_fn=fake_camera)
    await recorder.start("dex", "demo", "pick", 30, 5)

    captured = {"type": "joint_targets", "targets": [0.2] * 13}
    assert await recorder.record(captured, JOINTS)
    assert recorder.status().action_source == "capture"

    assert await recorder.record({"type": "status"}, JOINTS)
    assert recorder.status().action_source == "state_delta"
    assert recorder.status().warning is not None

    result = await recorder.stop()
    assert result.recording is False
    info = json.loads((tmp_path / "demo" / "meta" / "info.json").read_text(encoding="utf-8"))
    assert info["total_frames"] == 2
    assert info["warning"] is not None


@pytest.mark.asyncio
async def test_rerecord_discards_frames(tmp_path: Path) -> None:
    recorder = RmeRecorder(root=tmp_path, status_fn=fake_status, camera_fn=fake_camera)
    await recorder.start("dex", "demo", "pick", 30, 5)
    await recorder.record({"type": "joint_targets", "targets": [0.2] * 13}, JOINTS)
    recorder.rerecord()
    await recorder.record({"type": "joint_targets", "targets": [0.3] * 13}, JOINTS)
    assert recorder.status().frames == 1
