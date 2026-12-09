"""四机型 profile 加载、缓存与关节映射校验。"""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

from thinker_labview.backend.config import settings
from thinker_labview.backend.schemas import RobotProfile

DEX_JOINTS = [
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow_pitch",
    "right_wrist_yaw",
    "right_wrist_pitch",
    "right_wrist_roll",
    "right_thumb_proximal",
    "right_thumb_metacarpal",
    "right_index_proximal",
    "right_middle_proximal",
    "right_ring_proximal",
    "right_pinky_proximal",
]


class ProfileService:
    def __init__(self, directory: Path | None = None) -> None:
        self._directory = directory or settings.profile_dir

    @lru_cache(maxsize=16)
    def get(self, robot_id: str) -> RobotProfile | None:
        path = self._directory / f"{robot_id}.json"
        if not path.exists():
            return None
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            return RobotProfile.model_validate(data)
        except (OSError, ValueError) as exc:
            print(f"[profile_service] profile 读取失败 {path}: {exc}")
            return None

    def list(self) -> list[RobotProfile]:
        if not self._directory.exists():
            return []
        return [
            profile
            for path in sorted(self._directory.glob("*.json"))
            if (profile := self.get(path.stem)) is not None
        ]


profile_service = ProfileService()

DEFAULT_DEX_PROFILE = RobotProfile(
    robot_id="tienkung_dex",
    display_name="TienKung Dex",
    transport="rme",
    execution_target=settings.execution_target,
    rme_model="tienkung_dex",
    rme_device_id="tienkung_dex",
    hand_type="brainco_6",
    action_dim=13,
    joint_names=DEX_JOINTS,
    camera_bindings={"head": "/ob_camera_head/color/image_raw"},
    safety_limits={"min": [-3.14] * 13, "max": [3.14] * 13},
    maturity="dry_run",
)
