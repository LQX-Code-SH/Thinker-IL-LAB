"""RME 状态与相机帧写入 LeRobot v3 的轻量录制器。"""

from __future__ import annotations

import io
import json
from pathlib import Path
from typing import Any, Awaitable, Callable

from thinker_labview.backend.config import settings
from thinker_labview.backend.robot.recorder import RecordEvent, RecordEventBus
from thinker_labview.backend.schemas import RecordStatus
from thinker_labview.backend.services.action_capture import ActionCapture

StatusFn = Callable[[str], Awaitable[dict[str, Any] | None]]
CameraFn = Callable[[str], Awaitable[bytes | None]]


class RmeRecorder:
    """录制由 RME 控制，状态来自 status，图像来自 camera channel。"""

    def __init__(
        self,
        root: Path | None = None,
        capture: ActionCapture | None = None,
        status_fn: StatusFn | None = None,
        camera_fn: CameraFn | None = None,
    ) -> None:
        self._root = root or settings.data_dir
        self._capture = capture or ActionCapture()
        self._events = RecordEventBus()
        self._status_fn = status_fn
        self._camera_fn = camera_fn
        self._recording = False
        self._robot_id = ""
        self._dataset_name = ""
        self._task_name = ""
        self._fps = 30
        self._max_frames = 1200
        self._frames: list[dict[str, Any]] = []
        self._images: list[bytes] = []
        self._warning: str | None = None
        self._action_source = "capture"

    async def start(self, robot_id: str, dataset_name: str, task_name: str, fps: int, max_frames: int,
                    rme_device_id: str = "") -> RecordStatus:
        self._robot_id = robot_id
        self._rme_device_id = rme_device_id or robot_id
        self._dataset_name = dataset_name
        self._task_name = task_name
        self._fps = fps
        self._max_frames = max_frames
        self._frames = []
        self._images = []
        self._warning = None
        self._capture.reset()
        self._recording = True
        return self.status()

    async def record(self, message: dict[str, Any], joint_names: list[str]) -> bool:
        if not self._recording or len(self._frames) >= self._max_frames:
            return False
        events = self._events.drain()
        if RecordEvent.RERECORD in events:
            self._frames = []
            self._images = []
            self._capture.reset()
        if RecordEvent.STOP in events or RecordEvent.EXIT_EARLY in events:
            await self.stop()
            return False

        status_fn = self._status_fn
        camera_fn = self._camera_fn
        if status_fn is None or camera_fn is None:
            from thinker_labview.backend.robot.rme_client import rme_client

            status_fn, camera_fn = rme_client.status, rme_client.camera_frame

        device_id = getattr(self, "_rme_device_id", "") or self._robot_id
        state_frame = await status_fn(device_id)
        image = await camera_fn(device_id)
        if state_frame is None:
            return False
        state = state_frame.get("joint_positions")
        joint_states = state_frame.get("jointStates")
        if isinstance(joint_states, dict) and joint_names:
            state = [joint_states.get(name, {}).get("position", 0.0) for name in joint_names]
        if not isinstance(state, list) or len(state) != len(joint_names):
            return False

        action, source = self._capture.capture(message, joint_names)
        if action is None:
            action = self._capture.state_delta([float(value) for value in state])
            source = "state_delta"
            self._warning = "未能捕获 RME GUI 控制消息，action 使用 state_delta 降级"
        self._action_source = source
        index = len(self._frames)
        self._frames.append(
            {
                "observation.state": [float(value) for value in state],
                "action": [float(value) for value in action],
                "episode_index": 0,
                "frame_index": index,
                "index": index,
                "task_index": 0,
                "timestamp": index / self._fps,
            }
        )
        if image is not None:
            self._images.append(image)
        return True

    async def stop(self) -> RecordStatus:
        if not self._recording:
            return self.status()
        self._recording = False
        if self._frames:
            self._write_v3()
        return self.status()

    def rerecord(self) -> None:
        self._events.emit(RecordEvent.RERECORD)

    def request_stop(self, exit_early: bool = False) -> None:
        self._events.emit(RecordEvent.EXIT_EARLY if exit_early else RecordEvent.STOP)

    def status(self) -> RecordStatus:
        return RecordStatus(
            recording=self._recording,
            robot_id=self._robot_id,
            dataset_name=self._dataset_name,
            frames=len(self._frames),
            action_source=self._action_source,
            warning=self._warning,
        )

    def _write_v3(self) -> None:
        """按 LeRobot v3 单文件布局落盘 parquet、mp4 与 info.json。"""
        base = self._root / self._dataset_name
        data_dir = base / "data" / "chunk-000"
        video_dir = base / "videos" / "observation.images.head" / "chunk-000"
        meta_dir = base / "meta"
        for directory in (data_dir, video_dir, meta_dir):
            directory.mkdir(parents=True, exist_ok=True)

        try:
            import pyarrow as pa
            import pyarrow.parquet as pq

            table = pa.Table.from_pylist(self._frames)
            pq.write_table(table, data_dir / "file-000.parquet")
        except ImportError:
            print("[rme_recorder] pyarrow 未安装，state/action 未能落盘")

        if self._images:
            try:
                import av
                import numpy as np
                from PIL import Image

                with av.open(str(video_dir / "file-000.mp4"), mode="w") as container:
                    stream = container.add_stream("libx264", rate=self._fps)
                    stream.width, stream.height = 640, 360
                    stream.pix_fmt = "yuv420p"
                    for raw in self._images:
                        image = Image.open(io.BytesIO(raw)).convert("RGB").resize((640, 360))
                        frame = av.VideoFrame.from_ndarray(np.asarray(image), format="rgb24")
                        for packet in stream.encode(frame):
                            container.mux(packet)
                    for packet in stream.encode():
                        container.mux(packet)
            except ImportError:
                print("[rme_recorder] PyAV/Pillow 未安装，图像未能落盘")

        info = {
            "codebase_version": "v3.0",
            "fps": self._fps,
            "features": {
                "observation.images.head": {
                    "dtype": "video",
                    "shape": [3, 360, 640],
                    "names": ["channels", "height", "width"],
                },
                "observation.state": {"dtype": "float32", "shape": [len(self._frames[0]["observation.state"])]},
                "action": {"dtype": "float32", "shape": [len(self._frames[0]["action"])]},
            },
            "total_episodes": 1,
            "total_frames": len(self._frames),
            "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
            "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
            "robot_type": self._robot_id,
            "task_name": self._task_name,
            "action_source": self._action_source,
        }
        if self._warning:
            info["warning"] = self._warning
        (meta_dir / "info.json").write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")


rme_recorder = RmeRecorder()
