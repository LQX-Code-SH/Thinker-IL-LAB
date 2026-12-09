"""LeRobot v3 数据集扫描、info 解析与 episode 查询。"""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

from thinker_labview.backend.config import settings
from thinker_labview.backend.schemas import DatasetInfo, EpisodeInfo


class DatasetService:
    """只读 meta/info.json 与 parquet 索引，不导入 torch。"""

    def __init__(self, root: Path | None = None) -> None:
        self._root = root or settings.data_dir

    @lru_cache(maxsize=32)
    def info(self, name: str) -> DatasetInfo | None:
        path = self._root / name / "meta" / "info.json"
        if not path.exists():
            return None
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            print(f"[dataset_service] info 读取失败 {path}: {exc}")
            return None
        features = data.get("features", {})
        state_shape = features.get("observation.state", {}).get("shape", [0])
        action_shape = features.get("action", {}).get("shape", [0])
        cameras = sorted(
            key.replace("observation.images.", "")
            for key in features
            if key.startswith("observation.images.")
        )
        return DatasetInfo(
            name=name,
            path=str(self._root / name),
            codebase_version=str(data.get("codebase_version", "unknown")),
            fps=int(data.get("fps", 0)),
            total_episodes=int(data.get("total_episodes", 0)),
            total_frames=int(data.get("total_frames", 0)),
            robot_type=str(data.get("robot_type", "unknown")),
            observation_dim=int(state_shape[0]) if state_shape else 0,
            action_dim=int(action_shape[0]) if action_shape else 0,
            cameras=cameras,
            joint_names=[str(name) for name in features.get("observation.state", {}).get("names") or []],
        )

    def list(self) -> list[DatasetInfo]:
        if not self._root.exists():
            return []
        result = [self.info(path.name) for path in sorted(self._root.iterdir()) if path.is_dir()]
        return [item for item in result if item is not None]

    def data_file(self, name: str) -> Path | None:
        candidate = self._root / name / "data" / "chunk-000" / "file-000.parquet"
        return candidate if candidate.exists() else None

    def video_file(self, name: str, camera: str) -> Path | None:
        candidate = self._root / name / "videos" / f"observation.images.{camera}" / "chunk-000" / "file-000.mp4"
        return candidate if candidate.exists() else None

    def episodes(self, name: str) -> list[EpisodeInfo]:
        info = self.info(name)
        parquet = self.data_file(name)
        if info is None or parquet is None:
            return []
        try:
            import pyarrow.parquet as pq
        except ImportError:
            print("[dataset_service] pyarrow 未安装，无法读取 episode 索引")
            return []
        table = pq.read_table(parquet, columns=["episode_index", "frame_index"])
        episodes_index = table.column("episode_index").to_pylist()
        counts: dict[int, int] = {}
        for value in episodes_index:
            counts[int(value)] = counts.get(int(value), 0) + 1
        return [
            EpisodeInfo(
                episode_index=index,
                num_frames=count,
                duration_sec=round(count / info.fps, 3) if info.fps else 0.0,
                video_path=str(self.video_file(name, info.cameras[0])) if info.cameras else None,
                thumbnail_url=f"/api/v1/datasets/{name}/episodes/{index}/thumbnail",
            )
            for index, count in sorted(counts.items())
        ]


dataset_service = DatasetService()
