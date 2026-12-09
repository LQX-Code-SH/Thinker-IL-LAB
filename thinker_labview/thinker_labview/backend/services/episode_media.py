"""PyAV 单帧解码、缩略图与关节轨迹提取。"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

from thinker_labview.backend.services.dataset_service import DatasetService, dataset_service


class EpisodeMedia:
    def __init__(self, datasets: DatasetService) -> None:
        self._datasets = datasets

    @lru_cache(maxsize=128)
    def frame_offset(self, parquet: str, episode_index: int) -> int:
        """单文件 parquet 中 episode 的起始全局帧号。"""
        try:
            import pyarrow.parquet as pq
        except ImportError:
            return 0
        column = pq.read_table(parquet, columns=["episode_index"]).column("episode_index").to_pylist()
        for offset, value in enumerate(column):
            if int(value) == episode_index:
                return offset
        return 0

    def frame_bytes(
        self,
        video: Path,
        global_frame: int,
        fps: int = 30,
        width: int | None = None,
        height: int | None = None,
    ) -> bytes | None:
        try:
            import av
        except ImportError:
            print("[episode_media] PyAV 未安装，无法解码视频帧")
            return None
        with av.open(str(video)) as container:
            stream = container.streams.video[0]
            target_time = global_frame / max(fps, 1)
            timestamp = int(target_time / float(stream.time_base))
            container.seek(timestamp, backward=True, stream=stream)
            for frame in container.decode(stream):
                if frame.pts is None:
                    continue
                frame_time = float(frame.pts * stream.time_base)
                if frame_time < target_time - 1.0 / max(fps, 1):
                    continue
                image = frame.to_image()
                if width and height:
                    image = image.resize((width, height))
                import io

                buffer = io.BytesIO()
                image.save(buffer, format="JPEG", quality=82)
                return buffer.getvalue()
        return None

    @lru_cache(maxsize=256)
    def thumbnail_bytes(self, video: str, global_frame: int, fps: int) -> bytes | None:
        return self.frame_bytes(Path(video), global_frame, fps, width=160, height=90)

    def motion(self, dataset: str, episode_index: int) -> dict[str, object]:
        """从 parquet 读取 observation.state，按 200 点降采样返回轨迹。"""
        info = self._datasets.info(dataset)
        parquet = self._datasets.data_file(dataset)
        if info is None or parquet is None:
            return {}
        try:
            import pyarrow.parquet as pq
        except ImportError:
            return {}
        offset = self.frame_offset(str(parquet), episode_index)
        table = pq.read_table(parquet, columns=["observation.state"])
        values = table.column("observation.state").to_pylist()
        frames = values[offset : offset + self._episode_length(str(parquet), episode_index)]
        step = max(1, len(frames) // 200)
        sampled = [list(map(float, frame)) for frame in frames[::step]]
        return {
            "dataset": dataset,
            "episode_index": episode_index,
            "joint_names": info.joint_names,
            "frame_count": len(frames),
            "values": sampled,
        }

    @lru_cache(maxsize=128)
    def _episode_length(self, parquet: str, episode_index: int) -> int:
        try:
            import pyarrow.parquet as pq
        except ImportError:
            return 0
        column = pq.read_table(parquet, columns=["episode_index"]).column("episode_index").to_pylist()
        return sum(1 for value in column if int(value) == episode_index)


episode_media = EpisodeMedia(dataset_service)
