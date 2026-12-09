from pathlib import Path

import pytest

from thinker_labview.backend.services.dataset_service import DatasetService, dataset_service
from thinker_labview.backend.services.episode_media import EpisodeMedia

DATASET = "tienkung_dex_real_pick_apple_brainco_13d"


def test_video_file_layout() -> None:
    video = dataset_service.video_file(DATASET, "head")
    assert video is not None
    assert video.name == "file-000.mp4"
    assert video.exists()


@pytest.mark.skipif(dataset_service.data_file(DATASET) is None, reason="数据集未就位")
def test_frame_offset_and_motion() -> None:
    pytest.importorskip("pyarrow")
    parquet = dataset_service.data_file(DATASET)
    assert parquet is not None
    media = EpisodeMedia(DatasetService())
    assert media.frame_offset(str(parquet), 0) == 0
    motion = media.motion(DATASET, 0)
    assert motion["frame_count"] > 0
    assert len(motion["joint_names"]) == 13


@pytest.mark.skipif(dataset_service.video_file(DATASET, "head") is None, reason="视频未就位")
def test_frame_decode() -> None:
    pytest.importorskip("av")
    video = dataset_service.video_file(DATASET, "head")
    assert video is not None
    media = EpisodeMedia(DatasetService())
    data = media.frame_bytes(Path(video), 0, 30, width=160, height=90)
    assert data is not None
    assert data.startswith(b"\xff\xd8")
