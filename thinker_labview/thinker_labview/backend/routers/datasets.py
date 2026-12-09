"""数据集、episode、帧、缩略图与视频接口。"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, Response

from thinker_labview.backend.schemas import DatasetInfo, EpisodeInfo
from thinker_labview.backend.services.dataset_service import dataset_service
from thinker_labview.backend.services.episode_media import episode_media

router = APIRouter(prefix="/datasets", tags=["datasets"])


def _valid_name(name: str) -> bool:
    return name not in {"", ".", ".."} and "/" not in name and "\\" not in name


@router.get("", response_model=list[DatasetInfo])
async def list_datasets() -> list[DatasetInfo]:
    return dataset_service.list()


@router.get("/{name}", response_model=DatasetInfo)
async def dataset_info(name: str) -> DatasetInfo:
    info = dataset_service.info(name) if _valid_name(name) else None
    if info is None:
        raise HTTPException(status_code=404, detail=f"数据集不存在: {name}")
    return info


@router.get("/{name}/episodes", response_model=list[EpisodeInfo])
async def episodes(name: str) -> list[EpisodeInfo]:
    if not _valid_name(name):
        raise HTTPException(status_code=400, detail="无效的数据集名称")
    return dataset_service.episodes(name)


def _media_context(name: str, episode: int) -> tuple[str, int, str]:
    info = dataset_service.info(name)
    if info is None or not info.cameras:
        raise HTTPException(status_code=404, detail="数据集或相机不存在")
    parquet = dataset_service.data_file(name)
    video = dataset_service.video_file(name, info.cameras[0])
    if parquet is None or video is None:
        raise HTTPException(status_code=404, detail="数据集视频或索引文件不存在")
    return str(parquet), info.fps, str(video)


@router.get("/{name}/episodes/{episode}/thumbnail")
async def thumbnail(name: str, episode: int) -> Response:
    parquet, fps, video = _media_context(name, episode)
    offset = episode_media.frame_offset(parquet, episode)
    data = episode_media.thumbnail_bytes(video, offset, fps)
    if data is None:
        raise HTTPException(status_code=404, detail="缩略图解码失败")
    return Response(content=data, media_type="image/jpeg")


@router.get("/{name}/episodes/{episode}/frame/{frame}")
async def frame(name: str, episode: int, frame: int) -> Response:
    parquet, fps, video = _media_context(name, episode)
    offset = episode_media.frame_offset(parquet, episode)
    from pathlib import Path

    data = episode_media.frame_bytes(Path(video), offset + frame, fps)
    if data is None:
        raise HTTPException(status_code=404, detail="视频帧解码失败")
    return Response(content=data, media_type="image/jpeg")


@router.get("/{name}/episodes/{episode}/motion")
async def motion(name: str, episode: int) -> dict[str, object]:
    return episode_media.motion(name, episode)


@router.get("/{name}/episodes/{episode}/video")
async def video(name: str, episode: int) -> FileResponse:
    _, _, path = _media_context(name, episode)
    return FileResponse(path, media_type="video/mp4")
