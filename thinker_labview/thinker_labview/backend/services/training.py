"""LeRobot 训练命令构造与 docker exec 前缀。"""

from __future__ import annotations

from thinker_labview.backend.config import settings
from thinker_labview.backend.schemas import JobCreateRequest

DEFAULT_CONFIG = (
    "/ubt_IL/scripts/train/tienkung_dex/configs/"
    "train_config_tienkung_dex_real_pick_apple_brainco_13d.json"
)


def build_command(request: JobCreateRequest) -> list[str]:
    """生成容器内可执行的 LeRobot 训练命令。"""
    config = request.config_path or DEFAULT_CONFIG
    argv = [settings.train_python, "-m", "lerobot.scripts.lerobot_train", "--config_path", config]
    if request.dataset:
        argv += ["--dataset.repo_id", request.dataset]
        argv += ["--dataset.root", f"/ubt_IL/dataset/{request.dataset}"]
    output = request.output_dir or f"/ubt_IL/model/{request.dataset}_act"
    argv += ["--output_dir", output]
    if request.steps is not None:
        argv += ["--steps", str(request.steps)]
    if request.batch_size is not None:
        argv += ["--batch_size", str(request.batch_size)]
    if request.save_freq is not None:
        argv += ["--save_freq", str(request.save_freq)]
    if request.resume:
        argv += ["--resume", "true"]
    return argv


def with_container_prefix(argv: list[str]) -> list[str]:
    """把训练命令包进常驻训练容器。"""
    return ["docker", "exec", "-i", settings.train_container, *argv]
