"""thinker-labview CLI 入口。"""

from __future__ import annotations

import argparse

import uvicorn

from thinker_labview.backend.config import settings


def main() -> None:
    parser = argparse.ArgumentParser(prog="thinker-labview", description="启动 Thinker-IL-LabView 控制台")
    parser.add_argument("--host", default=settings.host)
    parser.add_argument("--port", type=int, default=settings.port)
    parser.add_argument("--reload", action="store_true")
    args = parser.parse_args()
    uvicorn.run("thinker_labview.backend.app:app", host=args.host, port=args.port, reload=args.reload)


if __name__ == "__main__":
    main()
