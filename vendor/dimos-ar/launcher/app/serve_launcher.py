"""Run the local launcher and open its page after this server is listening."""

from __future__ import annotations

import asyncio
import logging
import os
import shutil
import sys
from datetime import UTC, datetime
from types import FrameType

import uvicorn

HOST = "127.0.0.1"
PORT = 8790
logger = logging.getLogger("uvicorn.error")


class LauncherServer(uvicorn.Server):
    def handle_exit(self, sig: int, frame: FrameType | None) -> None:
        logger.info(
            "Launcher shutdown requested at %s pid=%s parent=%s signal=%s",
            datetime.now(UTC).isoformat(), os.getpid(), os.getppid(), sig,
        )
        super().handle_exit(sig, frame)


async def serve() -> None:
    server = LauncherServer(
        uvicorn.Config("app:create_app", factory=True, host=HOST, port=PORT, timeout_graceful_shutdown=2)
    )
    logger.info("Launcher started at %s pid=%s parent=%s",
                datetime.now(UTC).isoformat(), os.getpid(), os.getppid())
    task = asyncio.create_task(server.serve())
    while not server.started and not task.done():
        await asyncio.sleep(0.05)
    if server.started and (opener := shutil.which("open")):
        try:
            await asyncio.create_subprocess_exec(opener, f"http://{HOST}:{PORT}")
        except OSError as exc:
            print(f"Could not open launcher in the browser: {exc}", file=sys.stderr)
    await task


if __name__ == "__main__":
    asyncio.run(serve())
