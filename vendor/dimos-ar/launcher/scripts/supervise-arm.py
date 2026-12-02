"""Keep the coordinator alive while an orderly stop attempts to park the arm."""

from __future__ import annotations

import asyncio
from datetime import UTC, datetime
import json
import os
import signal
import sys
import time

from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed


def lifecycle(message: str) -> None:
    print(f"Arm supervisor {datetime.now(UTC).isoformat()} pid={os.getpid()} {message}", flush=True)


async def prepare_shutdown(*, supported_reset_only: bool = False) -> bool:
    """Use compact v2 control facts; parking requires no visual model assets."""
    bulk_task: asyncio.Task[None] | None = None
    try:
        async with asyncio.timeout(6 if supported_reset_only else 60):
            async with connect("ws://127.0.0.1:8787", max_size=64 * 1024) as ws:
                await ws.send(
                    json.dumps({"type": "hello_request", "protocol_version": 2, "ts_client": time.time()})
                )
                hello = False
                state = None
                arm = None
                sent = False
                async for raw in ws:
                    if not isinstance(raw, str):
                        continue
                    for line in raw.splitlines():
                        message = json.loads(line)
                        if message.get("type") == "hello":
                            if message.get("protocol_version") != 2:
                                raise ValueError("shutdown requires protocol v2")
                            hello = True
                            from urllib.parse import urljoin

                            async def hold_bulk(info=message):
                                url = urljoin(
                                    "ws://127.0.0.1:8787/", info["bulk_url"]
                                )
                                async with connect(url, max_size=64 * 1024) as bulk:
                                    await bulk.send(
                                        json.dumps(
                                            {
                                                "type": "bulk_hello_request",
                                                "protocol_version": 2,
                                                "client_id": info["client_id"],
                                                "token": info["bulk_token"],
                                            }
                                        )
                                    )
                                    async for _record in bulk:
                                        pass  # Visual assets are not needed for parking.

                            bulk_task = asyncio.create_task(hold_bulk())
                        elif message.get("type") == "interaction_state":
                            state = message
                        elif message.get("type") == "manipulation_state":
                            arm = message
                        if hello and state and arm and not sent:
                            if arm.get("stopped"):
                                lifecycle("parking skipped: E-stop active")
                                return False
                            if supported_reset_only and arm.get("supported_reset_shutdown") is not True:
                                if arm.get("available") is not True:
                                    continue
                                lifecycle("shutdown not confirmed: expected the OpenYAM recovery runtime")
                                return False
                            if (
                                state.get("mode") != "manual"
                                or state.get("authority") is not None
                                or state.get("motion_busy")
                            ):
                                lifecycle("parking skipped: motion or controls active")
                                return False
                            groups = arm.get("groups") or []
                            if not groups:
                                continue
                            sent = True
                            if supported_reset_only:
                                lifecycle("verifying the supported Reset position")
                            else:
                                lifecycle("parking started (maximum 60 seconds)")
                            await ws.send(
                                json.dumps(
                                    {
                                        "type": "manipulation_request",
                                        "request_id": "shutdown-zero",
                                        "action": "prepare_shutdown",
                                        "group_id": groups[0]["id"],
                                        "epoch": state["epoch"],
                                        "speed_scale": 0.2,
                                    }
                                )
                            )
                        if sent and message.get("request_id") == "shutdown-zero":
                            lifecycle(
                                f"parking result status={message.get('status')!r} "
                                f"quiescent={message.get('quiescent') is True} "
                                f"message={message.get('message')!r}"
                            )
                            return message.get("status") == "completed" and message.get("quiescent") is True
    except (OSError, TimeoutError, ValueError, TypeError, KeyError, ConnectionClosed) as exc:
        lifecycle(
            f"parking unconfirmed: {type(exc).__name__}: "
            f"{str(exc) or 'no parking response within 60 seconds'}."
        )
    finally:
        if bulk_task is not None:
            bulk_task.cancel()
            await asyncio.gather(bulk_task, return_exceptions=True)
    return False


async def main(command: list[str]) -> int:
    child = await asyncio.create_subprocess_exec(*command, start_new_session=True)
    if sys.platform == "darwin" and os.environ.get("DIMOS_AR_LAUNCHER_KEEP_AWAKE") == "1":
        try:
            asyncio.create_task((await asyncio.create_subprocess_exec(
                "/usr/bin/caffeinate", "-i", "-w", str(child.pid),
                stdin=asyncio.subprocess.DEVNULL,
                stdout=asyncio.subprocess.DEVNULL,
                stderr=asyncio.subprocess.DEVNULL,
            )).wait())
        except OSError as exc:
            print(f"Idle sleep inhibition unavailable: {exc}", file=sys.stderr, flush=True)
    requested = asyncio.Event()
    loop = asyncio.get_running_loop()

    def request_stop(sig: signal.Signals) -> None:
        lifecycle(f"shutdown requested signal={sig.name} child={child.pid}")
        requested.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, request_stop, sig)
    lifecycle(f"started child={child.pid}")
    exited = asyncio.create_task(child.wait())
    stopping = asyncio.create_task(requested.wait())
    await asyncio.wait({exited, stopping}, return_when=asyncio.FIRST_COMPLETED)
    if child.returncode is None:
        parking = asyncio.create_task(prepare_shutdown())
        await asyncio.wait({parking, exited}, return_when=asyncio.FIRST_COMPLETED)
        if child.returncode is not None:
            parking.cancel()
            await asyncio.gather(parking, return_exceptions=True)
        else:
            try:
                await parking
            finally:
                try:
                    lifecycle(f"sending SIGINT to child={child.pid}")
                    os.killpg(child.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    grace = float(os.environ.get("DIMOS_STOP_GRACE_SECONDS", "60"))
                    await asyncio.wait_for(asyncio.shield(exited), grace)
                except TimeoutError:
                    lifecycle(f"child={child.pid} shutdown timed out; sending SIGKILL")
                    os.killpg(child.pid, signal.SIGKILL)
                    await exited
    stopping.cancel()
    lifecycle(f"child={child.pid} exited returncode={child.returncode} requested={requested.is_set()}")
    return child.returncode or 0


if __name__ == "__main__":
    args = sys.argv[1:]
    if args == ["--supported-reset-shutdown"]:
        raise SystemExit(0 if asyncio.run(prepare_shutdown(supported_reset_only=True)) else 1)
    if args and args[0] == "--":
        args.pop(0)
    raise SystemExit(asyncio.run(main(args)))
