"""Read-only SocketCAN inspection and construction of the official setup command."""

from __future__ import annotations

import asyncio
import json
import os
import shutil
import sys
from pathlib import Path
from typing import Any

INTERFACE = "can0"
BITRATE = 1_000_000
TX_QUEUE_LENGTH = 1_000
USB_DEVICES = Path("/sys/bus/usb/devices")


def unavailable(state: str, message: str, interface: str = INTERFACE) -> dict[str, Any]:
    return {"interface": interface, "ready": False, "state": state, "message": message}


def inspect_link(links: list[dict[str, Any]], interface: str = INTERFACE) -> dict[str, Any]:
    link = next((item for item in links if item.get("ifname") == interface), None)
    if link is None:
        return unavailable("missing", f"Connect the CAN adapter; {interface} was not found.", interface)
    info = link.get("linkinfo", {})
    data = info.get("info_data", {})
    bitrate = data.get("bittiming", {}).get("bitrate")
    queue = link.get("txqlen")
    result = {
        "interface": interface,
        "bitrate": bitrate,
        "txqueuelen": queue,
        "bus_state": data.get("state"),
        "ready": False,
    }
    if info.get("info_kind") != "can":
        return {
            **result,
            "state": "error",
            "message": f"{interface} is not a SocketCAN interface.",
        }
    if "UP" not in link.get("flags", []):
        return {
            **result,
            "state": "down",
            "message": f"{interface} is down. Set up CAN to continue.",
        }
    if bitrate != BITRATE or queue != TX_QUEUE_LENGTH:
        return {
            **result,
            "state": "unconfigured",
            "message": f"{interface} needs 1 Mbit/s and a transmit queue of 1000.",
        }
    if data.get("state") in {"BUS-OFF", "STOPPED", "SLEEPING"}:
        return {
            **result,
            "state": "bus_off",
            "message": "CAN bus is not operational. Check the adapter and arm connection.",
        }
    return {
        **result,
        "ready": True,
        "state": "ready",
        "message": f"{interface} ready · 1 Mbit/s",
    }


def _stm32_dfu_present() -> bool:
    # The STM32 ROM reports a generic DFU identity shared by many devices.
    try:
        for vendor in USB_DEVICES.glob("*/idVendor"):
            try:
                if (
                    vendor.read_text().strip() == "0483"
                    and vendor.with_name("idProduct").read_text().strip() == "df11"
                ):
                    return True
            except OSError:
                # A USB device can vanish between enumeration and reads.
                continue
    except OSError:
        pass
    return False


async def check_can(interface: str = INTERFACE) -> dict[str, Any]:
    if sys.platform != "linux":
        return unavailable("error", "Live OpenYAM requires Linux with a configured SocketCAN interface.", interface)
    executable = shutil.which("ip")
    if executable is None:
        return unavailable("error", "Install iproute2 to check and configure CAN.", interface)
    proc = None
    try:
        proc = await asyncio.create_subprocess_exec(
            executable,
            "-details",
            "-json",
            "link",
            "show",
            "type",
            "can",
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE,
        )
        out, err = await asyncio.wait_for(proc.communicate(), timeout=3)
        if proc.returncode:
            return unavailable(
                "error",
                err.decode(errors="replace").strip()
                or "Cannot inspect CAN interfaces.",
                interface,
            )
        links = json.loads(out)
        if not isinstance(links, list):
            raise TypeError("Expected an interface list")
        status = inspect_link(links, interface)
        if status["state"] == "missing" and _stm32_dfu_present():
            return unavailable(
                "missing",
                f"{interface} is missing and a USB device is in STM32 bootloader mode. "
                "Unplug and reconnect the CAN adapter, then retry.",
                interface,
            )
        return status
    except (OSError, TimeoutError, ValueError, TypeError, AttributeError) as exc:
        return unavailable("error", f"Cannot inspect CAN: {exc}", interface)
    finally:
        if proc is not None and proc.returncode is None:
            proc.kill()
            await proc.wait()


def setup_command(python: str, interface: str = INTERFACE) -> list[str]:
    if sys.platform != "linux":
        raise ValueError("SocketCAN configuration is only available on Linux")
    if not Path(python).is_file():
        raise ValueError("Select an installed dimOS environment first")
    command = [
        python,
        "-c",
        "from dimos.cli.dimos import cli_main; cli_main()",
        "hardware",
        "can",
        "setup",
        interface,
    ]
    if os.geteuid() != 0:
        pkexec = shutil.which("pkexec")
        if pkexec is None:
            raise ValueError("Install polkit (pkexec) to use the administrator prompt")
        command.insert(0, pkexec)
    return command
