"""Record OpenYAM motor-disable commands with a passive Linux SocketCAN listener."""

from argparse import ArgumentParser
import json
from pathlib import Path
import signal
import socket
import struct
import time
from typing import Any

CAN_FRAME = struct.Struct("=IB3x8s")
MOTOR_IDS = frozenset((1, 2, 3, 4, 5, 6, 8))


def disable_motor_id(data: bytes) -> int | None:
    can_id, length, payload = CAN_FRAME.unpack(data)
    if can_id in MOTOR_IDS and payload[:length] in (b"\xff" * 7 + b"\xfd", b"\xfd"):
        return int(can_id)
    return None


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    stopped = False

    def stop(_number: int, _frame: Any) -> None:
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    observed: set[int] = set()
    with (
        socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus,
        args.output.open("x", buffering=1) as output,
    ):
        def event(kind: str, **fields: Any) -> None:
            print(json.dumps({"at": time.time(), "event": kind, **fields}), file=output)

        bus.bind((args.interface,))
        bus.settimeout(.5)
        event("monitoring", interface=args.interface, expected_motor_ids=sorted(MOTOR_IDS))
        print(f"Monitoring disable commands on {args.interface}", flush=True)
        while not stopped:
            try:
                data = bus.recv(CAN_FRAME.size)
            except TimeoutError:
                continue
            motor_id = disable_motor_id(data)
            if motor_id is not None:
                observed.add(motor_id)
                event("disable_command", motor_id=motor_id)
        event(
            "observation_ended",
            observed_motor_ids=sorted(observed),
            missing_motor_ids=sorted(MOTOR_IDS - observed),
        )


if __name__ == "__main__":
    main()
