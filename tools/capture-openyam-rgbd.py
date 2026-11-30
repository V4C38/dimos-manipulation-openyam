"""Passively record fresh synchronized OpenYAM RGB-D and live WebXR color."""

from argparse import ArgumentParser
import base64
from collections import deque
import json
from pathlib import Path
import signal
from threading import Event, Lock
import time

import cv2
import numpy as np

from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.zenohpubsub import Topic, ZenohPubSubBase


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--live-color", type=Path, required=True)
    parser.add_argument("--rgbd", type=Path, required=True)
    args = parser.parse_args()
    args.live_color.parent.mkdir(parents=True, exist_ok=True)
    args.rgbd.mkdir()
    color_temporary = args.live_color.with_suffix(".tmp")
    stopped = Event()
    signal.signal(signal.SIGINT, lambda _number, _frame: stopped.set())
    signal.signal(signal.SIGTERM, lambda _number, _frame: stopped.set())
    lock = Lock()
    colors: deque[Image] = deque(maxlen=12)
    depths: deque[Image] = deque(maxlen=12)
    infos: deque[CameraInfo] = deque(maxlen=12)

    def ingest_color(data, _topic):
        image = Image.lcm_decode(data)
        with lock:
            colors.append(image)

    def ingest_depth(data, _topic):
        image = Image.lcm_decode(data)
        with lock:
            depths.append(image)

    def ingest_info(data, _topic):
        info = CameraInfo.lcm_decode(data)
        with lock:
            infos.append(info)

    bus = ZenohPubSubBase()
    bus.start()
    last_depth = 0.0
    captured = 0
    try:
        bus.subscribe(Topic("dimos/color_image/**"), ingest_color)
        bus.subscribe(Topic("dimos/depth_image/**"), ingest_depth)
        bus.subscribe(Topic("dimos/camera_info/**"), ingest_info)
        print("Monitoring RGB-D and camera intrinsics", flush=True)
        while not stopped.wait(.16):
            with lock:
                depth = depths[-1] if depths else None
                available_colors = tuple(colors)
                available_infos = tuple(infos)
            if depth is None or depth.ts <= last_depth or not 0 <= time.time() - depth.ts < 1:
                continue
            info = next(
                (item for item in reversed(available_infos) if item.frame_id == depth.frame_id),
                None,
            )
            color = min(
                (item for item in available_colors if item.frame_id == depth.frame_id),
                key=lambda item: abs(item.ts - depth.ts),
                default=None,
            )
            if info is None or color is None or abs(color.ts - depth.ts) > .03:
                continue
            pixels = color.to_opencv()
            shape = (info.height, info.width)
            if pixels.shape[:2] != shape or depth.data.shape != shape:
                continue
            encoded, jpeg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 87])
            if not encoded:
                continue
            matrix = np.asarray(info.K).reshape(3, 3)
            target = args.rgbd / f"{depth.ts:.6f}.npz"
            temporary = target.with_suffix(".tmp")
            with temporary.open("wb") as stream:
                # Preserve native millimetre depth and its integer precision.
                np.savez_compressed(
                    stream, depth=depth.data, jpeg=jpeg, K=matrix,
                    depth_ts=depth.ts, color_ts=color.ts,
                )
            temporary.replace(target)
            color_temporary.write_text(json.dumps({
                "ts_capture": color.ts,
                "jpeg": base64.b64encode(jpeg).decode(),
                "intrinsics": {
                    "width": info.width, "height": info.height,
                    "fx": matrix[0, 0], "fy": matrix[1, 1],
                    "cx": matrix[0, 2], "cy": matrix[1, 2],
                    "distortion_model": "none", "distortion": [],
                },
            }))
            color_temporary.replace(args.live_color)
            captured += 1
            last_depth = depth.ts
    finally:
        bus.stop()
        print(f"Captured {captured} synchronized RGB-D frames", flush=True)


if __name__ == "__main__":
    main()
