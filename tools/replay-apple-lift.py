"""Measure visible apple surface height in the saved fixed-camera RGB-D replay."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    pose = json.loads((args.recording / "camera-pose.json").read_text())
    rotation = Rotation.from_quat(pose["orientation"])
    origin = np.asarray(pose["position"])

    for frame in sorted(args.recording.glob("*.npz")):
        with np.load(frame) as data:
            color = cv2.imdecode(data["jpeg"], cv2.IMREAD_COLOR)
            depth = data["depth"] * 0.001
            intrinsics = data["K"]
        # This crop and color selection are specific to the November 30 apple replay.
        blue, green, red = color[100:520, 420:1050].transpose(2, 0, 1)
        candidate_depth = depth[100:520, 420:1050]
        rows, columns = np.where(
            (red > 1.25 * green) & (red > 1.4 * blue)
            & (candidate_depth > 0.15) & (candidate_depth < 0.7)
        )
        if not len(rows):
            raise ValueError(f"No visible apple pixels in {frame.name}")
        y, x = rows + 100, columns + 420
        z = depth[y, x]
        optical = np.column_stack((
            (x - intrinsics[0, 2]) * z / intrinsics[0, 0],
            (y - intrinsics[1, 2]) * z / intrinsics[1, 1],
            z,
        ))
        world = rotation.apply(optical) + origin
        height_mm = np.quantile(world[:, 2], [0.1, 0.5, 0.9]) * 1000
        print(json.dumps({
            "frame": frame.stem, "pixels": len(rows),
            "height_mm_p10_p50_p90": height_mm.round(2).tolist(),
        }))


if __name__ == "__main__":
    main()
