"""The measured mask erosion must not be followed by native relative erosion."""

from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

pytest.importorskip("dimos")

from openyam_coordinator_agentic.dense_scene_registration import (
    SnapshotImageDetections3DPC,
    _record_scan_evidence,
)


def test_scan_evidence_pairs_original_and_eroded_masks(tmp_path):
    depth = SimpleNamespace(data=np.ones((2, 3), dtype=np.uint16), ts=1.05)
    color = SimpleNamespace(to_opencv=lambda: np.zeros((2, 3, 3), dtype=np.uint8), ts=1.04)
    info = SimpleNamespace(frame_id="optical", K=np.eye(3).ravel())
    raw = np.array([[1, 1, 1], [0, 0, 1]], dtype=float)
    eroded = np.array([[0, 1, 0], [0, 0, 0]], dtype=np.uint8)
    _record_scan_evidence(
        tmp_path, color, depth, info, SimpleNamespace(to_matrix=lambda: np.eye(4)),
        [SimpleNamespace(name="apple", mask=raw)], [SimpleNamespace(mask=eroded)],
    )
    with np.load(next(tmp_path.glob("scan-*.npz")), allow_pickle=False) as saved:
        assert saved["labels"].tolist() == ["apple"]
        assert saved["depth_ts"] == depth.ts
        assert saved["color_ts"] == color.ts
        np.testing.assert_array_equal(saved["depth"], depth.data)
        for name, mask in (("raw_masks", raw), ("eroded_masks", eroded)):
            restored = np.unpackbits(saved[name][0], count=mask.size).reshape(saved["mask_shape"])
            np.testing.assert_array_equal(restored, mask)


def test_lifting_disables_second_erosion_and_drops_empty_result():
    image = SimpleNamespace(ts=100)

    # ImageDetections iterates individual detections, not a historical cloud.
    class Batch:
        def __init__(self):
            self.image = image

        def __iter__(self):
            return iter(["first", "empty"])

    result = SimpleNamespace(ts=100)
    with patch(
        "openyam_coordinator_agentic.dense_scene_registration.Detection3DPC.from_depth",
        side_effect=[result, None],
    ) as lift:
        output = SnapshotImageDetections3DPC.from_depth(
            Batch(), "depth", "intrinsics", "transform", ["filter"]
        )
    assert output.detections == [result]
    assert lift.call_count == 2
    assert all(call.kwargs["mask_scale"] == 1.0 for call in lift.call_args_list)
