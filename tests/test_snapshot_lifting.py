"""The measured mask erosion must not be followed by native relative erosion."""

from types import SimpleNamespace
from unittest.mock import patch

import pytest

pytest.importorskip("dimos")

from openyam_coordinator_agentic.dense_scene_registration import SnapshotImageDetections3DPC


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
