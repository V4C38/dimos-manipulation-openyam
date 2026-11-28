from __future__ import annotations

import json

import pytest

from dimos.ar.replication.spatial_objects import (
    MotionPreviewReceiptRequest,
    SpatialIntentRequest,
    validate_cloud,
    validate_objects,
)
from dimos.ar.websocket.bulk import BulkAssetStore
from dimos.ar.websocket.protocol import decode_hello_request, decode_inbound


def object_wire() -> dict:
    return {"object_id": "box", "observation_revision": 2, "label": "box",
                "position": [0, 0, 1], "orientation": [0, 0, 0, 1], "size": [.1, .2, .3],
                "timestamp": 2., "state": "observed"}


def test_bounded_unique_catalog() -> None:
    assert len(validate_objects([object_wire()])) == 1
    with pytest.raises(ValueError):
        validate_objects([object_wire(), object_wire()])
    with pytest.raises(ValueError):
        validate_objects([object_wire()] * 257)
    with pytest.raises(ValueError):
        validate_objects([{**object_wire(), "orientation": [0, 0, 0, 0]}])


def test_cloud_finite_and_bounded() -> None:
    point = {"object_id": "box", "position": [1., 2., 3.], "height_m": 0.1}
    assert validate_cloud([point]) == [point]
    nonfinite = {**point, "position": [float("nan"), 0, 0]}
    for value in ([nonfinite], [point] * 4001):
        with pytest.raises(ValueError):
            validate_cloud(value)


def test_features_need_revision() -> None:
    hello = {"type": "hello_request", "protocol_version": 2, "ts_client": 1,
                 "client_features": ["motion_preview"]}
    with pytest.raises(ValueError):
        decode_hello_request(json.dumps(hello))
    assert decode_hello_request(json.dumps({**hello, "spatial_feature_revision": 1})).client_features == ("motion_preview",)


def test_requests_preserve_exact_identity() -> None:
    intent = {"type": "spatial_intent_request", "request_id": "r", "object_id": "o",
                  "observation_revision": 1, "target_revision": 2, "shared_frame_id": "map",
                  "odom_reference_id": "odom", "epoch": "epoch"}
    assert isinstance(decode_inbound(json.dumps(intent)), SpatialIntentRequest)
    assert decode_inbound(json.dumps({**intent, "action": "status"})).action == "status"
    receipt = {"type": "motion_preview_receipt_request", "preview_id": "p", "plan_id": "plan",
                   "task_id": "task", "task_generation": 4, "target_revision": 2, "scene_revision": 3,
                   "attachment_revision": 0, "model_signature": "model", "bulk_epoch": "bulk", "status": "completed"}
    assert isinstance(decode_inbound(json.dumps(receipt)), MotionPreviewReceiptRequest)
    with pytest.raises(ValueError):
        decode_inbound(json.dumps({**receipt, "task_generation": True}))


def test_bulk_spatial_assets_are_immutable_and_bounded() -> None:
    store = BulkAssetStore()
    ref = store.put("spatial_objects", "scene", "1", {"objects": [object_wire()]})
    asset = store.get("spatial_objects", ref)
    assert asset is not None and '"object_id":"box"' in asset.records[0]
    sample = {"object_id": "box", "position": [0, 0, 0], "height_m": 0.02}
    cloud = store.put("spatial_cloud", "cloud", "1", {"points": [sample] * 4000})
    assert store.get("spatial_cloud", cloud) is not None


def test_scene_and_server_preview_compact_through_existing_lane() -> None:
    store = BulkAssetStore()
    sample = {"object_id": "box", "position": [0, 0, 0], "height_m": 0.02}
    scene = store.compact({"type": "spatial_scene", "scene_revision": 1,
                           "objects": [object_wire()], "points": [sample]})
    assert "objects" not in scene and "points" not in scene
    assert store.get("spatial_objects", scene["objects_ref"]) is not None
    assert store.get("spatial_cloud", scene["cloud_ref"]) is not None
    samples = [{"time": 0, "positions": [0]}, {"time": 1, "positions": [1]}]
    preview = store.compact({"type": "motion_preview", "plan_id": "p", "trajectory": {
        "plan_id": "p", "joint_names": ["j1"], "duration": 1, "trajectory": samples,
    }})
    assert "trajectory" not in preview
    asset = store.get("trajectory", preview["trajectory_ref"])
    assert asset is not None
    assert json.loads(asset.records[0])["data"] == {
        "metadata": {"plan_id": "p", "joint_names": ["j1"], "duration": 1},
        "points": samples,
    }


def test_camera_depth_uses_a_separate_bounded_bulk_reference() -> None:
    store = BulkAssetStore()
    points = [[0.123, 0.234, 0.345]] * 2048
    view = store.compact({
        "type": "workbench_camera_view", "bench_top_z_m": -0.02, "depth_points": points,
    })
    assert "depth_points" not in view
    assert view["bench_top_z_m"] == -0.02
    asset = store.get("camera_depth", view["depth_ref"])
    assert asset is not None
    restored = [
        point for record in asset.records for point in json.loads(record)["data"].get("points", [])
    ]
    assert restored == points
    with pytest.raises(ValueError, match="point budget"):
        store.put("camera_depth", "camera_depth", "excess", {"points": [*points, points[0]]})
