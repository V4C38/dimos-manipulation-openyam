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
    assert validate_cloud([[1, 2, 3]]) == [[1., 2., 3.]]
    for value in ([[float("nan"), 0, 0]], [[0, 0, 0]] * 4001):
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
    cloud = store.put("spatial_cloud", "cloud", "1", {"points": [[0, 0, 0]] * 4000})
    assert store.get("spatial_cloud", cloud) is not None


def test_scene_and_server_preview_compact_through_existing_lane() -> None:
    store = BulkAssetStore()
    scene = store.compact({"type": "spatial_scene", "scene_revision": 1,
                           "objects": [object_wire()], "points": [[0, 0, 0]]})
    assert "objects" not in scene and "points" not in scene
    assert store.get("spatial_objects", scene["objects_ref"]) is not None
    assert store.get("spatial_cloud", scene["cloud_ref"]) is not None
    preview = store.compact({"type": "motion_preview", "plan_id": "p",
                             "trajectory": [{"joints": {"j1": 0}, "time": 0}]})
    assert "trajectory" not in preview
    assert store.get("trajectory", preview["trajectory_ref"]) is not None
