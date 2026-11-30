"""Camera-only stream cadence and catalog ordering through the actual provider/AR owners."""

import asyncio
from collections import deque
from importlib import import_module
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from dimos.ar.replication.spatial_intent import SpatialIntentBridge
from dimos.ar.replication.spatial_objects import SpatialScanRequest
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from openyam_coordinator_agentic import dense_scene_registration as scene
from openyam_coordinator_agentic.dense_scene_registration import DenseObjectSceneRegistrationModule
from openyam_coordinator_agentic.observation_registry import ObservationRegistry


def test_catalog_and_clear_omit_retained_pickup_geometry():
    registry = ObservationRegistry()
    camera_geometry = SimpleNamespace(
        pointcloud=PointCloud2.from_numpy(np.array([[0, 0, .1]], dtype=np.float32)),
    )
    observed, confirmed_held = registry.replace_labels(
        None, [("cup", (0.0, 0.0, 0.1), 10.0, camera_geometry),
               ("block", (0.1, 0.0, 0.1), 10.0, object())],
    )
    registry.set_state(confirmed_held.object_id, "held")
    frozen_rgbd = object()
    owner = SimpleNamespace(
        registry=registry, _scene_commit_lock=threading.RLock(), _cleared_at=0,
        _clear_revision=None, _latest_scene_snapshot=frozen_rgbd,
        config=SimpleNamespace(target_frame="world", support_plane_z_m=0), objects=Mock(),
        detections_3d=Mock(), pointcloud=Mock(),
        _describe=lambda observation: {"object_id": observation.object_id},
    )
    boxes, points = DenseObjectSceneRegistrationModule.get_spatial_scene(owner)
    assert boxes == [{"object_id": observed.object_id}]
    assert [point["object_id"] for point in points] == [observed.object_id]
    DenseObjectSceneRegistrationModule.clear_workbench_observations(owner)
    assert owner.objects.publish.call_args.args == ([],)
    assert len(owner.detections_3d.publish.call_args.args[0].detections) == 0
    assert len(owner.pointcloud.publish.call_args.args[0].points_f32()) == 0
    assert owner._clear_revision == registry.revision
    assert owner._latest_scene_snapshot is frozen_rgbd
    assert registry.resolve(confirmed_held.object_id).state == "held"
    assert DenseObjectSceneRegistrationModule.get_spatial_scene(owner) == ([], [])
    with pytest.raises(LookupError):
        registry.resolve(observed.object_id)


def test_delayed_catalog_cannot_repopulate_a_newer_clear():
    app = SpatialIntentBridge()
    app._initialize_spatial_intents()
    app._localization = SimpleNamespace(frames=SimpleNamespace(
        shared_frame_id="map", odom_reference_id="origin", T_map_native=np.eye(4),
    ))
    app._schedule_spatial = Mock()
    obj = {"object_id": "cup", "revision": 1, "label": "cup", "size": [.1, .1, .1],
           "position": [0, 0, .2], "orientation": [0, 0, 0, 1],
           "timestamp": 10., "state": "observed"}
    app.ar_publish_spatial_scene([], [], 2, 2)
    app.ar_publish_spatial_scene([obj], [], 1, None)
    assert app._schedule_spatial.call_count == 1
    assert app._spatial_scene_payload["objects"] == []
    assert app._spatial_scene_payload["clear_revision"] == 2
    app.ar_publish_spatial_scene([obj], [], 3, 2)
    assert app._spatial_scene_payload["objects"][0]["object_id"] == "cup"
    assert app._spatial_scene_payload["clear_revision"] == 2


def test_live_depth_is_sampled_and_paced_for_the_subscriber_only():
    async def verify():
        app = SpatialIntentBridge()
        app._initialize_spatial_intents()
        app._loop = asyncio.get_running_loop()
        app._localization = SimpleNamespace(
            frames=SimpleNamespace(shared_frame_id="map"), _clients={
                "subscribed": SimpleNamespace(active=True, alignment=True, seen_at=time.monotonic()),
                "other": SimpleNamespace(active=True, alignment=True, seen_at=time.monotonic()),
            },
        )
        selected = Mock()
        other = Mock()
        peers = {"subscribed": SimpleNamespace(bulk_token="A", bulk_peer=selected, retired=False),
                 "other": SimpleNamespace(bulk_token="B", bulk_peer=other, retired=False)}
        app._ws_server = SimpleNamespace(_connection=peers.get, bulk=SimpleNamespace(epoch="epoch"))
        calls = []

        def sample(after_ts):
            calls.append((time.monotonic(), after_ts))
            return {"depth_ts": 1. + after_ts, "depth_points": [[0, 0, .2]],
                    "bench_top_z_m": 0, "camera_intrinsics": {}, "camera_optical_pose": {}}

        app._spatial_scan = SimpleNamespace(ar_live_workbench_depth=sample)
        received = asyncio.Event()
        selected.workbench_depth.side_effect = lambda header, data: (
            received.set() if selected.workbench_depth.call_count >= 3 else None
        )
        try:
            app._set_workbench_depth_subscription(
                "subscribed", SpatialScanRequest("hover", action="depth"),
            )
            await asyncio.wait_for(received.wait(), 2)
            app._set_workbench_depth_subscription(
                "subscribed", SpatialScanRequest("hover", action="depth", enabled=False),
            )
            await asyncio.wait_for(app._workbench_depth_task, 1)
            assert all(right[0] - left[0] >= .19 for left, right in zip(calls, calls[1:]))
            assert [after for _, after in calls] == [0.0, 1.0, 2.0]
            assert selected.workbench_depth.call_args.args[0]["subscription_id"] == "hover"
            assert len(selected.workbench_depth.call_args.args[1]) == 12
            other.workbench_depth.assert_not_called()
            selected.clear_workbench_depth.assert_called_once()
        finally:
            app._workbench_depth_worker.close()
            app._workbench_clear_worker.close()

    asyncio.run(verify())


def test_clear_invalidates_a_scan_during_detector_inference(monkeypatch):
    # Finish the scan's lazy imports before timestamping its RGB-D frames and
    # starting the thread synchronization window.
    import_module("cv2")
    import_module("dimos.perception.detection.detectors.yoloe")
    started = threading.Event()
    release = threading.Event()

    class Detections:
        def __init__(self, image, detections):
            self.image = image
            self.detections = detections

        def __iter__(self):
            return iter(self.detections)

    def infer(image):
        started.set()
        if not release.wait(10):
            raise RuntimeError("test detector was not released")
        return Detections(image, [])

    point_cloud_snapshot = object()
    image = SimpleNamespace(ts=time.time(), shape=(10, 10), frame_id="camera")
    owner = SimpleNamespace(
        _scan_lock=threading.Lock(), _frames_lock=threading.Lock(),
        _scene_commit_lock=threading.RLock(), _cleared_at=0, _clear_revision=None,
        _latest_scene_snapshot=point_cloud_snapshot, registry=ObservationRegistry(),
        _detectors={True: SimpleNamespace(predict_image=infer)},
        _scan_frames=lambda: (image, image, image), tfbuffer=Mock(), config=SimpleNamespace(
            max_frame_age_s=5, max_rgb_depth_skew_s=.03, target_frame="world",
            object_outlier_neighbors=3, object_outlier_std_ratio=1.,
            bench_center_m=None, bench_size_m=None,
        ),
        objects=Mock(), detections_3d=Mock(), pointcloud=Mock(),
    )
    owner._scan_detector = DenseObjectSceneRegistrationModule._scan_detector.__get__(owner)
    owner._lift_scan_candidates = DenseObjectSceneRegistrationModule._lift_scan_candidates.__get__(owner)
    monkeypatch.setattr(scene.SnapshotImageDetections3DPC, "from_depth", lambda *a, **kw: [])
    failures = []

    def scan():
        try:
            DenseObjectSceneRegistrationModule._scan(owner, None, time.monotonic())
        except Exception as exc:
            failures.append(exc)

    worker = threading.Thread(target=scan)
    worker.start()
    try:
        assert started.wait(10), f"Detector did not start: {failures!r}"
        DenseObjectSceneRegistrationModule.clear_workbench_observations(owner)
    finally:
        release.set()
        worker.join(10)
    assert not worker.is_alive()
    assert [str(exc) for exc in failures] == ["Scan was cleared"]
    assert owner.objects.publish.call_count == 1
    assert owner._latest_scene_snapshot is point_cloud_snapshot


def test_scan_excludes_robot_base_flat_surfaces_and_scene_labels(monkeypatch):
    import_module("cv2")
    import_module("dimos.perception.detection.detectors.yoloe")

    class Detections:
        def __init__(self, image, detections):
            self.image = image
            self.detections = detections

        def __iter__(self):
            return iter(self.detections)

    image = SimpleNamespace(ts=time.time(), shape=(10, 10), frame_id="optical")
    offsets = np.column_stack((np.linspace(-0.015, 0.015, 12), np.zeros((12, 2))))
    detections = [
        SimpleNamespace(
            name=name,
            pointcloud=PointCloud2.from_numpy(offsets + center, "world", timestamp=image.ts),
            confidence=0.9, class_id=1, track_id=None, bbox=None,
        )
        for name, center in [
            ("base", (0.0, 0.0, 0.1)),
            ("above", (-0.14, 0.14, 0.4)),
            ("adjacent", (0.17, 0.12, 0.04)),
            ("below", (0.1, 0.0, -0.04)),
            ("flat bench", (0.25, 0.0, -0.09)),
        ]
    ]
    def lift(batch, *_args, **_kwargs):
        assert batch.detections == []
        return detections

    monkeypatch.setattr(scene.SnapshotImageDetections3DPC, "from_depth", lift)
    monkeypatch.setattr(scene, "to_detection3d_array", Mock())
    owner = SimpleNamespace(
        _scan_lock=threading.Lock(), _frames_lock=threading.Lock(),
        _scene_commit_lock=threading.RLock(), _cleared_at=0.0,
        registry=ObservationRegistry(), _scan_frames=lambda: (image, image, image),
        _detectors={True: SimpleNamespace(predict_image=lambda image: Detections(
            image, [SimpleNamespace(name="close-up", mask=np.ones((10, 10)))],
        ))},
        tfbuffer=Mock(get=lambda *args: Transform(frame_id="optical", child_frame_id="world")),
        config=scene.DenseObjectSceneRegistrationConfig(support_plane_z_m=-0.1),
        objects=Mock(), detections_3d=Mock(), pointcloud=Mock(),
    )

    owner._scan_detector = DenseObjectSceneRegistrationModule._scan_detector.__get__(owner)
    owner._lift_scan_candidates = DenseObjectSceneRegistrationModule._lift_scan_candidates.__get__(owner)
    updates = DenseObjectSceneRegistrationModule._scan(owner, None)

    assert [update["label"] for update in updates] == ["adjacent", "below"]
    assert owner._latest_scene_snapshot[0] is image


def test_scan_uses_the_newest_complete_pair_while_the_next_depth_frame_is_in_flight():
    owner = SimpleNamespace(
        _frames_lock=threading.Lock(), _recent_color=deque(maxlen=4),
        _recent_depth=deque(maxlen=4), _depth=None,
        _camera_info=SimpleNamespace(height=10, width=12, frame_id="optical"),
        config=SimpleNamespace(max_rgb_depth_skew_s=0.03),
    )

    def frame(ts):
        return SimpleNamespace(ts=ts, shape=(10, 12), frame_id="optical")

    first_color, first_depth = frame(1.0), frame(1.006)
    next_color, next_depth = frame(1.166), frame(1.172)
    DenseObjectSceneRegistrationModule._receive(owner, "_color", first_color)
    DenseObjectSceneRegistrationModule._receive(owner, "_depth", first_depth)
    DenseObjectSceneRegistrationModule._receive(owner, "_color", next_color)
    assert DenseObjectSceneRegistrationModule._scan_frames(owner)[:2] == (first_color, first_depth)

    DenseObjectSceneRegistrationModule._receive(owner, "_depth", next_depth)
    assert DenseObjectSceneRegistrationModule._scan_frames(owner)[:2] == (next_color, next_depth)


def test_live_depth_uses_intrinsics_from_the_same_optical_frame():
    owner = SimpleNamespace(
        _frames_lock=threading.Lock(),
        _depth=SimpleNamespace(ts=time.time(), data=np.ones((10, 12)), frame_id="other_camera"),
        _camera_info=SimpleNamespace(height=10, width=12, frame_id="optical"),
        config=SimpleNamespace(max_frame_age_s=2, target_frame="world"),
        tfbuffer=Mock(),
    )
    assert DenseObjectSceneRegistrationModule._live_depth_snapshot(owner) is None
    owner.tfbuffer.get.assert_not_called()

    owner._depth.frame_id = "optical"
    owner.tfbuffer.get.return_value = Transform(frame_id="optical", child_frame_id="world")
    assert DenseObjectSceneRegistrationModule._live_depth_snapshot(owner)[0] is owner._depth


@pytest.mark.parametrize("millimeters", [500, 550])
def test_old_observation_can_be_verified_against_live_depth(millimeters):
    calibration = SimpleNamespace(K=[100, 0, 3, 0, 100, 3, 0, 0, 1], width=7, height=7,
                                  frame_id="optical")
    depth = SimpleNamespace(data=np.full((7, 7), millimeters, dtype=np.uint16), ts=200.0)
    world_from_optical = Transform(frame_id="world", child_frame_id="optical")
    x, y = np.meshgrid(np.arange(-2, 3) / 200, np.arange(-2, 3) / 200)
    points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 0.5)))
    recorded = PointCloud2.from_numpy(points, "world", timestamp=10.0)

    if millimeters == 550:
        with pytest.raises(ValueError, match="Object moved or is obscured"):
            DenseObjectSceneRegistrationModule._verify_pickup_depth(
                recorded, (depth, world_from_optical, calibration)
            )
        return
    verified = DenseObjectSceneRegistrationModule._verify_pickup_depth(
        recorded, (depth, world_from_optical, calibration)
    )
    assert verified.ts == depth.ts
    assert verified.frame_id == "world"
    np.testing.assert_allclose(verified.points_f32(), points, atol=1e-6)


def test_preview_uses_the_same_capture_after_scanning_an_unrelated_label():
    registry = ObservationRegistry()
    apple_snapshot = (object(), object(), object())
    apple_cloud = PointCloud2.from_numpy(np.array([[.03, 0, .03]]), "world", timestamp=10.)
    apple, = registry.replace_labels(
        ["apple"], [("apple", (.03, 0, .03), 10., SimpleNamespace(pointcloud=apple_cloud))],
        scene_snapshot=apple_snapshot,
    )
    latest_snapshot = (object(), object(), object())
    registry.replace_labels(
        ["cup"], [("cup", (.3, 0, .03), 20., object())], scene_snapshot=latest_snapshot,
    )
    apple_scene = PointCloud2.from_numpy(np.array([[.03, 0, 0.]]), "world", timestamp=10.)
    owner = SimpleNamespace(
        registry=registry, _scene_commit_lock=threading.RLock(),
        _latest_scene_snapshot=latest_snapshot, _project_scene_cloud=Mock(return_value=apple_scene),
        _exclude_observed_geometry=lambda scene, *_: scene,
        _preview_pickup_scene=None,
        confirm_pickup_source=lambda object_id, revision:
            registry.resolve(object_id).revision == revision,
    )

    observed, captured_scene = DenseObjectSceneRegistrationModule.get_pickup_snapshot(
        owner, apple.object_id, apple.revision,
    )
    _, repeated_scene = DenseObjectSceneRegistrationModule.get_pickup_snapshot(
        owner, apple.object_id, apple.revision,
    )

    owner._project_scene_cloud.assert_called_once_with(apple_snapshot)
    assert observed is apple_cloud
    assert captured_scene.ts == apple_cloud.ts
    assert repeated_scene is captured_scene

    rescanned, = registry.replace_labels(
        ["apple"], [("apple", (.03, 0, .03), 20., SimpleNamespace(pointcloud=apple_cloud))],
        scene_snapshot=latest_snapshot,
    )
    assert rescanned.object_id == apple.object_id
    with pytest.raises(ValueError, match="observation changed"):
        DenseObjectSceneRegistrationModule.get_pickup_snapshot(owner, apple.object_id, apple.revision)
    DenseObjectSceneRegistrationModule.get_pickup_snapshot(owner, rescanned.object_id, rescanned.revision)
    owner._project_scene_cloud.assert_called_with(latest_snapshot)


@pytest.mark.parametrize("pixel_count", [9, 12])
def test_live_pickup_depth_counts_each_projected_pixel_once(pixel_count):
    calibration = SimpleNamespace(K=[100, 0, 3, 0, 100, 3, 0, 0, 1], width=7, height=7,
                                  frame_id="optical")
    depth = SimpleNamespace(data=np.full((7, 7), 500, dtype=np.uint16), ts=200.0)
    world_from_optical = Transform(frame_id="world", child_frame_id="optical")
    rows, cols = np.divmod(np.arange(pixel_count), calibration.width)
    points = np.column_stack(((cols - 3) / 200, (rows - 3) / 200, np.full(pixel_count, 0.5)))
    recorded = PointCloud2.from_numpy(
        np.concatenate((points, points + [0.001, 0, 0])), "world", timestamp=10.0,
    )
    snapshot = depth, world_from_optical, calibration

    if pixel_count < 10:
        with pytest.raises(ValueError, match="Object moved or is obscured"):
            DenseObjectSceneRegistrationModule._verify_pickup_depth(recorded, snapshot)
        return
    verified = DenseObjectSceneRegistrationModule._verify_pickup_depth(recorded, snapshot)
    np.testing.assert_allclose(verified.points_f32(), points, atol=1e-6)


def test_duplicate_matching_samples_cannot_outvote_missing_live_pixels():
    calibration = SimpleNamespace(K=[100, 0, 3, 0, 100, 3, 0, 0, 1], width=7, height=7,
                                  frame_id="optical")
    depth = SimpleNamespace(data=np.full((7, 7), 550, dtype=np.uint16), ts=200.0)
    depth.data.flat[:12] = 500
    rows, cols = np.divmod(np.arange(24), calibration.width)
    points = np.column_stack(((cols - 3) / 200, (rows - 3) / 200, np.full(len(rows), 0.5)))
    recorded = PointCloud2.from_numpy(
        np.concatenate((points, points[:12], points[:12])), "world", timestamp=10.0,
    )
    transform = Transform(frame_id="world", child_frame_id="optical")

    with pytest.raises(ValueError, match="Object moved or is obscured"):
        DenseObjectSceneRegistrationModule._verify_pickup_depth(
            recorded, (depth, transform, calibration)
        )
