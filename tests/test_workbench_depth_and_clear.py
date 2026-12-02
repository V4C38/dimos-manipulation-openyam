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
from openyam_coordinator_agentic.manipulation_intent import rigid_matrix
from openyam_coordinator_agentic.observation_registry import ObservationRegistry


@pytest.mark.parametrize("data", [
    {"label": ""}, {"label": " apple"}, {"label": "apple\n"},
    {"label": 3}, {"action": "clear", "label": "apple"},
    {"action": "depth", "label": "apple"},
])
def test_scan_request_rejects_invalid_labels(data):
    with pytest.raises(ValueError, match="scan label"):
        SpatialScanRequest.decode({"request_id": "scan-1", **data})


def test_scan_request_decodes_an_optional_literal_label():
    assert SpatialScanRequest.decode({"request_id": "scan-1"}).label is None
    assert SpatialScanRequest.decode({"request_id": "scan-1", "label": "apple"}).label == "apple"


@pytest.mark.parametrize(("released_at", "visible", "registered", "height", "replaced"), [
    (9.0, True, True, 0.02, True),
    (9.0, True, False, 0.0, True),
    (9.0, True, False, 0.02, False),
    (9.0, False, True, 0.02, False),
    (9.0, True, True, 0.09, False),
    (10.0, True, True, 0.02, False),
])
def test_release_proxy_requires_new_covered_camera_evidence(
    released_at, visible, registered, height, replaced,
):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    snapshot = (SimpleNamespace(ts=10.0), None, None)
    module._latest_scene_snapshot = snapshot
    pose = np.eye(4)
    pose[2, 3] = 0.03
    if registered:
        cloud = SimpleNamespace(points_f32=lambda: np.tile(pose[:3, 3], (12, 1)))
        geometry = SimpleNamespace(
            pointcloud=cloud, size=SimpleNamespace(to_numpy=lambda: np.array([.04, .05, .06])),
            pose=SimpleNamespace(orientation=SimpleNamespace(to_list=lambda: [0, 0, 0, 1])),
        )
        observation, = module.registry.replace_labels(
            None, [("apple", (0.0, 0.0, 0.03), 10.0, geometry)], scene_snapshot=snapshot,
        )
    module._support_patch_residuals = Mock(
        return_value=np.full(49, height) if visible else None,
    )

    confirmed = module.corroborate_released_footprints([
        ("placed:apple", rigid_matrix(pose), (0.06, 0.06, 0.06), released_at),
    ])

    if not replaced:
        assert confirmed == []
    elif registered:
        assert confirmed == [scene.ReleasedFootprintEvidence(
            "placed:apple",
            scene.ObservedFootprint(
                observation.object_id, observation.revision, rigid_matrix(pose),
                (.04, .05, .06), observation.timestamp,
            ), 10.0, module.registry.revision,
        )]
    else:
        assert confirmed == [scene.ReleasedFootprintEvidence(
            "placed:apple", None, 10.0, module.registry.revision,
        )]


def test_partial_empty_coverage_keeps_release_proxy():
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    module._latest_scene_snapshot = (SimpleNamespace(ts=10.0), None, None)
    pose = np.eye(4)
    pose[2, 3] = 0.03
    readings = np.zeros(49)
    readings[-1] = np.nan
    module._support_patch_residuals = Mock(return_value=readings)

    result = module.corroborate_released_footprints([
        ("placed:object", rigid_matrix(pose), (0.06, 0.06, 0.06), 9.0),
    ])

    assert result == []


def test_covered_release_proof_does_not_consume_registry_without_native_commit():
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    instance, = module.registry.replace_labels(
        None, [("cup", (0., 0., .03), 8., SimpleNamespace())],
    )
    module.registry.record_release(instance.object_id, (0., 0., .03), (.06, .06, .06), 9.)
    module._latest_scene_snapshot = (SimpleNamespace(ts=10.), None, None)
    module._support_patch_residuals = Mock(return_value=np.zeros(49))
    pose = np.eye(4)
    pose[2, 3] = .03

    proxies = [
        (f"placed:{instance.object_id}", rigid_matrix(pose), (.06, .06, .06), 9.),
    ]
    evidence = module.corroborate_released_footprints(proxies)

    assert module.released_footprint_evidence_current(evidence)
    assert instance.object_id in module.registry._released
    module.registry.clear_observed()
    assert not module.released_footprint_evidence_current(evidence)
    assert instance.object_id in module.registry._released
    confirmed = module.corroborate_released_footprints(proxies)
    module.confirm_reconciled_footprints(confirmed)
    assert instance.object_id not in module.registry._released


def test_catalog_change_during_footprint_check_retires_camera_evidence():
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    module._latest_scene_snapshot = (SimpleNamespace(ts=10.0), None, None)
    pose = np.eye(4)
    pose[2, 3] = 0.03

    def clear_then_sample(*_args):
        module.registry.clear_observed()
        return np.zeros(49)

    module._support_patch_residuals = clear_then_sample

    assert module.corroborate_released_footprints([
        ("placed:object", rigid_matrix(pose), (0.06, 0.06, 0.06), 9.0),
    ]) == []


@pytest.mark.parametrize("names", [[], ["otter"], ["apple", "apple"]])
def test_pickup_retry_prompts_only_when_the_known_apple_is_missing(monkeypatch, names):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    color = object()
    broad = [SimpleNamespace(name=name) for name in names]
    focused = [SimpleNamespace(name="apple", confidence=.549)]
    prompted = Mock(conf=.6)

    def infer(frame):
        assert frame is color and prompted.conf == .45
        return focused

    prompted.predict_image.side_effect = infer
    wide = Mock()
    wide.predict_image.return_value = broad
    monkeypatch.setattr(module, "_scan_detector", lambda prompt_free: wide if prompt_free else prompted)

    result = module._detect_pickup_retry(color, "apple")

    assert prompted.conf == .6
    if "apple" in names:
        assert result is broad
        prompted.set_prompts.assert_not_called()
    else:
        assert result is focused
        prompted.set_prompts.assert_called_once_with(text=["apple"])


def test_pickup_retry_restores_prompted_confidence_on_failure(monkeypatch):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    wide = Mock()
    wide.predict_image.return_value = []
    prompted = Mock(conf=.6)
    prompted.predict_image.side_effect = RuntimeError("detector unavailable")
    monkeypatch.setattr(module, "_scan_detector", lambda prompt_free: wide if prompt_free else prompted)

    with pytest.raises(RuntimeError, match="detector unavailable"):
        module._detect_pickup_retry(object(), "apple")

    assert prompted.conf == .6


@pytest.mark.parametrize("label", ["cup", "banana", "box"])
def test_focused_detection_retries_an_empty_result_at_lower_confidence(label):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    detector = Mock(conf=.6)
    frame = object()
    seen = []
    found = [SimpleNamespace(name=label, confidence=.32)]

    def infer(image):
        assert image is frame
        seen.append(detector.conf)
        return [] if detector.conf > .25 else found

    detector.predict_image.side_effect = infer
    assert module._detect_focused_label(detector, frame, label) is found
    assert seen == [.45, .25]
    assert detector.conf == .6
    detector.set_prompts.assert_called_once_with(text=[label])


def test_focused_detection_does_not_repeat_an_already_low_threshold():
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    detector = Mock(conf=.2)
    detector.predict_image.return_value = []
    assert module._detect_focused_label(detector, object(), "cup") == []
    detector.predict_image.assert_called_once()
    assert detector.conf == .2


@pytest.mark.parametrize("confidence,valid_shell,expected", [
    (.47, False, True), (.47, True, True), (.55, False, True),
])
@pytest.mark.parametrize("label", ["apple", "round rigid object", "block"])
def test_weak_redetection_accepts_objects_without_a_round_shell(monkeypatch, confidence, valid_shell, expected, label):
    class Detections:
        def __init__(self, image, detections):
            self.image = image
            self.detections = detections

        def __len__(self):
            return len(self.detections)

        def __iter__(self):
            return iter(self.detections)

    from dataclasses import dataclass

    @dataclass
    class Detection:
        mask: np.ndarray
        name: str = "apple"
        track_id: None = None
        bbox: tuple = (1, 1, 9, 9)

    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    color = SimpleNamespace(ts=time.time(), to_opencv=lambda: np.zeros((10, 10, 3), dtype=np.uint8))
    depth = SimpleNamespace(data=np.ones((10, 10)))
    raw = Detection(np.ones((10, 10)), name=label)
    neighbor_mask = np.zeros((10, 10))
    neighbor_mask[5, 5] = 1
    neighbor = Detection(neighbor_mask, name="neighbor", bbox=(4, 4, 6, 6))
    points = np.column_stack((np.linspace(.20, .25, 30), np.zeros(30), np.full(30, .04)))
    cloud = PointCloud2.from_numpy(points, "world", timestamp=color.ts)
    lifted = SimpleNamespace(
        name=raw.name, track_id=raw.track_id, bbox=raw.bbox, pointcloud=cloud,
        confidence=confidence, class_id=1,
    )
    shell = (np.array([.22, 0, .04]), np.full(3, .04), .001, np.zeros(2))
    monkeypatch.setattr(scene, "fit_round_shell", lambda *args: shell if valid_shell else None)
    monkeypatch.setattr(scene, "_restore_shell_mask_boundary", lambda cloud, mask, *a, **kw: (cloud, mask))
    monkeypatch.setattr(scene, "_claim_measured_shell_edge", Mock())
    monkeypatch.setattr(scene.SnapshotImageDetections3DPC, "from_depth", lambda *a, **kw: [lifted])
    monkeypatch.delenv("OPENYAM_SCAN_EVIDENCE_DIR", raising=False)

    candidates = module._lift_scan_candidates(
        Detections(color, [raw, neighbor]), color, depth, None, Transform(),
        prompt_free=True, verify_weak_detection=True,
    )

    assert bool(candidates) is expected
    if expected and not valid_shell:
        # A non-round detection still owns its rays on the current frame.
        assert candidates[0][3].mask is not None
        assert candidates[0][3].mask.sum() == 99
        assert not candidates[0][3].mask[5, 5]


@pytest.mark.parametrize("mode", ["warm", "broad_failed", "focused_failed", "foreground", "shutdown"])
def test_detector_warmup_uses_color_without_publishing(monkeypatch, mode):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    broad, focused = Mock(), Mock()
    detectors = {True: broad, False: focused}
    color = SimpleNamespace(ts=time.time(), to_opencv=lambda: np.zeros((10, 10, 3), dtype=np.uint8))
    if mode in {"broad_failed", "focused_failed"}:
        detectors[mode == "broad_failed"].warmup.side_effect = RuntimeError("unavailable")

    def load(*, prompt_free):
        detector = detectors[prompt_free]
        module._detectors[prompt_free] = detector
        return detector

    load_detector = Mock(side_effect=load)
    monkeypatch.setattr(module, "_scan_detector", load_detector)
    module._receive_color(SimpleNamespace(ts=float("nan")))
    assert not module._detector_warmup_ready.is_set()
    if mode == "shutdown":
        module._detector_warmup_cancelled.set()
        module._detector_warmup_ready.set()
    else:
        module._receive_color(color)
    if mode == "foreground":
        module._scan_lock.acquire()
    try:
        module._prewarm_detectors()
    finally:
        if mode == "foreground":
            module._scan_lock.release()
    if mode not in {"foreground", "shutdown"}:
        broad.warmup.assert_called_once_with(color)
        focused.warmup.assert_called_once_with(color)
        broad.set_prompts.assert_not_called()
        focused.set_prompts.assert_called_once_with(text=["object"])
        assert load_detector.call_count == 2
        expected = detectors.copy()
        if mode != "warm":
            del expected[mode == "broad_failed"]
    else:
        load_detector.assert_not_called()
        expected = {}
    assert module._detectors == expected
    assert module.registry.snapshot() == ()
    assert module._latest_scene_snapshot is None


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


@pytest.mark.parametrize("label", [None, "apple"])
def test_clear_invalidates_a_scan_during_detector_inference(monkeypatch, label):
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

        def __len__(self):
            return len(self.detections)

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
        _last_focused_scan=None,
        _detectors={
            True: SimpleNamespace(predict_image=infer),
            False: SimpleNamespace(predict_image=infer, set_prompts=Mock(), conf=.6),
        },
        _scan_frames=lambda: (image, image, image), tfbuffer=Mock(), config=SimpleNamespace(
            max_frame_age_s=5, max_rgb_depth_skew_s=.03, target_frame="world",
            object_outlier_neighbors=3, object_outlier_std_ratio=1.,
            bench_center_m=None, bench_size_m=None,
        ),
        objects=Mock(), detections_3d=Mock(), pointcloud=Mock(),
    )
    owner._scan_detector = DenseObjectSceneRegistrationModule._scan_detector.__get__(owner)
    owner._lift_scan_candidates = DenseObjectSceneRegistrationModule._lift_scan_candidates.__get__(owner)
    owner._scan = DenseObjectSceneRegistrationModule._scan.__get__(owner)
    owner._detect_focused_label = DenseObjectSceneRegistrationModule._detect_focused_label
    monkeypatch.setattr(scene.SnapshotImageDetections3DPC, "from_depth", lambda *a, **kw: [])
    failures = []

    def scan():
        try:
            DenseObjectSceneRegistrationModule.scan_workbench(owner, time.monotonic(), label)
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
    if label is not None:
        owner._detectors[False].set_prompts.assert_called_once_with(text=[label])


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
        _scene_commit_lock=threading.RLock(), _cleared_at=0.0, _latest_release_ts=0.0,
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
    revision = owner.registry.revision
    owner._latest_release_ts = image.ts
    with pytest.raises(ValueError, match="predates the latest object release"):
        DenseObjectSceneRegistrationModule._scan(owner, None)
    assert owner.registry.revision == revision


def test_scan_uses_the_newest_complete_pair_while_the_next_depth_frame_is_in_flight():
    owner = SimpleNamespace(
        _frames_lock=threading.Lock(), _recent_color=deque(maxlen=4),
        _recent_depth=deque(maxlen=4), _depth=None,
        _camera_info=SimpleNamespace(height=10, width=12, frame_id="optical"),
        config=SimpleNamespace(max_rgb_depth_skew_s=0.03),
    )

    owner._frames_changed = threading.Condition(owner._frames_lock)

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


def test_focused_scan_retry_waits_for_a_different_synchronized_pair(monkeypatch):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    now = time.time()
    first = SimpleNamespace(ts=now - .02, frame_id="optical")
    first_depth = SimpleNamespace(ts=now - .01, frame_id="optical")
    latest = SimpleNamespace(ts=now, frame_id="optical")
    detector = Mock(conf=.6)
    detector.predict_image.return_value = []
    wait = Mock(return_value=(latest, latest, latest))
    owner = SimpleNamespace(
        _scan_lock=threading.Lock(), _scene_commit_lock=threading.RLock(), _cleared_at=0,
        _latest_release_ts=0.0, _last_focused_scan=None, _scan_detector=Mock(return_value=detector),
        _scan_frames=Mock(return_value=(first, first_depth, first)),
        _wait_for_pickup_frames=wait, _detect_focused_label=module._detect_focused_label,
        _lift_scan_candidates=Mock(return_value=[]), registry=ObservationRegistry(),
        tfbuffer=Mock(get=lambda *_: Transform()),
        config=module.config, objects=Mock(), detections_3d=Mock(), pointcloud=Mock(),
    )
    monkeypatch.setattr(scene, "to_detection3d_array", Mock())
    for _ in range(2):
        assert module._scan.__func__(owner, ["apple"], workbench=True) == []
    owner._scan_frames.assert_called_once_with()
    wait.assert_called_once_with(first_depth.ts, .5)
    assert [call.args[0] for call in detector.predict_image.call_args_list] == [first, first, latest, latest]


def test_pickup_wait_uses_the_first_synchronized_pair_after_motion():
    lock = threading.RLock()
    owner = SimpleNamespace(
        _frames_lock=lock, _frames_changed=threading.Condition(lock),
        _recent_color=deque(maxlen=4), _recent_depth=deque(maxlen=4), _depth=None,
        _camera_info=SimpleNamespace(height=10, width=12, frame_id="optical"),
        config=SimpleNamespace(max_rgb_depth_skew_s=0.03, max_frame_age_s=2),
    )
    module = DenseObjectSceneRegistrationModule
    owner._scan_frames = module._scan_frames.__get__(owner)
    cutoff = time.time() - .05

    def frame(ts):
        return SimpleNamespace(ts=ts, shape=(10, 12), frame_id="optical")

    color, depth = frame(cutoff + .01), frame(cutoff + .02)
    module._receive(owner, "_color", frame(cutoff - .02))
    module._receive(owner, "_depth", frame(cutoff - .01))
    module._receive(owner, "_color", color)
    with pytest.raises(RuntimeError, match="Waiting for synchronized"):
        module._wait_for_pickup_frames(owner, cutoff, 0)

    def receive_depth(remaining):
        assert 0 < remaining <= .5
        module._receive(owner, "_depth", depth)

    owner._frames_changed.wait = Mock(side_effect=receive_depth)
    assert module._wait_for_pickup_frames(owner, cutoff, .5)[:2] == (color, depth)
    owner._frames_changed.wait.assert_called_once()
    owner._frames_changed.wait.reset_mock()
    assert module._wait_for_pickup_frames(owner, cutoff, .5)[:2] == (color, depth)
    owner._frames_changed.wait.assert_not_called()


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


@pytest.mark.parametrize("owned_mask", [False, True])
def test_preview_uses_the_same_capture_after_scanning_an_unrelated_label(owned_mask):
    registry = ObservationRegistry()
    apple_snapshot = (object(), object(), object())
    apple_cloud = PointCloud2.from_numpy(np.array([[.03, 0, .03]]), "world", timestamp=10.)
    mask = np.array([[True]]) if owned_mask else None
    apple, = registry.replace_labels(
        ["apple"], [("apple", (.03, 0, .03), 10., SimpleNamespace(pointcloud=apple_cloud, mask=mask))],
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
        _project_owned_pickup_scene=Mock(return_value=apple_scene),
        confirm_pickup_source=lambda object_id, revision:
            registry.resolve(object_id).revision == revision,
    )

    observed, captured_scene = DenseObjectSceneRegistrationModule.get_pickup_snapshot(
        owner, apple.object_id, apple.revision,
    )
    _, repeated_scene = DenseObjectSceneRegistrationModule.get_pickup_snapshot(
        owner, apple.object_id, apple.revision,
    )

    if owned_mask:
        owner._project_owned_pickup_scene.assert_called_once_with(apple_snapshot, mask)
        owner._project_scene_cloud.assert_not_called()
    else:
        owner._project_scene_cloud.assert_called_once_with(apple_snapshot)
    assert observed is apple_cloud
    assert captured_scene.ts == apple_cloud.ts
    assert repeated_scene is captured_scene

    rescanned, = registry.replace_labels(
        ["apple"], [("apple", (.03, 0, .03), 20., SimpleNamespace(pointcloud=apple_cloud, mask=mask))],
        scene_snapshot=latest_snapshot,
    )
    assert rescanned.object_id == apple.object_id
    with pytest.raises(ValueError, match="observation changed"):
        DenseObjectSceneRegistrationModule.get_pickup_snapshot(owner, apple.object_id, apple.revision)
    DenseObjectSceneRegistrationModule.get_pickup_snapshot(owner, rescanned.object_id, rescanned.revision)
    if owned_mask:
        owner._project_owned_pickup_scene.assert_called_with(latest_snapshot, mask)
    else:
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


@pytest.mark.parametrize(("world_x", "visible", "expected"), [
    (0.50, True, None),
    (0.44, False, "camera frame"),
    (0.94, True, "workbench edge"),
])
def test_placement_envelope_covers_camera_and_bench(world_x, visible, expected):
    camera = np.eye(4)
    camera[0, 3] = 0.5 if visible else 0
    camera[2, 3] = -1
    module = SimpleNamespace(
        config=SimpleNamespace(
            bench_center_m=(0.5, 0, -.05), bench_size_m=(1, 1, .1),
            bench_quaternion_xyzw=(0, 0, 0, 1), support_plane_z_m=0,
        ),
        _live_depth_snapshot=lambda _after_ts: (
            None, SimpleNamespace(to_matrix=lambda: camera),
            SimpleNamespace(width=100, height=100, K=[100, 0, 50, 0, 100, 50, 0, 0, 1]),
        ),
    )
    pose = np.eye(4)
    pose[:3, 3] = (world_x, 0, .04)
    error = DenseObjectSceneRegistrationModule.placement_area_error(
        module, rigid_matrix(pose), (.08, .08, .08), "apple", .025,
    )
    assert (error is None) if expected is None else expected in error


@pytest.mark.parametrize(("points", "missing", "floor_z", "expected"), [
    ({}, 0, 0., "clear"),
    ({0: (.16, 0, .20)}, 0, 0., "clear"),
    ({0: (.16, 0, .20)}, 20, 0., "occluded"),
    ({0: (0, 0, .035)}, 0, 0., "occupied"),
    ({}, 20, 0., "unknown"),
    ({0: (-.03, 0, .0138), 1: (-.08, 0, .059)}, 1, .0073, "clear"),
    ({0: (-.03, 0, .025), 1: (-.08, 0, .059)}, 1, .0073, "occupied"),
])
def test_placement_support_distinguishes_occlusion_from_destination_occupancy(
    points, missing, floor_z, expected,
):
    module = DenseObjectSceneRegistrationModule(
        support_plane_z_m=0.0, bench_center_m=(0., 0., -.05), bench_size_m=(1., 1., .1),
    )
    camera = np.eye(4)
    camera[2, 3] = -1.
    module._live_depth_snapshot = Mock(return_value=(
        SimpleNamespace(ts=12.), SimpleNamespace(to_matrix=lambda: camera),
        SimpleNamespace(width=100, height=100, K=[100, 0, 50, 0, 100, 50, 0, 0, 1]),
    ))
    cloud = np.zeros((49, 3))
    cloud[:, 2] = floor_z
    cloud[49 - missing:] = np.nan
    for index, value in points.items():
        cloud[index] = value
    module._support_patch_points = Mock(return_value=cloud)
    pose = np.eye(4)
    pose[2, 3] = .04

    evidence = module.placement_support(
        rigid_matrix(pose), (.08, .08, .08), .015, after_ts=11.,
    )

    assert evidence.state.value == expected
    assert evidence.depth_ts == 12.
    module._live_depth_snapshot.assert_called_once_with(11.)


def test_carried_observation_rejects_pair_from_before_attainment():
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    observed, = module.registry.replace_labels(
        None, [("cup", (0., 0., .02), 10., SimpleNamespace())],
    )
    module.registry.set_state(observed.object_id, "held")
    module._scan_frames = Mock(side_effect=RuntimeError("Waiting for synchronized RGB-D frames"))
    module._scan_detector = Mock()

    assert module.observe_carried_object(
        observed.object_id, rigid_matrix(np.eye(4)), (.04, .04, .04), after_ts=12.,
    ) is None
    module._scan_frames.assert_called_once_with(12.)
    module._scan_detector.assert_not_called()


@pytest.mark.parametrize(("second_height", "expected"), [
    (.0055, "clear"),
    (.019, "occupied"),
    (np.nan, "occupied"),
])
def test_initial_shallow_foreground_requires_a_fresh_floor_return(second_height, expected):
    module = DenseObjectSceneRegistrationModule(
        support_plane_z_m=0.0, bench_center_m=(0., 0., -.05), bench_size_m=(1., 1., .1),
    )
    camera = np.eye(4)
    camera[2, 3] = -1.
    optical = SimpleNamespace(to_matrix=lambda: camera)
    info = SimpleNamespace(width=100, height=100, K=[100, 0, 50, 0, 100, 50, 0, 0, 1])
    first, second = np.zeros((49, 3)), np.zeros((49, 3))
    first[:, 2] = second[:, 2] = .0055
    first[4, 2] = .019
    second[4, 2] = second_height
    module._placement_depth_after = Mock(side_effect=[
        (SimpleNamespace(ts=11.), optical, info), (SimpleNamespace(ts=11.2), optical, info), None,
    ])
    module._support_patch_points = Mock(side_effect=[first, second])
    pose = np.eye(4)
    pose[2, 3] = .04

    evidence = module.placement_support(rigid_matrix(pose), (.08,) * 3, .015, timeout_s=.5)

    assert evidence.state.value == expected
    assert evidence.occupied_indices == (() if expected == "clear" else (4,))
    assert module._placement_depth_after.call_args_list[1].args[0] == 11.


@pytest.mark.parametrize(("centers", "capture_ts", "matches_instance", "verified"), [
    ([(.01, -.01, .04)], 12.0, True, True),
    ([(.01, -.01, .04)], 12.0, False, False),
    ([(.01, -.01, .04)], 9.0, True, False),
    ([(.04, -.03, .04)], 12.0, True, False),
    ([(.01, -.01, .04), (-.01, -.01, .04)], 12.0, True, False),
])
def test_resting_verification_requires_a_unique_recent_target_observation(
    centers, capture_ts, matches_instance, verified,
):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    target = np.eye(4)
    target[2, 3] = .04
    observed = module.registry.replace_labels(
        None, [
            ("object", center, capture_ts, SimpleNamespace(
                size=SimpleNamespace(to_numpy=lambda: np.asarray([.06, .07, .08])),
            ))
            for center in centers
        ],
    )
    module.scan_workbench = Mock(return_value=[
        {"object_id": item.object_id, "revision": item.revision} for item in observed
    ])

    object_id = observed[0].object_id if matches_instance else "another-instance"
    result = module.verify_resting_placement(
        object_id, "object", rigid_matrix(target), (.06, .07, .08), 10.0,
    )
    if verified:
        assert result == {"object_id": object_id, "observation_revision": observed[0].revision}
    else:
        assert result is None
