"""The measured mask erosion must not be followed by native relative erosion."""

from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

pytest.importorskip("dimos")

from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from openyam_coordinator_agentic.dense_scene_registration import (
    DenseObjectSceneRegistrationModule,
    SnapshotImageDetections3DPC,
    _record_pickup_scene_evidence,
    _record_scan_evidence,
    _remove_detached_depth_fragments,
)


def test_pickup_scene_evidence_records_exact_clouds_and_mask(tmp_path):
    cloud = PointCloud2.from_numpy(np.array([[.1, .2, .3]]), "world", 1.05)
    scene = PointCloud2.from_numpy(np.array([[.4, .5, .6]]), "world", 1.05)
    depth = SimpleNamespace(data=np.ones((2, 3), dtype=np.uint16), ts=1.05)
    transform = SimpleNamespace(to_matrix=lambda: np.eye(4))
    info = SimpleNamespace(K=np.eye(3).ravel())
    mask = np.array([[True, False, False], [False, False, False]])
    _record_pickup_scene_evidence(tmp_path, "object", 4, (depth, transform, info), cloud, scene, mask)
    with np.load(next(tmp_path.glob("pickup-*.npz")), allow_pickle=False) as saved:
        np.testing.assert_array_equal(saved["points"], cloud.points_f32())
        np.testing.assert_array_equal(saved["scene"], scene.points_f32())
        np.testing.assert_array_equal(saved["mask"], mask)
        assert saved["object_id"] == "object"
        assert saved["observation_revision"] == 4
        assert saved["timestamp"] == depth.ts


def test_workbench_frame_getter_uses_the_latest_fresh_color_frame(monkeypatch):
    module = DenseObjectSceneRegistrationModule(support_plane_z_m=0.0)
    monkeypatch.setattr("openyam_coordinator_agentic.dense_scene_registration.time.time", lambda: 100)
    latest = SimpleNamespace(ts=99.5, to_jpeg_bytes=lambda: b"jpeg")
    module._receive("_color", latest)
    module._receive("_color", SimpleNamespace(ts=96))
    assert module.get_workbench_camera_frame() == {"ts_capture": 99.5, "jpeg": b"jpeg"}
    assert module.get_workbench_camera_frame(after_ts=99.5) is None
    module._recent_color.remove(latest)
    assert module.get_workbench_camera_frame() is None


def test_scene_projection_preserves_transformed_float32_coordinates():
    depth = SimpleNamespace(data=np.array([[0, 541, 553], [2000, 619, 794]], dtype=np.uint16), ts=1.05)
    info = SimpleNamespace(frame_id="optical", K=[420., 0., 1., 0., 423., .4, 0., 0., 1.])
    matrix = np.array([[0., -1., 0., .05], [1., 0., 0., -.28], [0., 0., 1., .11], [0., 0., 0., 1.]])
    transform = SimpleNamespace(frame_id="world", to_matrix=lambda: matrix)
    z = depth.data.astype(np.float32) * .001
    rows, cols = np.indices(z.shape)
    valid = (z > 0) & (z < 2)
    source = PointCloud2.from_numpy(np.column_stack((
        (cols[valid] - info.K[2]) * z[valid] / info.K[0],
        (rows[valid] - info.K[5]) * z[valid] / info.K[4],
        z[valid],
    )), frame_id=info.frame_id, timestamp=depth.ts)
    expected = source.transform(transform)
    actual = DenseObjectSceneRegistrationModule._project_scene_cloud((depth, transform, info))
    np.testing.assert_array_equal(actual.points_f32(), expected.points_f32())
    assert (actual.frame_id, actual.ts) == ("world", depth.ts)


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


def test_isolated_depth_echo_does_not_shift_the_registered_box():
    surface = np.array([[x * 0.002, y * 0.002, 0.02] for x in range(5) for y in range(5)])
    echo = np.array([[0.08, 0.02, 0.005]])
    cloud = PointCloud2.from_numpy(np.concatenate((surface, echo)), "world", 3)

    cleaned = _remove_detached_depth_fragments(cloud, 0.002)

    np.testing.assert_allclose(cleaned.points_f32(), surface)
    assert (cleaned.frame_id, cleaned.ts) == ("world", 3)


def test_detached_depth_cleanup_preserves_multiple_substantial_surfaces():
    surface = np.array([[x * 0.002, y * 0.002, 0.02] for x in range(5) for y in range(5)])
    cloud = PointCloud2.from_numpy(
        np.concatenate((surface, surface + [0.04, 0, 0])), "world", 3,
    )

    assert _remove_detached_depth_fragments(cloud, 0.002) is cloud


@pytest.mark.parametrize(
    ("visible_bottom", "visible_top", "fit_valid", "extent"),
    [(0.003, 0.045, True, 0.023), (0.003, 0.045, False, 0.0),
     (0.021, 0.045, True, 0.0), (0.003, 0.070, True, 0.0)],
)
def test_apple_box_completes_only_a_supported_occluded_extent(
    visible_bottom, visible_top, fit_valid, extent,
):
    from openyam_coordinator_agentic.dense_scene_registration import _display_bottom_extension

    points = np.array([[0.10, -0.40, visible_bottom], [0.18, -0.32, visible_top]])
    measured = points.copy()
    shell = (np.array([0.14, -0.36, 0.013]), np.array([0.04, 0.04, 0.033]),
             0.003, np.zeros(2))

    extension = _display_bottom_extension(*points, -0.02, shell if fit_valid else None)

    np.testing.assert_array_equal(points, measured)
    assert extension == pytest.approx(extent)


def test_apple_boundary_restores_only_nearby_masked_measured_surface():
    from openyam_coordinator_agentic import dense_scene_registration as registration

    shell_fit = (
        np.array([0, 0, 0.005]), np.repeat(0.035, 3), 0.001, np.array([0.01, 0]),
    )
    cloud = PointCloud2.from_numpy(np.array([[0, 0, 0.04]]), "world", 3)
    depth = SimpleNamespace(data=np.array([[540, 540, 540, 700]], dtype=np.uint16))
    info = SimpleNamespace(K=np.diag([100, 100, 1]).ravel())
    transform = np.eye(4)
    transform[2, 3] = -0.5
    owned_mask = np.array([[True, False, False, False]])
    boundary_mask = np.array([[True, True, False, True]])

    updated, restored_mask = registration._restore_shell_mask_boundary(
        cloud, owned_mask, depth, info, SimpleNamespace(to_matrix=lambda: transform),
        -0.02, 0.002, shell_fit, boundary_mask=boundary_mask,
    )

    np.testing.assert_array_equal(restored_mask, [[True, True, False, False]])

    np.testing.assert_allclose(
        updated.points_f32()[np.argsort(updated.points_f32()[:, 0])],
        [[0, 0, 0.04], [0.0054, 0, 0.04]], atol=1e-6,
    )
    assert (updated.frame_id, updated.ts) == ("world", 3)


def test_apple_boundary_continuity_checks_raw_neighbors_before_voxelizing():
    from openyam_coordinator_agentic import dense_scene_registration as registration

    shell_fit = (
        np.array([0, 0, 0.005]), np.repeat(0.020, 3), 0.001, np.array([0.01, 0]),
    )
    frame = np.full((3, 4), 540, dtype=np.uint16)
    frame[1, 2] = 490
    mask = np.zeros_like(frame, dtype=bool)
    mask[0, 1] = mask[1, 0] = mask[2, 2] = mask[1, 3] = mask[2, 0] = True
    boundary = np.ones_like(mask)
    boundary[2, 1] = False  # Another detector owns this ray.
    cloud = PointCloud2.from_numpy(np.array([[.00054, .00054, .04]]), "world", 3)
    transform = np.eye(4)
    transform[2, 3] = -.5
    _, updated = registration._restore_shell_mask_boundary(
        cloud, mask, SimpleNamespace(data=frame),
        SimpleNamespace(K=np.diag([1000, 1000, 1]).ravel()),
        SimpleNamespace(to_matrix=lambda: transform), -.02, .002, shell_fit, boundary_mask=boundary,
    )

    assert updated[1, 1]  # Two owned cardinal neighbors at the same depth.
    assert not updated[1, 2]  # Two owned neighbors, but a separate depth.
    assert not updated[0, 2]  # Only one owned neighbor.
    assert not updated[2, 1]  # Another detector owns this ray.


def test_live_apple_ownership_continues_only_through_measured_depth():
    from openyam_coordinator_agentic import dense_scene_registration as registration

    shell_fit = (
        np.array([0, 0, 0.017]), np.repeat(0.020, 3), 0.001, np.array([0.01, 0]),
    )
    frame = np.array([[530, 533, 530, 530, 530], [530, 530, 602, 530, 530]], dtype=np.uint16)
    mask = np.zeros_like(frame, dtype=bool)
    mask[0, 0] = True
    unclaimed = ~mask
    unclaimed[:, 3] = False
    transform = np.eye(4)
    transform[2, 3] = -.5
    cloud = PointCloud2.from_numpy(np.array([[0, 0, .03]]), "world", 3)
    _, updated = registration._restore_shell_mask_boundary(
        cloud, mask, SimpleNamespace(data=frame),
        SimpleNamespace(K=np.diag([1000, 1000, 1]).ravel()),
        SimpleNamespace(to_matrix=lambda: transform),
        -.02, .002, shell_fit, boundary_mask=mask, unclaimed=unclaimed,
    )

    np.testing.assert_array_equal(
        updated, [[True, True, True, False, False], [True, True, False, False, False]],
    )


def test_live_raw_mask_requires_a_supported_round_shell():
    from openyam_coordinator_agentic import dense_scene_registration as registration

    cloud = PointCloud2.from_numpy(np.array([[0, 0, .03]]), "world", 3)
    mask = np.ones((2, 2), dtype=bool)
    original, owned_rays = registration._restore_shell_mask_boundary(
        cloud, mask, SimpleNamespace(), SimpleNamespace(), None, -.02, .002, None, unclaimed=~mask,
    )

    assert original is cloud
    assert not owned_rays.any()


def test_live_apple_rim_checks_depth_color_and_other_ownership():
    from openyam_coordinator_agentic import dense_scene_registration as registration

    frame = np.full((3, 7), 540, dtype=np.uint16)
    frame[0, 1] = 500  # Support.
    depth = SimpleNamespace(data=frame)
    info = SimpleNamespace(K=np.diag([1000, 1000, 1]).ravel())
    transform = np.eye(4)
    transform[2, 3] = -.5
    mask = np.zeros_like(frame, dtype=bool)
    mask[1, 1] = True
    unclaimed = ~mask
    unclaimed[:, 4] = False
    color = np.full((*frame.shape, 3), [0, 0, 180], dtype=np.uint8)
    color[:, 3] = [170, 170, 170]

    registration._extend_shell_depth_boundary(
        mask, unclaimed, depth, info, transform, np.array([0., 0., .019]),
        np.repeat(.020, 3), 0., color_bgr=color,
    )

    assert mask[1, 2]  # Same-depth, same-color continuation just outside the shell.
    assert not mask[0, 1]
    assert not mask[:, 3:].any()


@pytest.mark.parametrize("mode", ["unchanged", "moved", "stale_frame", "cleared", "cleared_during_depth"])
def test_restore_failed_lift_requires_fresh_same_source_without_catalog_changes(mode):
    from threading import RLock
    from unittest.mock import Mock

    from openyam_coordinator_agentic.observation_registry import ObservationRegistry

    registry = ObservationRegistry()
    cloud = Mock()
    observation = registry.replace_labels(
        ["apple"], [("apple", (0., 0., 0.), 1., SimpleNamespace(pointcloud=cloud))],
    )[0]
    registry.set_state(observation.object_id, "held")
    catalog_revision = registry.revision
    snapshot = object()
    owner = SimpleNamespace(
        _scene_commit_lock=RLock(), registry=registry,
        _live_depth_snapshot=Mock(return_value=None if mode == "stale_frame" else snapshot),
    )

    def verify(pointcloud, scene):
        assert pointcloud is cloud and scene is snapshot
        if mode == "moved":
            raise ValueError("Object moved or is obscured. Detect again.")
        if mode == "cleared_during_depth":
            registry.clear_observed()

    owner._verify_pickup_depth = Mock(side_effect=verify)
    if mode == "cleared":
        registry.clear_observed()
    restored = DenseObjectSceneRegistrationModule.restore_verified_pickup_source(
        owner, observation.object_id, observation.revision, catalog_revision, 4.0,
    )
    assert restored is (mode == "unchanged")
    current = registry.resolve(observation.object_id)
    assert current.revision == observation.revision
    assert current.state == ("observed" if restored else "held")
    if mode == "cleared":
        owner._live_depth_snapshot.assert_not_called()
    else:
        owner._live_depth_snapshot.assert_called_once_with(4.0)
    if mode == "stale_frame":
        owner._verify_pickup_depth.assert_not_called()


def test_fresh_apple_scene_excludes_owned_rays_before_voxelization():
    from dimos.msgs.sensor_msgs.Image import Image

    frame = np.array([[500, 540, 540]], dtype=np.uint16)
    depth = Image(data=frame, frame_id="optical", ts=3)
    transform = np.eye(4)
    transform[2, 3] = -.5
    world_from_optical = SimpleNamespace(frame_id="world", to_matrix=lambda: transform)
    info = SimpleNamespace(K=np.diag([500, 500, 1]).ravel())
    owner = SimpleNamespace(
        config=SimpleNamespace(support_plane_z_m=0.),
        _project_scene_cloud=DenseObjectSceneRegistrationModule._project_scene_cloud,
    )
    result = DenseObjectSceneRegistrationModule._project_owned_pickup_scene(
        owner, (depth, world_from_optical, info), np.array([[True, True, False]]),
    )
    np.testing.assert_allclose(result.points_f32(), [[0, 0, 0], [.00216, 0, .04]], atol=1e-6)
    np.testing.assert_array_equal(depth.data, frame)


def test_apple_collision_scene_keeps_neighbors_outside_the_owned_mask():
    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule,
    )

    owner = SimpleNamespace(config=SimpleNamespace(
        object_voxel_downsample_m=0.002, support_plane_z_m=0, object_surface_margin_m=0.003,
    ))
    observed = PointCloud2.from_numpy(np.array([[0, 0, 0.5]]), "world", 3)
    scene = PointCloud2.from_numpy(np.array([[0, 0, 0.5], [0.001, 0, 0.5]]), "world", 3)
    optical = SimpleNamespace(to_matrix=lambda: np.eye(4))
    info = SimpleNamespace(K=np.diag([1000, 1000, 1]).ravel())

    remaining = DenseObjectSceneRegistrationModule._exclude_scene_object(
        owner, scene, observed, mask=np.array([[1, 0, 0]]), mask_snapshot=(None, optical, info),
    )

    np.testing.assert_allclose(remaining.points_f32(), [[0.001, 0, 0.5]], atol=1e-6)


def _live_identity_fixture():
    from dimos.msgs.geometry_msgs.Transform import Transform

    rows, cols = np.indices((5, 5))
    points = np.column_stack(((cols.ravel() + 2) * .001, (rows.ravel() + 2) * .001, np.ones(25)))
    cloud = PointCloud2.from_numpy(points, "world", 3.0)
    depth = SimpleNamespace(data=np.full((9, 9), 1000, dtype=np.uint16), ts=3.0,
                            frame_id="optical")
    transform = Transform(frame_id="world", child_frame_id="optical")
    info = SimpleNamespace(K=np.diag([1000, 1000, 1]).ravel(), height=9, width=9,
                           frame_id="optical")
    mask = np.zeros((9, 9), dtype=bool)
    mask[2:7, 2:7] = True
    return cloud, (depth, transform, info), mask


def test_live_apple_match_uses_unique_projected_depth_pixels():
    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule,
    )

    cloud, snapshot, mask = _live_identity_fixture()
    apple = SimpleNamespace(name="apple", mask=mask)
    overlapping_apple = SimpleNamespace(name="apple", mask=np.roll(mask, 3, axis=1))
    competing_label = SimpleNamespace(name="ipad", mask=mask)
    match = DenseObjectSceneRegistrationModule._match_live_object

    assert match([apple, competing_label], cloud, snapshot, "apple") is apple
    assert match([overlapping_apple], cloud, snapshot, "apple") is None
    assert match([apple, SimpleNamespace(name="apple", mask=mask.copy())], cloud, snapshot, "apple") is None


def test_measured_apple_edge_claims_one_pixel_and_preserves_competing_depth(monkeypatch):
    from openyam_coordinator_agentic import dense_scene_registration as scene

    cloud, (depth, transform, info), mask = _live_identity_fixture()
    claimable = np.ones_like(mask)
    claimable[4, 7] = False
    depth.data[5, 7] = 1004
    monkeypatch.setattr(scene, "fit_round_shell", lambda *_: (
        np.array([.004, .004, .96]), np.full(3, .04), .001, np.zeros(2),
    ))

    scene._claim_measured_shell_edge(mask, claimable, cloud, depth, info, transform, .9)

    assert mask[3, 7]
    assert not mask[4, 7]  # Competing instance.
    assert not mask[5, 7]  # Discontinuous depth.
    assert not mask[3, 8]  # No growth from newly claimed pixels.


def test_live_apple_annotation_reuses_shared_lift_and_rejects_drift():
    from threading import Lock
    from unittest.mock import Mock

    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule as Registration,
    )

    cloud, snapshot, mask = _live_identity_fixture()
    fresh = PointCloud2.from_numpy(cloud.points_f32(), "world", 2.99)
    color = SimpleNamespace(ts=2.99, frame_id="optical", shape=(9, 9, 3))
    apple = SimpleNamespace(name="apple", mask=mask)
    competing = SimpleNamespace(name="ipad", mask=mask.copy())
    detections = [apple, competing]
    detector = SimpleNamespace(predict_image=Mock(return_value=detections))
    geometry = SimpleNamespace(pointcloud=fresh, mask=mask)
    lift = Mock(return_value=[("apple", (0., 0., 1.), color.ts, geometry)])
    owner = SimpleNamespace(
        config=SimpleNamespace(max_rgb_depth_skew_s=.03),
        _frames_lock=Lock(), _scan_lock=Lock(), _recent_color=[color],
        _scan_detector=Mock(return_value=detector),
        _match_live_object=Registration._match_live_object,
        _lift_scan_candidates=lift,
    )
    owner._synchronized_color = Registration._synchronized_color.__get__(owner)
    refresh = Registration._refresh_live_object
    updated_cloud, updated_mask = refresh(owner, cloud, snapshot, "apple")
    detector.predict_image.assert_called_once_with(color)
    # The shared lifter must see the whole batch for competing-pixel ownership.
    lift.assert_called_once_with(detections, color, snapshot[0], snapshot[2], -snapshot[1],
                                 prompt_free=True, only=apple, verify_weak_detection=True)
    assert updated_cloud is fresh and updated_cloud.ts == snapshot[0].ts
    assert updated_mask is mask
    geometry.pointcloud = PointCloud2.from_numpy(cloud.points_f32() + [.1, 0, 0], "world", 3)
    assert refresh(owner, cloud, snapshot, "apple") is None
    apple.mask[1, 2] = True
    lift.reset_mock()
    assert refresh(owner, cloud, snapshot, "apple") is None
    lift.assert_not_called()


def test_focused_live_apple_preserves_distinct_competing_mask():
    from dataclasses import dataclass
    from threading import Lock
    from unittest.mock import Mock

    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule as Registration,
    )

    @dataclass
    class Detections:
        image: object
        detections: list

        def __iter__(self):
            return iter(self.detections)

    cloud, snapshot, mask = _live_identity_fixture()
    color = SimpleNamespace(ts=2.99, frame_id="optical", shape=(9, 9, 3))
    apple = SimpleNamespace(name="apple", mask=mask)
    duplicate = SimpleNamespace(name="bird", mask=mask.copy())
    distinct = SimpleNamespace(name="cup", mask=np.roll(mask, 2, axis=1))
    broad = SimpleNamespace(predict_image=Mock(return_value=Detections(color, [duplicate, distinct])))
    prompted = SimpleNamespace(conf=.6, predict_image=Mock(return_value=[apple]), set_prompts=Mock())
    geometry = SimpleNamespace(pointcloud=cloud, mask=mask)
    owner = SimpleNamespace(
        config=SimpleNamespace(max_rgb_depth_skew_s=.03),
        _frames_lock=Lock(), _scan_lock=Lock(), _recent_color=[color],
        _scan_detector=lambda prompt_free: broad if prompt_free else prompted,
        _match_live_object=Registration._match_live_object,
        _same_detection_mask=Registration._same_detection_mask,
        _detect_focused_label=Registration._detect_focused_label,
        _lift_scan_candidates=Mock(return_value=[("apple", (0., 0., 1.), color.ts, geometry)]),
    )

    owner._synchronized_color = Registration._synchronized_color.__get__(owner)
    assert Registration._refresh_live_object(owner, cloud, snapshot, "apple") is not None
    assert owner._lift_scan_candidates.call_args.args[0].detections == [distinct, apple]
    assert owner._lift_scan_candidates.call_args.kwargs["only"] is apple
    assert prompted.conf == .6


def test_live_pickup_annotates_only_after_existing_depth_and_preserves_registry(monkeypatch):
    from threading import RLock
    from unittest.mock import Mock

    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule as Registration,
    )

    cloud, snapshot, mask = _live_identity_fixture()
    monkeypatch.setenv("OPENYAM_SCAN_EVIDENCE_DIR", "/evidence")
    record = Mock(side_effect=OSError("storage unavailable"))
    monkeypatch.setattr(
        "openyam_coordinator_agentic.dense_scene_registration._record_pickup_scene_evidence", record,
    )
    observation = SimpleNamespace(
        object_id="recorded-apple", revision=7, state="observed", label="apple",
        geometry=SimpleNamespace(pointcloud=cloud),
    )
    refreshed = PointCloud2.from_numpy(cloud.points_f32(), "world", cloud.ts)
    projected = Mock()
    result = Mock()
    result.voxel_downsample.return_value = "fresh scene"
    fallback = Mock()
    fallback.voxel_downsample.return_value = "original scene"
    order = []
    monkeypatch.setattr("openyam_coordinator_agentic.dense_scene_registration.time.time", lambda: 3.0)
    owner = SimpleNamespace(
        registry=SimpleNamespace(resolve=Mock(return_value=observation)),
        config=SimpleNamespace(max_frame_age_s=2.0),
        _scene_commit_lock=RLock(),
        _live_depth_snapshot=lambda: snapshot,
        _verify_pickup_depth=Mock(side_effect=lambda *_: order.append("verify") or cloud),
        _refresh_live_object=Mock(side_effect=lambda *_: order.append("annotate") or (refreshed, mask)),
        confirm_pickup_source=Mock(return_value=True),
        _project_scene_cloud=Mock(return_value=projected),
        _project_owned_pickup_scene=Mock(return_value=result),
        _exclude_observed_geometry=Mock(return_value=fallback),
    )
    pickup = Registration.get_live_pickup_snapshot
    assert pickup(owner, "recorded-apple", 7) == (refreshed, "fresh scene")
    assert record.call_args.args[-1] is mask
    assert order == ["verify", "annotate"]
    owner._project_owned_pickup_scene.assert_called_once_with(snapshot, mask)
    assert (observation.object_id, observation.revision, observation.geometry.pointcloud) == (
        "recorded-apple", 7, cloud,
    )

    owner._refresh_live_object.side_effect = None
    owner._refresh_live_object.return_value = None
    assert pickup(owner, "recorded-apple", 7) == (cloud, "original scene")
    assert record.call_args.args[-1] is None
    owner._exclude_observed_geometry.assert_called_once_with(projected, cloud, observation)

    owner._refresh_live_object.reset_mock()
    owner._verify_pickup_depth.side_effect = ValueError("Object moved or is obscured. Detect again.")
    with pytest.raises(ValueError, match="Object moved"):
        pickup(owner, "recorded-apple", 7)
    owner._refresh_live_object.assert_not_called()


def test_cold_apple_annotation_rechecks_new_depth_instead_of_using_aged_scene(monkeypatch):
    from threading import RLock
    from unittest.mock import Mock

    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule as Registration,
    )

    cloud, first, mask = _live_identity_fixture()
    newer = (SimpleNamespace(ts=7.0), *first[1:])
    observation = SimpleNamespace(
        object_id="apple", revision=1, state="observed", label="apple",
        geometry=SimpleNamespace(pointcloud=cloud),
    )
    result = Mock()
    result.voxel_downsample.return_value = "new scene"
    owner = SimpleNamespace(
        registry=SimpleNamespace(resolve=Mock(return_value=observation)),
        config=SimpleNamespace(max_frame_age_s=2.0), _scene_commit_lock=RLock(),
        _live_depth_snapshot=Mock(side_effect=[first, newer]),
        _verify_pickup_depth=Mock(return_value=cloud),
        _refresh_live_object=Mock(return_value=(cloud, mask)),
        confirm_pickup_source=Mock(return_value=True),
        _project_scene_cloud=Mock(),
        _exclude_scene_object=Mock(),
        _exclude_observed_geometry=Mock(return_value=result),
    )

    monkeypatch.setattr("openyam_coordinator_agentic.dense_scene_registration.time.time", lambda: 7.0)
    assert Registration.get_live_pickup_snapshot(owner, "apple", 1) == (cloud, "new scene")
    assert [call.args[1] for call in owner._verify_pickup_depth.call_args_list] == [first, newer]
    owner._project_scene_cloud.assert_called_once_with(newer)
    owner._exclude_scene_object.assert_not_called()
