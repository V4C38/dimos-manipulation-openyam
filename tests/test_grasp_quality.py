"""The historical approach still uses the current collision and capture geometry."""

from itertools import islice
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from openyam_coordinator_agentic.grasp_quality import (
    SHELL_PREFERRED_BITE_DEPTH_M,
    GraspQualityConfig,
    GraspQualityFilter,
    _closing_span_bounds,
    carried_surface_translation,
    fit_round_shell,
)
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry
from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule


@pytest.mark.parametrize("collision_at,short_result", [
    (.040, "palm_object_collision"), (.055, None), (None, None),
])
def test_shorter_sweep_reuses_only_exact_approach_samples(monkeypatch, collision_at, short_result):
    geometry = object.__new__(GripperGeometry)
    geometry.parts = []
    geometry._insertion_parts = []
    geometry._insertion_contact_parts = []
    monkeypatch.setattr(geometry, "support_clearance", lambda *args, **kwargs: 1.0)
    checked = []

    def at_position(position, *_):
        distance = position[2]
        checked.append(distance)
        if collision_at is not None and np.isclose(distance, collision_at, atol=1e-12):
            return "palm_object_collision"
        return None

    monkeypatch.setattr(geometry, "_obstruction_at_position", at_position)
    points = np.empty((0, 3))
    samples = {}

    def sweep(distance):
        return geometry.obstruction(
            np.eye(4), points, None, points, support_z=-1, clearance=.003,
            approach_distance=distance, sample_checks=samples,
        )

    assert sweep(.060) == ("palm_object_collision" if collision_at is not None else None)
    checked.clear()
    assert sweep(.040) == short_result
    assert checked == []
    sweep(.041)
    assert checked


def test_open_insertion_checks_verified_aperture_and_closing_contact():
    from dimos.manipulation.grasp_verification import GraspVerificationConfig

    model = Path(__file__).parents[1] / "docs/workspace/yam_collision.urdf"
    geometry = GripperGeometry(model, GraspVerificationConfig(open_tolerance=.15))
    unverified = GripperGeometry(model, GraspVerificationConfig(enabled=False))

    def obstruction(jaws, local_point):
        target = np.eye(4)
        target[:3, 3] = [.1, -.3, .08]
        points = np.array([local_point]) + target[:3, 3]
        return jaws.obstruction(
            target, points, cKDTree(points), np.empty((0, 3)), support_z=-.02,
            clearance=.003, approach_distance=.025,
        )

    # The central space below the physical fingertips is crossed only by
    # the artificial distal padding during closure, after insertion ends.
    assert obstruction(geometry, [0, 0, -.035]) is None
    assert obstruction(unverified, [0, 0, -.035]) == "scene_insertion_collision"
    preview = geometry.with_unverified_opening()
    assert obstruction(preview, [0, 0, -.035]) == "scene_insertion_collision"
    assert obstruction(geometry, [0, 0, -.035]) is None

    # The physical closing stroke, the distal padding of each open finger,
    # and the full permitted 15% aperture shortfall still block real geometry.
    for point in ([0, 0, -.020], [0, -.048, -.043], [0, .048, -.043],
                  [0, -.035, -.043], [0, .035, -.043]):
        assert obstruction(geometry, point) == "scene_insertion_collision"


def test_contact_opening_fraction_uses_projected_grasp_width():
    quality = object.__new__(GraspQualityFilter)
    quality._open_extents = np.array([.1, .02, .04])
    assert quality.contact_opening_fraction({"retained": []}) is None
    assert quality.contact_opening_fraction({"retained": [{"closing_span_m": .05}]}) == .50
    assert quality.contact_opening_fraction({"retained": [{"closing_span_m": .08}]}) == pytest.approx(.80)
    assert quality.contact_opening_fraction({"retained": [{"closing_span_m": .11}]}) is None


@pytest.mark.parametrize("shape", ["round", "box", "irregular"])
def test_carried_surface_translation_uses_measured_geometry(shape):
    phi, theta = np.meshgrid(np.linspace(0.20, 1.40, 20), np.linspace(0, 2 * np.pi, 25))
    points = 0.035 * np.column_stack((
        (np.sin(phi) * np.cos(theta)).ravel(),
        (np.sin(phi) * np.sin(theta)).ravel(),
        np.cos(phi).ravel(),
    ))
    if shape == "box":
        points *= .035 / np.abs(points).max(axis=1, keepdims=True)
    if shape == "irregular":
        points[:, 0] *= 0.7 + 0.2 * np.sin(theta.ravel() * 3)
    displacement = np.array([-.001, -.036, -.002])
    observed = points + displacement
    measured = carried_surface_translation(points, observed)
    np.testing.assert_allclose(measured, displacement, atol=.001)
    observed[:, 2] = .06
    assert carried_surface_translation(points, observed) is None


def test_round_shell_seed_keeps_measured_clearance_checks(monkeypatch):
    workspace = Path(__file__).resolve().parents[1] / "docs/workspace"
    profile = json.loads((workspace / "openyam_bench.json").read_text())
    geometry = GripperGeometry(workspace / "yam_collision.urdf")
    quality = GraspQualityFilter(
        profile["gripper"], profile["grasp_frame_to_tcp"],
        GraspQualityConfig(**profile["grasp_quality"]), geometry,
    )
    height = np.linspace(-1, 1, 2300)
    azimuth = np.arange(len(height)) * np.pi * (3 - np.sqrt(5))
    radius = np.sqrt(1 - height**2)
    shell = np.column_stack((radius * np.cos(azimuth), radius * np.sin(azimuth), height))
    visible = shell[(shell @ [-0.495, 0.19, 0.81]) > 0.06]
    points = visible * [0.043, 0.040, 0.035] + [0.010, -0.341, 0.015]
    x, y = np.meshgrid(np.linspace(0.18, 0.29, 12), np.linspace(-0.35, -0.25, 12))
    cloud = PointCloud2.from_numpy(points, "world", 4.0)
    scene = PointCloud2.from_numpy(np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.02))),
                                   "world", 4.0)

    shuffled = PointCloud2.from_numpy(np.random.default_rng(7).permutation(points), "world", 4.0)
    shell_fit = fit_round_shell(cloud, -.02)
    shuffled_fit = fit_round_shell(shuffled, -.02)
    assert shell_fit is not None and shuffled_fit is not None
    np.testing.assert_allclose(shell_fit[:2], shuffled_fit[:2], atol=1e-7)
    assert shell_fit[2] == pytest.approx(shuffled_fit[2], abs=1e-7)

    clear, report = quality.shell_candidates(
        cloud, scene, support_z=-0.02, approach_distance=0.04,
    )
    assert 0 < len(clear.candidates) <= 3
    assert report["proposal_source"] == "round_shell"
    preferred_axes = clear.candidates[0].pose.orientation.to_rotation_matrix()
    assert abs(preferred_axes[2, 1]) < 1e-9
    assert preferred_axes[2, 2] >= np.cos(np.deg2rad(5)) - 1e-9
    tracking_counts = [item["tracking_samples_passed"] for item in report["retained"]]
    assert tracking_counts[0] == max(tracking_counts)
    assert 0 < tracking_counts[0] <= len(profile["grasp_quality"]["tracking_error_samples"])
    for candidate in report["retained"]:
        assert candidate["checked_standoff"] == 0.04
        assert candidate["fitted_sweep_margin_m"] >= 0.0035
        assert np.ptp(candidate["fitted_pad_contact_travel_m"]) <= 0.005

    worst_tracking = quality.config.model_copy(
        update={"tracking_error_samples": (((0.0, -0.09, 0.015), (0.0, 0.0, 0.0)),)},
    )
    quality.config = worst_tracking
    clear, report = quality.shell_candidates(cloud, scene, support_z=-.02, approach_distance=.04)
    assert clear.candidates
    assert all(item["tracking_samples_passed"] == 0 for item in report["retained"])

    collision_checks = []

    def block(*args, **kwargs):
        collision_checks.append(kwargs["approach_distance"])
        return "scene_insertion_collision"

    monkeypatch.setattr(geometry, "obstruction", block)
    blocked, report = quality.shell_candidates(
        cloud, scene, support_z=-0.02, approach_distance=0.041,
    )
    assert not blocked.candidates
    assert collision_checks and all(distance == 0.041 for distance in collision_checks)
    assert report["rejected"]["scene_insertion_collision"] == len(collision_checks)


def test_round_shell_rejects_straight_wall_with_apparent_round_residual():
    angle, height = np.meshgrid(np.linspace(-np.pi / 6, np.pi / 6, 36), np.linspace(.005, .06, 20))
    points = np.column_stack((.04 * np.cos(angle).ravel(), .04 * np.sin(angle).ravel(), height.ravel()))
    assert fit_round_shell(PointCloud2.from_numpy(points, "world", 1), 0) is None


def test_recorded_pickup_geometry_replays_the_same_after_relabeling():
    from dimos.msgs.geometry_msgs.Transform import Transform
    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule,
    )
    from openyam_coordinator_agentic.grasp_quality import pose_matrix
    from openyam_coordinator_agentic.pick_and_place_module import OpenYamPickAndPlaceModule

    recording = Path(__file__).parent / "recordings/run-id-20261201T150408Z-apple10-supported-reset"
    events = map(
        json.loads, (recording / "batch/attempts/02/backend.jsonl").read_text().splitlines(),
    )
    measured = next(event for event in events if event["event"] == "OpenYAM grasp perception")
    camera = json.loads((recording / "camera-pose.json").read_text())
    optical = Transform(
        frame_id="world", child_frame_id="optical", translation=Vector3(*camera["position"]),
        rotation=Quaternion(*camera["orientation"]),
    )
    with np.load(recording / "rgbd/1796137540.463193.npz") as data:
        stamp = float(data["depth_ts"])
        snapshot = (
            SimpleNamespace(data=data["depth"], ts=stamp), optical,
            SimpleNamespace(K=data["K"].ravel()),
        )
    points = DenseObjectSceneRegistrationModule._project_scene_cloud(snapshot).points_f32()
    lower = np.asarray(measured["bounds_min_m"]) - .001
    upper = np.asarray(measured["bounds_max_m"]) + .001
    selected = ((points >= lower) & (points <= upper)).all(axis=1)
    cloud = PointCloud2.from_numpy(points[selected], "world", stamp).voxel_downsample(.002)
    scene = PointCloud2.from_numpy(points[~selected], "world", stamp).voxel_downsample(.003)
    workspace = Path(__file__).resolve().parents[1] / "docs/workspace"
    profile = json.loads((workspace / "openyam_bench.json").read_text())
    quality = GraspQualityFilter(
        profile["gripper"], profile["grasp_frame_to_tcp"],
        GraspQualityConfig(**profile["grasp_quality"]),
        GripperGeometry(workspace / "yam_collision.urdf"),
    )
    owner = SimpleNamespace(
        config=SimpleNamespace(support_plane_z_m=-.020, fitted_shell_standoff_m=.025),
        _grasp_quality=quality, _clear_selection=lambda: None,
        _pickup_geometry=lambda _: (cloud, scene), _observation_failure=lambda _: None,
        _failed_grasps=[],
    )
    hypotheses = []

    class AdmissionObserved(Exception):
        """End offline replay before a motion reservation is possible."""

    def record_admission(_, __, object_cloud, scene_cloud, failures, *, round_shell):
        assert round_shell is not None
        candidates, report, _ = OpenYamPickAndPlaceModule._fitted_shell_batch(
            owner, object_cloud, scene_cloud, round_shell, failures,
        )
        assert candidates.candidates
        hypotheses.append(
            ([pose_matrix(candidate).tolist() for candidate in candidates.candidates], report)
        )
        raise AdmissionObserved

    owner._preferred_grasp_batch = record_admission
    for label in ("apple", "rigid red sphere", "unlabeled object"):
        observation = {"object_id": "recorded-instance", "label": label}
        owner._scene = SimpleNamespace(get_objects=lambda: [observation])
        with pytest.raises(AdmissionObserved):
            OpenYamPickAndPlaceModule._pick_once(owner, "recorded-instance", None)

    assert len(hypotheses) == 3 and all(item == hypotheses[0] for item in hypotheses)


def test_shell_contact_correction_rebalances_jaws_with_a_checked_short_path(monkeypatch):
    workspace = Path(__file__).resolve().parents[1] / "docs/workspace"
    profile = json.loads((workspace / "openyam_bench.json").read_text())
    geometry = GripperGeometry(workspace / "yam_collision.urdf")
    quality = GraspQualityFilter(
        profile["gripper"], profile["grasp_frame_to_tcp"],
        GraspQualityConfig(**profile["grasp_quality"]), geometry,
    )
    center = np.array([0.03256, -0.38765, 0.01611])
    radii = np.array([0.03696, 0.03709, 0.03611])
    fitted = center, radii, 0.003, np.array([0.02, 0.0])
    height = np.linspace(-1, 1, 2300)
    azimuth = np.arange(len(height)) * np.pi * (3 - np.sqrt(5))
    radius = np.sqrt(1 - height**2)
    shell = np.column_stack((radius * np.cos(azimuth), radius * np.sin(azimuth), height))
    visible = shell[(shell @ [-0.495, 0.19, 0.81]) > 0.06]
    cloud = PointCloud2.from_numpy(visible * radii + center, "world", 4.0)
    x, y = np.meshgrid(np.linspace(0.18, 0.29, 12), np.linspace(-0.35, -0.25, 12))
    scene = PointCloud2.from_numpy(np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.02))),
                                   "world", 4.0)
    attained = np.eye(4)
    attained[:3, :3] = Rotation.from_euler("ZY", [60, 16.8], degrees=True).as_matrix()
    attained[:3, 3] = [0.04285, -0.38051, 0.06027]
    requested = attained.copy()
    requested[:3, 3] -= [0.00287, -0.00761, 0.00744]
    options = dict(support_z=-0.02, raw_score=0.8, historical_fallback=True, requested=requested)
    usable, initial_depth, initial_balance = quality.shell_bite(attained, fitted)
    assert not usable and initial_balance is not None and initial_balance > 0.009
    assert SHELL_PREFERRED_BITE_DEPTH_M < initial_depth <= 0.046

    corrections = quality.shell_contact_corrections(attained, fitted, cloud, scene, **options)
    assert 0 < len(corrections) <= 3
    assert quality.shell_bite(corrections[0], fitted)[1] <= SHELL_PREFERRED_BITE_DEPTH_M
    assert (corrections[0][:3, 3] - attained[:3, 3]) @ attained[:3, 2] < 0
    for pose in corrections:
        valid, depth, balance = quality.shell_bite(pose, fitted)
        assert valid and depth <= 0.046 and balance is not None and balance < initial_balance
        shift = pose[:3, 3] - attained[:3, 3]
        assert 0 < np.linalg.norm(shift) <= 0.014
        assert shift @ attained[:3, 1] > 0

    obstruction = geometry.obstruction

    def block_depth_change(pose, *args, **kwargs):
        shift = pose[:3, 3] - attained[:3, 3]
        if abs(shift @ attained[:3, 2]) > 1e-8:
            return "scene_insertion_collision"
        return obstruction(pose, *args, **kwargs)

    monkeypatch.setattr(geometry, "obstruction", block_depth_change)
    lateral = quality.shell_contact_corrections(attained, fitted, cloud, scene, **options)
    assert lateral
    for pose in lateral:
        shift = pose[:3, 3] - attained[:3, 3]
        assert shift @ attained[:3, 2] == pytest.approx(0, abs=1e-8)

    # An accepted but shallow bite can also be improved. A blocked moving
    # correction leaves the already verified stationary pose available.
    balanced = attained.copy()
    balanced[:3, 3] += 0.006 * attained[:3, 1]
    baseline = quality.shell_bite(balanced, fitted)
    assert baseline[0]
    assert baseline[1] > SHELL_PREFERRED_BITE_DEPTH_M
    assert not quality.shell_contact_corrections(balanced, fitted, cloud, scene, **options)
    assert quality.shell_bite(balanced, fitted) == baseline

    monkeypatch.setattr(geometry, "obstruction", obstruction)
    deeper = quality.shell_contact_corrections(balanced, fitted, cloud, scene, **options)
    assert deeper
    for pose in deeper:
        valid, depth, _ = quality.shell_bite(pose, fitted)
        assert valid and depth <= SHELL_PREFERRED_BITE_DEPTH_M
        shift = pose[:3, 3] - balanced[:3, 3]
        assert -0.006 - 1e-9 <= shift @ balanced[:3, 2] < 0

    # The hardware can settle just outside the closing-depth limit while
    # already centered. Keep the jaws open and check a deeper attained pose.
    shallow = balanced.copy()
    shallow[:3, 3] += (0.048 - baseline[1]) * balanced[:3, 2]
    allowed, depth, imbalance = quality.shell_bite(shallow, fitted)
    assert not allowed and depth == pytest.approx(0.048)
    assert imbalance is not None and imbalance <= 0.009
    recovered = quality.shell_contact_corrections(shallow, fitted, cloud, scene, **options)
    assert recovered
    for target in recovered:
        valid, depth, _ = quality.shell_bite(target, fitted)
        assert valid and depth <= 0.044 + 1e-9
        displacement = target[:3, 3] - shallow[:3, 3]
        assert np.linalg.norm(displacement) <= 0.014
        assert displacement @ shallow[:3, 2] < 0

    requested_capture = deeper[0]
    missed_capture = requested_capture.copy()
    missed_capture[:3, 3] += .0072 * requested_capture[:3, 2]
    capture_corrections = quality.shell_contact_corrections(
        missed_capture, fitted, cloud, scene,
        **(options | {"requested": requested_capture, "capture_missed": True}),
    )
    assert capture_corrections
    assert any(np.allclose(target, requested_capture) for target in capture_corrections)
    assert all(
        np.linalg.norm(target[:3, 3] - missed_capture[:3, 3]) <= .014
        and quality.shell_bite(target, fitted)[0]
        for target in capture_corrections
    )

    # Secure deep contacts do not inspect scene points or build a tree.
    already_deep = deeper[0]
    unused_scene = SimpleNamespace(
        frame_id=scene.frame_id,
        points_f32=lambda: pytest.fail("secure bite requested scene geometry"),
    )
    assert not quality.shell_contact_corrections(already_deep, fitted, cloud, unused_scene, **options)

    checked_start = []

    def block_start(pose, *_args, **_kwargs):
        checked_start.append(pose.copy())
        return "scene_insertion_collision"

    monkeypatch.setattr(geometry, "obstruction", block_start)
    assert not quality.shell_contact_corrections(attained, fitted, cloud, scene, **options)
    assert len(checked_start) == 1
    np.testing.assert_array_equal(checked_start[0], attained)


@pytest.mark.parametrize("count", [1, 2, 3, 50, 51, 256, 1024])
def test_closing_span_matches_numpy_linear_quantiles(count):
    values = np.random.default_rng(count).normal(0.0, 0.03, count)
    np.testing.assert_array_equal(
        _closing_span_bounds(values.copy()), np.quantile(values, [0.02, 0.98])
    )


@pytest.mark.parametrize(("offset", "width", "recoverable_shift"), [
    (.021, .058, .013),
    (-.021, .058, -.013),
    (0, .090, None),
    (.030, .002, None),
    (.031, .058, None),
])
def test_stationary_closing_fit_reports_only_bounded_one_sided_misses(
    offset, width, recoverable_shift,
):
    x, y = np.meshgrid(np.linspace(offset - width / 2, offset + width / 2, 26),
                       np.linspace(-.02, .02, 20))
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points - [0, 0, .1], frame_id="world")
    quality = GraspQualityFilter(
        {"extents_open": [.08, .08, .08], "offset_open": [0, 0, 0]}, np.eye(4).tolist(),
        GraspQualityConfig(min_occupied_voxels=8), SimpleNamespace(),
    )
    candidates = GraspCandidateArray(Header(1., "world"), [
        GraspCandidate(Pose(position=Vector3(0, 0, 0)), score=.9),
    ])
    retained, report = quality.filter(
        candidates, cloud, scene, support_z=-.1, approach_distance=0, stationary_close=True,
    )

    assert not retained.candidates
    assert report["rejected"] == {"object_does_not_fit": 1}
    assert report["closing_fit"].get("recoverable_shift_m") == (
        pytest.approx(recoverable_shift, abs=.001) if recoverable_shift else None
    )


@pytest.mark.parametrize(("right_edge", "obstruction", "rejection"), [
    (.04435, None, None),
    (.04615, None, None),
    (.04615, "scene_insertion_collision", "scene_insertion_collision"),
    (.04615, "palm_object_collision", "palm_object_collision"),
    (.04615, "support_plane_collision", "support_plane_collision"),
    (.04795, None, "object_does_not_fit"),
])
def test_stationary_fit_uses_physical_opening_and_still_checks_obstruction(
    right_edge, obstruction, rejection,
):
    x, y = np.meshgrid(np.linspace(-.014, right_edge, 26), np.linspace(-.02, .02, 20))
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points - [0, 0, .1], frame_id="world")

    def check_clearance(*_args, stationary_close, **_kwargs):
        assert stationary_close
        return obstruction

    geometry = SimpleNamespace(obstruction=check_clearance, support_clearance=lambda *_a, **_k: .1)
    quality = GraspQualityFilter(
        {"extents_open": [.0939, .08, .08], "offset_open": [0, 0, 0]}, np.eye(4).tolist(),
        GraspQualityConfig(), geometry,
    )
    candidates = GraspCandidateArray(Header(1., "world"), [
        GraspCandidate(Pose(position=Vector3(0, 0, 0)), score=.9),
    ])
    _, approach = quality.filter(
        candidates, cloud, scene, support_z=-.1, approach_distance=.04, historical_fallback=True,
    )
    assert approach["rejected"] == {"object_does_not_fit": 1}

    retained, report = quality.filter(
        candidates, cloud, scene, support_z=-.1, approach_distance=0,
        historical_fallback=True, stationary_close=True,
    )
    assert bool(retained.candidates) == (rejection is None)
    assert report["rejected"] == ({} if rejection is None else {rejection: 1})
    assert bool(report["closing_fit"].get("fits_physical_aperture")) == (right_edge < .04695)


@pytest.mark.parametrize("allow_half_turn", [True, False])
def test_outward_grasp_prefers_only_its_clear_half_turn(allow_half_turn):
    outward = GraspCandidate(
        Pose(
            position=Vector3(0, -.3, .04),
            orientation=Quaternion(*Rotation.from_euler("z", -90, degrees=True).as_quat()),
        ),
        score=.9,
    )
    lateral = GraspCandidate(Pose(position=Vector3(0, -.32, .04)), score=.8)
    candidates = GraspCandidateArray(Header(1., "world"), [outward, lateral])
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        pregrasp_offset=.06, pregrasp_fallback_offset_m=.04, support_plane_z_m=-.02,
    )
    checks = []

    def check_variant(batch, *_args, approach_distance, **_kwargs):
        [candidate] = batch.candidates
        checks.append((candidate.pose, approach_distance))
        if candidate.pose.position == lateral.pose.position or allow_half_turn:
            return batch, {"rejected": {}}
        return type(batch)(batch.header, []), {"rejected": {"scene_insertion_collision": 1}}

    engine._grasp_quality = SimpleNamespace(filter=check_variant)
    quality = {"retained": [{"raw_score": candidate.score} for candidate in candidates.candidates]}
    options = engine._planning_options(candidates, object(), object(), quality)
    first = list(islice(options, 4 if allow_half_turn else 3))
    actual = [(rank, distance, variant) for rank, _, _, distance, variant in first]
    if allow_half_turn:
        assert actual == [
            (0, .06, "half_turn"), (1, .06, "generated"),
            (0, .06, "generated"), (1, .06, "half_turn"),
        ]
        preferred = first[0][2]
        assert preferred.position == outward.pose.position
        np.testing.assert_allclose(
            preferred.orientation.to_rotation_matrix()[:, 2],
            outward.pose.orientation.to_rotation_matrix()[:, 2],
        )
        shorter = list(islice(options, 2))
        assert [(rank, distance, variant) for rank, _, _, distance, variant in shorter] == [
            (0, .04, "half_turn"), (0, .04, "generated"),
        ]
    else:
        assert actual == [(0, .06, "generated"), (1, .06, "generated"), (1, .06, "half_turn")]
    assert [pose.position for pose, distance in checks if distance == .06] == [
        outward.pose.position, lateral.pose.position,
    ]


def test_historical_approach_prioritizes_top_grasps_without_waiving_fit_or_clearance():
    axis = np.linspace(-0.02, 0.02, 20)
    x, y = np.meshgrid(axis, axis)
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points - [0, 0, 0.1], frame_id="world")

    class Geometry:
        def support_clearance(self, tcp, support_z, **_kwargs):
            return tcp[2, 3] - support_z

        def obstruction(self, tcp, *_args, **kwargs):
            assert kwargs["support_z"] == -0.1
            assert kwargs["approach_distance"] == 0.06
            if tcp[2, 3] == 0.01:
                return "support_plane_collision"

    def proposal(tilt, *, score=0.9, x=0, z=0):
        return GraspCandidate(
            Pose(
                position=Vector3(x, 0, z),
                orientation=Quaternion(*Rotation.from_euler("x", tilt, degrees=True).as_quat()),
            ),
            score=score,
        )

    top, shallow, side = proposal(0), proposal(30, score=0.95), proposal(75, score=0.95)
    candidates = GraspCandidateArray(Header(1.0, "world"), [
        side, shallow, top, proposal(50), proposal(100), proposal(0, x=0.03),
        proposal(0, score=0.6), proposal(0, z=0.01),
    ])
    checker = GraspQualityFilter(
        {"extents_open": [0.08, 0.08, 0.08], "offset_open": [0, 0, 0]},
        np.eye(4).tolist(), GraspQualityConfig(), Geometry(),
    )
    strict, strict_report = checker.filter(
        candidates, cloud, scene, support_z=-0.1, approach_distance=0.06,
    )
    assert strict.candidates == []
    assert strict_report["rejected"]["insufficient_opposing_contacts"] >= 1

    retained, report = checker.filter(
        candidates, cloud, scene, support_z=-0.1, approach_distance=0.06,
        historical_fallback=True,
    )
    assert [candidate.pose for candidate in retained.candidates] == [
        top.pose, shallow.pose, side.pose,
    ]
    assert report["historical_fallback"]
    assert report["rejected"] == {
        "approach_tilt": 2, "object_does_not_fit": 1, "low_raw_score": 1,
        "support_plane_collision": 1,
    }
    assert report["retained"][0]["left_contact_points"] == 0
    assert report["retained"][0]["right_contact_points"] == 0


def test_grasp_ranking_prefers_clearance_without_rejecting_a_valid_pose():
    axis = np.linspace(-.02, .02, 20)
    x, y = np.meshgrid(axis, axis)
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points - [0, 0, .1], frame_id="world")

    class Geometry:
        def support_clearance(self, tcp, _support_z, **_kwargs):
            return .004 + tcp[2, 3]

        def obstruction(self, *_args, **_kwargs):
            return None

    tighter = GraspCandidate(Pose(position=Vector3(0, 0, 0)), score=.94)
    clearer = GraspCandidate(Pose(position=Vector3(0, 0, .011)), score=.88)
    checker = GraspQualityFilter(
        {"extents_open": [.08, .08, .08], "offset_open": [0, 0, 0]},
        np.eye(4).tolist(), GraspQualityConfig(), Geometry(),
    )

    retained, report = checker.filter(
        GraspCandidateArray(Header(1., "world"), [tighter, clearer]),
        cloud, scene, support_z=-.1, approach_distance=.06, historical_fallback=True,
    )

    assert [item.pose for item in retained.candidates] == [clearer.pose, tighter.pose]
    assert [item["support_clearance_m"] for item in report["retained"]] == [.015, .004]


def test_pickup_rechecks_a_shallower_pose_against_the_measured_gripper_and_scene():
    workspace = Path(__file__).parents[1] / "docs/workspace"
    bench = json.loads((workspace / "openyam_bench.json").read_text())
    geometry = GripperGeometry(workspace / "yam_collision.urdf")
    checker = GraspQualityFilter(
        bench["gripper"], bench["grasp_frame_to_tcp"], GraspQualityConfig(), geometry
    )
    x, y = np.meshgrid(np.linspace(-0.012, 0.012, 20), np.linspace(-0.018, 0.018, 20))
    points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 0.02)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points + [0.2, 0, -0.04], frame_id="world")
    blocked = GraspCandidate(Pose(position=Vector3(0, 0, 0.025)), score=0.9)
    raw = GraspCandidateArray(Header(1.0, "world"), [blocked])
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        pregrasp_offset=0.06, pregrasp_fallback_offset_m=0.04, support_plane_z_m=-0.02
    )
    engine._grasp_quality = checker
    engine._grasp_generator = SimpleNamespace(propose_grasps=lambda _: raw)

    retained, report = engine._prepare_candidates(cloud, scene)

    assert report["historical_fallback"]["rejected"]["support_plane_collision"] == 1
    assert len(retained.candidates) == len(report["retained"])
    assert [item["contact_retreat_m"] for item in report["retained"]] == [
        0.005, 0.010, 0.015,
    ]
    assert np.isclose(retained.candidates[0].pose.position.z, 0.03)
    assert any(distance == 0.04 for _, _, _, distance, _ in engine._planning_options(
        retained, cloud, scene, report
    ))
    obstruction = checker.filter(
        raw, cloud, scene, support_z=-0.02, approach_distance=0.06, historical_fallback=True
    )
    assert not obstruction[0].candidates


def test_capture_uses_manufacturer_fingertips_and_keeps_the_extended_collision_sweep():
    workspace = Path(__file__).parents[1] / "docs/workspace"
    bench = json.loads((workspace / "openyam_bench.json").read_text())
    geometry = GripperGeometry(workspace / "yam_collision.urdf")
    gripper, transform = bench["gripper"], bench["grasp_frame_to_tcp"]
    geometry.validate_capture(gripper, transform)
    with pytest.raises(ValueError, match="physical fingertips"):
        geometry.validate_capture({**gripper, "fingertip_depth": 0.1668425}, transform)
    assert geometry.vertices[:, 2].min() == pytest.approx(-0.0468425)

    x, y = np.meshgrid(np.linspace(-0.012, 0.012, 20), np.linspace(-0.018, 0.018, 20))
    points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 0.02)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points + [0.2, 0, -0.04], frame_id="world")
    reachable = GraspCandidate(Pose(position=Vector3(0, 0, 0.042)), score=0.9)
    fingertips_short = GraspCandidate(Pose(position=Vector3(0, 0, 0.06)), score=0.9)
    checker = GraspQualityFilter(gripper, transform, GraspQualityConfig(), geometry)
    candidates = GraspCandidateArray(Header(1.0, "world"), [reachable, fingertips_short])
    retained, report = checker.filter(
        candidates, cloud, scene, support_z=-0.02, approach_distance=0.04,
        historical_fallback=True,
    )
    assert [item.pose for item in retained.candidates] == [reachable.pose]
    assert report["rejected"] == {"insufficient_capture_support": 1}

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        pregrasp_offset=0.06, pregrasp_fallback_offset_m=0.04, support_plane_z_m=-0.02,
    )
    too_shallow = GraspCandidate(Pose(position=Vector3(0.02, 0, 0.054)), score=0.9)
    engine._grasp_generator = SimpleNamespace(propose_grasps=lambda _: type(candidates)(
        candidates.header, [too_shallow],
    ))
    engine._grasp_quality = checker
    recovered, recovery_report = engine._prepare_candidates(cloud, scene)
    assert len(recovered.candidates) == 1
    assert np.allclose(recovered.candidates[0].pose.position.to_list(), [0.008, 0, 0.045])
    assert recovery_report["recentered_contacts"][-1]["retreat_m"] == -0.009


def test_stationary_close_checks_full_finger_stroke_and_real_scene_rays():
    workspace = Path(__file__).parents[1] / "docs/workspace"
    geometry = GripperGeometry(workspace / "yam_collision.urdf")
    assert len(geometry._stationary_parts) == 7
    assert geometry._stationary_vertices[:, 2].min() == pytest.approx(-0.0268425)

    def pose(position, quaternion):
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
        transform[:3, 3] = position
        return transform

    def check(tcp, points, *, stationary=False, distance=0.0):
        return geometry.obstruction(
            tcp, points, cKDTree(points), np.empty((0, 3)), support_z=-0.02,
            clearance=0.003, approach_distance=distance, stationary_close=stationary,
        )

    # 161552 lateral A1, line 175. These depth rays touched only the additional
    # transit padding around the right jaw.
    first = pose([0.0372614, -0.3842592, 0.0588825], [-0.0428299, 0.0434323, 0.6078488, 0.7917064])
    padded_only = np.array([
        [-0.0048132, -0.3879012, 0.0150750],
        [-0.0049361, -0.3869608, 0.0139192],
        [-0.0054060, -0.3879129, 0.0148697],
    ])
    assert check(first, padded_only) == "scene_insertion_collision"
    assert check(first, padded_only, stationary=True) is None

    # 161552 lateral A2, line 338. The unowned pixel (934, 172) still
    # intersects the physical finger cover, so both phases must reject it.
    blocked = pose([0.0278936, -0.4002631, 0.0573836], [-0.0156886, 0.0044776, 0.3855742, 0.9225326])
    physical_hit = np.array([[0.0340477, -0.4238574, 0.0380182]])
    assert check(blocked, physical_hit, stationary=True) == "scene_insertion_collision"

    for _, vertices, _ in geometry._stationary_parts:
        local = np.vstack((vertices.mean(axis=0), vertices[np.argmin(vertices[:, 2])]))
        unrelated = local @ first[:3, :3].T + first[:3, 3]
        assert check(first, unrelated, stationary=True) == "scene_insertion_collision"
    on_bench = pose([0, 0, 0], [0, 0, 0, 1])
    assert check(on_bench, padded_only, stationary=True) == "support_plane_collision"
    with pytest.raises(ValueError, match="zero approach distance"):
        check(first, padded_only, stationary=True, distance=0.01)


def test_repeated_grasp_checks_reuse_geometry_until_cloud_coordinates_change():
    axis = np.linspace(-.02, .02, 20)
    x, y = np.meshgrid(axis, axis)
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    scene = PointCloud2.from_numpy(points - [0, 0, .1], frame_id="world")

    class Geometry:
        checks = 0

        def support_clearance(self, _tcp, support_z, **_kwargs):
            return -support_z

        def obstruction(self, _tcp, scene, _tree, object_points, **_kwargs):
            self.checks += 1
            if np.any(scene[:, 2] > -.05):
                return "scene_insertion_collision"
            if np.any(object_points[:, 2] > .01):
                return "palm_object_collision"

    raw = GraspCandidateArray(Header(1., "world"), [GraspCandidate(Pose(), score=.9)])
    geometry = Geometry()
    checker = GraspQualityFilter(
        {"extents_open": [.08, .08, .08], "offset_open": [0, 0, 0]},
        np.eye(4).tolist(), GraspQualityConfig(), geometry,
    )

    def check(standoff=.06, **options):
        return checker.filter(
            raw, cloud, scene, support_z=-.1, approach_distance=standoff,
            historical_fallback=True, **options,
        )

    assert len(check()[0].candidates) == 1
    assert len(check()[0].candidates) == 1
    assert geometry.checks == 1
    assert len(check(.04)[0].candidates) == 1
    assert geometry.checks == 2

    cloud.points_f32()[0, 2] = .025
    assert check()[1]["rejected"] == {"palm_object_collision": 1}
    scene.points_f32()[0, 2] = 0.
    assert check()[1]["rejected"] == {"scene_insertion_collision": 1}
    assert geometry.checks == 4
    assert check(0)[1]["rejected"] == {"scene_insertion_collision": 1}
    assert check(0, stationary_close=True)[1]["stationary_close"] is True
    assert check(0)[1]["rejected"] == {"scene_insertion_collision": 1}
    assert geometry.checks == 6


def test_round_object_center_completes_the_visible_surface_using_the_bench():
    from openyam_coordinator_agentic.grasp_quality import round_object_center

    radius = 0.035
    center = np.array([0.03, -0.36, 0.015])
    phi, theta = np.meshgrid(np.linspace(0.2, 1.2, 21), np.linspace(-1.0, 2.5, 31))
    points = center + radius * np.column_stack((
        (np.sin(phi) * np.cos(theta)).ravel(),
        (np.sin(phi) * np.sin(theta)).ravel(),
        np.cos(phi).ravel(),
    ))
    cloud = PointCloud2.from_numpy(points, "world", 10)

    fitted = round_object_center(cloud, -0.02)

    assert fitted is not None
    np.testing.assert_allclose(fitted, center, atol=0.001)


def test_level_closing_axis_preserves_orthogonal_forward_approach():
    from scipy.spatial.transform import Rotation

    from openyam_coordinator_agentic.grasp_quality import level_closing_axis

    tilted = Rotation.from_euler("ZX", [40, 20], degrees=True).as_matrix()
    leveled = level_closing_axis(tilted)

    assert leveled is not None
    assert leveled[2, 1] == 0
    np.testing.assert_allclose(leveled.T @ leveled, np.eye(3), atol=1e-10)
    assert np.linalg.det(leveled) == pytest.approx(1.0)
    assert leveled[:, 2] @ tilted[:, 2] > 0.9
