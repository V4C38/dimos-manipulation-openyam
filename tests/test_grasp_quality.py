"""The historical approach still uses the current collision and capture geometry."""

from itertools import islice
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from openyam_coordinator_agentic.grasp_quality import GraspQualityConfig, GraspQualityFilter
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry
from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule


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
        def support_clearance(self, tcp, support_z):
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
        def support_clearance(self, tcp, _support_z):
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
    workspace = Path(__file__).parents[1] / "workspace-config"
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
    workspace = Path(__file__).parents[1] / "workspace-config"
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
