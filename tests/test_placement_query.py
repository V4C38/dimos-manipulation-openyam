import math

import numpy as np
import pytest

from openyam_coordinator_agentic.manipulation_intent import rigid_matrix
from openyam_coordinator_agentic.placement_query import (
    HorizontalDisplacement,
    PlacementDestination,
    PlacementRegion,
)


def test_distance_only_candidates_preserve_exact_displacement_and_orientation():
    source = np.eye(4)
    source[:3, 3] = [.2, -.3, .04]
    poses = list(HorizontalDisplacement(.2).candidates(rigid_matrix(source), .5))
    bearings = {
        round(math.degrees(math.atan2(pose[1][3] + .3, pose[0][3] - .2))) % 360
        for _, pose in poses
    }
    assert {85, 95} <= bearings
    for error, pose in poses:
        assert error == 0
        assert math.dist(source[:2, 3], (pose[0][3], pose[1][3])) == pytest.approx(.2)
        assert np.array_equal(np.asarray(pose)[:3, :3], source[:3, :3])
        assert pose[2][3] == source[2, 3]


def test_bearing_and_explicit_range_rank_candidates_by_distance_error():
    source = rigid_matrix(np.eye(4))
    request = HorizontalDisplacement(.1, 90, (.07, .16))
    sites = list(request.candidates(source, .14))
    assert [error for error, _ in sites] == sorted(error for error, _ in sites)
    assert sites[0][1][1][3] == pytest.approx(.1)
    assert max(site[1][1][3] for site in sites) == pytest.approx(.14)
    assert all(abs(site[1][0][3]) < 1e-10 for site in sites)
    assert not list(HorizontalDisplacement(.16).candidates(source, .14))
    with pytest.raises(ValueError):
        HorizontalDisplacement(.1, range_m=(.11, .13))


def test_blocked_bearing_can_offer_a_different_bearing_only_for_review():
    source = rigid_matrix(np.eye(4))
    request = HorizontalDisplacement(.10, 0)
    [(error, directed)] = request.candidates(source, .25)
    assert error == 0
    assert (directed[0][3], directed[1][3]) == pytest.approx((.10, 0))

    review = [
        pose for error, pose in request.candidates(source, .25, review=True) if error == 0
    ]
    assert review[0] == directed
    assert any(pose[0][3] == pytest.approx(-.10) for pose in review)
    assert all(math.hypot(pose[0][3], pose[1][3]) == pytest.approx(.10) for pose in review)


def test_destination_query_checks_all_candidates_against_one_depth_snapshot():
    from types import SimpleNamespace
    from unittest.mock import Mock

    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule,
    )
    from openyam_coordinator_agentic.placement_query import PlacementSupport, PlacementSupportState

    camera = np.eye(4)
    camera[2, 3] = -1
    snapshot = (
        None, SimpleNamespace(to_matrix=lambda: camera),
        SimpleNamespace(width=100, height=100, K=[100, 0, 50, 0, 100, 50, 0, 0, 1]),
    )

    def support(frame, pose, size, margin):
        assert frame is snapshot
        if pose[0][3] < 0:
            return PlacementSupport(PlacementSupportState.CLEAR, "")
        return PlacementSupport(PlacementSupportState.OCCUPIED, "Obstacle measured")

    scene = SimpleNamespace(
        config=SimpleNamespace(
            bench_center_m=(0, 0, -.05), bench_size_m=(.5, .5, .1),
            bench_quaternion_xyzw=(0, 0, 0, 1), support_plane_z_m=0,
        ),
        _live_depth_snapshot=Mock(return_value=snapshot),
        _classify_placement_support=support,
    )
    query = DenseObjectSceneRegistrationModule.displacement_destinations
    result, reason = query(
        scene, rigid_matrix(np.eye(4)), (.04, .04, .04), HorizontalDisplacement(.2), .01,
    )
    assert result
    assert reason is None
    assert all(item.pose[0][3] < 0 and item.clearance_m >= .01 for item in result)
    scene._live_depth_snapshot.assert_called_once_with()

    failed, reason = query(
        scene, rigid_matrix(np.eye(4)), (.04, .04, .04), HorizontalDisplacement(.2, 0), .01,
    )
    assert not failed
    assert reason == "Obstacle measured"

    # A translated, rotated WebXR frame limits the search to one side of the bench.
    shared_from_world = rigid_matrix(((0, -1, 0, .3), (1, 0, 0, -.2), (0, 0, 1, 0), (0, 0, 0, 1)))
    region = PlacementRegion(shared_from_world, ((.29, -.41, -.01), (.31, -.39, .01)))
    constrained = HorizontalDisplacement(.2, region=region)
    result, reason = query(scene, rigid_matrix(np.eye(4)), (.04, .04, .04), constrained, .01)
    assert reason is None
    assert len(result) == 1
    assert result[0].pose[0][3] == pytest.approx(-.2)
    assert result[0].pose[1][3] == pytest.approx(0)
    directed = HorizontalDisplacement(.2, 0, region=region)
    result, reason = query(scene, rigid_matrix(np.eye(4)), (.04, .04, .04), directed, .01)
    assert not result
    assert reason == "Destination is outside the requested placement region"


def test_infeasible_exact_distance_returns_checked_alternative_for_review_only():
    from types import SimpleNamespace
    from unittest.mock import ANY, Mock

    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    source = rigid_matrix(np.eye(4))
    nearest = np.eye(4)
    nearest[0, 3] = .08
    destination = rigid_matrix(nearest)
    allowed = Mock(side_effect=[
        ([], "Destination support is occupied or lacks clear depth evidence"),
        ([PlacementDestination(destination, .02, .04)], None),
    ])
    planner = Mock(return_value={"plan_id": "advisory-only", "duration": 8.0})
    workflow = SimpleNamespace(
        _scene=SimpleNamespace(displacement_destinations=allowed),
        _preview_staged_placement=planner,
        _placement_preview=SimpleNamespace(ar_clear_pickup_preview_cache=Mock()),
    )

    result = TaskBoundPickAndPlaceModule.preview_displacement(
        workflow, "instance", 2, "arm", source, HorizontalDisplacement(.10, 0), (.04, .04, .04),
    )

    assert result["status"] == "rejected"
    assert result["reason"].startswith("Destination support is occupied")
    assert result["closest_feasible"] == {
        "plan_id": "advisory-only", "duration": 8.0, "destination": destination,
    }
    assert allowed.call_args_list[0].kwargs == {}
    assert allowed.call_args_list[1].kwargs == {"review": True}
    planner.assert_called_once_with(
        "instance", 2, "arm", source, destination, (.04, .04, .04), label="", proposals=ANY,
        pickup_cache_id=ANY,
    )
    workflow._placement_preview.ar_clear_pickup_preview_cache.assert_called_once_with(
        planner.call_args.kwargs["pickup_cache_id"],
    )


def test_destination_ranking_resolves_geometry_before_withdrawal_and_travel():
    from types import SimpleNamespace
    from unittest.mock import Mock

    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    source = rigid_matrix(np.eye(4))

    def destination(x, y, error, clearance):
        pose = np.eye(4)
        pose[:2, 3] = [x, y]
        return PlacementDestination(rigid_matrix(pose), error, clearance)

    candidates = [
        destination(-.1, 0, 0, .06),
        destination(.1, 0, 0, .04),
        destination(0, .1, 0, .04),
        destination(0, -.1, 0, .04),
        destination(.06, .08, 0, .03),
        destination(0, -.11, .01, .08),
    ]
    planner = Mock(side_effect=[
        PreviewCandidatesExhausted("Destination unreachable", 4),
        {"plan_id": "fast but narrow", "duration": 4.0, "withdrawal_joint_margin_rad": .1},
        {"plan_id": "wide", "duration": 8.0, "withdrawal_joint_margin_rad": .3},
        {"plan_id": "wide and faster", "duration": 6.0, "withdrawal_joint_margin_rad": .3},
    ])
    workflow = SimpleNamespace(
        _scene=SimpleNamespace(displacement_destinations=Mock(return_value=(candidates, None))),
        _preview_staged_placement=planner,
        _placement_preview=SimpleNamespace(ar_clear_pickup_preview_cache=Mock()),
    )

    result = TaskBoundPickAndPlaceModule.preview_displacement(
        workflow, "instance", 2, "arm", source, HorizontalDisplacement(.10), (.04, .04, .04),
    )

    assert result["status"] == "previewed"
    assert result["plan_id"] == "wide and faster"
    assert result["destination"] == candidates[3].pose
    assert planner.call_count == 4
    cache_id = planner.call_args.kwargs["pickup_cache_id"]
    assert all(call.kwargs["pickup_cache_id"] == cache_id for call in planner.call_args_list)
    workflow._placement_preview.ar_clear_pickup_preview_cache.assert_called_once_with(cache_id)


def test_rejected_displacement_reports_the_deepest_requested_route_blocker():
    from types import SimpleNamespace
    from unittest.mock import Mock

    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    source = rigid_matrix(np.eye(4))
    destinations = [
        PlacementDestination(pose, error, .04)
        for error, pose in list(HorizontalDisplacement(.10).candidates(source, .25))[:2]
    ]
    workflow = SimpleNamespace(
        _scene=SimpleNamespace(displacement_destinations=Mock(side_effect=[
            (destinations, None), ([], None),
        ])),
        _preview_staged_placement=Mock(side_effect=[
            PreviewCandidatesExhausted("Loaded lift blocked at the first bearing", 2),
            PreviewCandidatesExhausted("Release withdrawal is blocked", 5),
        ]),
        _placement_preview=SimpleNamespace(ar_clear_pickup_preview_cache=Mock()),
    )
    result = TaskBoundPickAndPlaceModule.preview_displacement(
        workflow, "instance", 2, "arm", source, HorizontalDisplacement(.10), (.04, .04, .04),
    )
    assert result == {
        "status": "rejected", "reason": "Release withdrawal is blocked", "closest_feasible": None,
    }


@pytest.mark.parametrize("exact_has_support", [True, False])
@pytest.mark.parametrize("completed_legs", [-1, 0, 1])
def test_query_stops_after_shared_pickup_options_exhausted(exact_has_support, completed_legs):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    source = rigid_matrix(np.eye(4))
    destinations = [
        PlacementDestination(pose, error, .04)
        for error, pose in list(HorizontalDisplacement(.10).candidates(source, .25))[:2]
    ]
    blockage = "Destination support is occupied or lacks clear depth evidence"
    checked = Mock(side_effect=[
        (destinations, None) if exact_has_support else ([], blockage),
        (destinations, None),
    ])
    planner = Mock(side_effect=PreviewCandidatesExhausted("No clear grasp found", completed_legs))
    workflow = SimpleNamespace(
        _scene=SimpleNamespace(displacement_destinations=checked),
        _preview_staged_placement=planner,
        _placement_preview=SimpleNamespace(ar_clear_pickup_preview_cache=Mock()),
    )

    result = TaskBoundPickAndPlaceModule.preview_displacement(
        workflow, "instance", 2, "arm", source, HorizontalDisplacement(.10), (.04, .04, .04),
    )

    assert result == {
        "status": "rejected",
        "reason": "No clear grasp found" if exact_has_support else
            f"{blockage}. Pickup also blocked: No clear grasp found",
        "closest_feasible": None,
    }
    planner.assert_called_once()
    assert checked.call_count == (1 if exact_has_support else 2)


def test_query_replays_pickup_proposals_without_eager_fallback_or_reinference():
    from openyam_coordinator_agentic.task_workflow import replayable_proposal_batches

    prepared = []
    evaluated = []

    def options(batch):
        for option in (1, 2):
            evaluated.append((batch, option))
            yield option

    def batches():
        for batch in (1, 2):
            prepared.append(batch)
            yield batch, {}, options(batch)

    proposals = replayable_proposal_batches(batches())
    assert prepared == evaluated == []
    first = proposals()
    assert next(next(first)[2]) == 1
    assert prepared == [1]
    assert evaluated == [(1, 1)]
    assert [(batch, list(items)) for batch, _, items in proposals()] == [(1, [1, 2]), (2, [1, 2])]
    assert [(batch, list(items)) for batch, _, items in proposals()] == [(1, [1, 2]), (2, [1, 2])]
    assert prepared == [1, 2]
    assert evaluated == [(1, 1), (1, 2), (2, 1), (2, 2)]


def test_withdrawal_margin_includes_intermediate_positions():
    from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
    from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
    from openyam_coordinator_agentic.placement_preview import withdrawal_joint_margin

    trajectory = JointTrajectory(
        joint_names=["shoulder", "wrist"],
        points=[
            TrajectoryPoint(time_from_start=0, positions=[0.0, 0.1]),
            TrajectoryPoint(time_from_start=1, positions=[0.3, 0.95]),
            TrajectoryPoint(time_from_start=2, positions=[0.5, 0.2]),
        ],
    )
    assert withdrawal_joint_margin(trajectory, {
        "shoulder": (-2.0, 2.0), "wrist": (-1.0, 1.0),
    }) == pytest.approx(.05)
