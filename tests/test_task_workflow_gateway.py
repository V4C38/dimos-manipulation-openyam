"""Materialized workflow legs dispatch an exact plan before presenting it."""

from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from threading import Event, Lock
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from dimos.ar.manipulation.task import TaskContext
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.placement_query import PlacementSupport, PlacementSupportState
from openyam_coordinator_agentic.task_workflow import WorkflowGateway


def test_settle_uses_precommand_baseline_without_counting_it_as_stillness(monkeypatch):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig
    from openyam_coordinator_agentic import task_workflow

    elapsed = 0.0
    sleeps = []

    def sleep(delay):
        nonlocal elapsed
        sleeps.append(delay)
        elapsed += delay

    monkeypatch.setattr(task_workflow, "time", SimpleNamespace(
        time=lambda: 100 + elapsed, monotonic=lambda: elapsed, sleep=sleep,
    ))
    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        grasp_verification=GraspVerificationConfig(), max_joint_state_age_s=0.5,
    )
    engine._manipulation = SimpleNamespace(
        set_gripper_position=Mock(return_value=SimpleNamespace(succeeded=True)),
    )
    # First read shows the travel. A repeated acquisition may not count
    # toward the three distinct stationary samples.
    engine._hold_feedback = Mock(side_effect=[
        (100.001, 0.6), (100.001, 0.6), (100.099, 0.6), (100.149, 0.6),
    ])

    result = engine._settle_acquired_gripper(0.6, "manipulator", None, (99.99, 1.0))

    assert result.settled and result.moved
    assert sleeps == [0.05, 0.05, 0.05]


@pytest.mark.parametrize(("continue_on_arrival", "expected_elapsed"), [(True, .05), (False, .15)])
def test_precontact_waypoint_can_continue_on_fresh_arrival(
    monkeypatch, continue_on_arrival, expected_elapsed,
):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig
    from openyam_coordinator_agentic import task_workflow

    elapsed = 0.0

    def sleep(delay):
        nonlocal elapsed
        elapsed += delay

    monkeypatch.setattr(task_workflow, "time", SimpleNamespace(
        time=lambda: 100 + elapsed, monotonic=lambda: elapsed, sleep=sleep,
    ))
    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        grasp_verification=GraspVerificationConfig(), max_joint_state_age_s=0.5,
    )
    engine._manipulation = SimpleNamespace(
        set_gripper_position=Mock(return_value=SimpleNamespace(succeeded=True)),
    )
    engine._hold_feedback = Mock(side_effect=[
        (99.999, .8), (100.04, .810), (100.09, .807), (100.14, .805),
    ])

    result = engine._settle_acquired_gripper(
        .8, "manipulator", .015, (99.99, 1.0), continue_on_arrival=continue_on_arrival
    )

    assert result.settled and result.moved
    assert result.elapsed == pytest.approx(expected_elapsed)


@pytest.mark.parametrize("contact_reading, expect_clamp", [(.55, True), (.95, False)])
def test_measured_closure_approaches_contact_once_and_rejects_early_obstruction(
    contact_reading, expect_clamp,
):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig, GripperSettle
    from openyam_coordinator_agentic import task_workflow

    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        grasp_verification=GraspVerificationConfig(), max_joint_state_age_s=0.5,
    )
    engine._task_current = lambda: True
    engine._hold_feedback = Mock(return_value=(time.time(), contact_reading))
    engine._settle_acquired_gripper = Mock(side_effect=[
        GripperSettle(True, contact_reading, True, .5),
        GripperSettle(True, contact_reading, True, .2),
    ])

    result = engine._settle_measured_closure("manipulator", None, (time.time(), 1.), .65)

    assert result.settled is expect_clamp
    assert engine._settle_acquired_gripper.call_count == (2 if expect_clamp else 1)
    assert engine._settle_acquired_gripper.call_args_list[0].args[0] == pytest.approx(.55)


@pytest.mark.parametrize("offset,velocity,sample_span,reused", [
    (.025, .02, .24, True),
    (.045, .02, .24, False),
    (.025, .04, .24, True),
    (.025, .02, .15, False),
])
def test_reset_reuses_fresh_native_endpoint_window(monkeypatch, offset, velocity, sample_span, reused):
    from openyam_coordinator_agentic import task_workflow

    now = time.time()
    samples = [JointState(
        ts=now - .02 - sample_span * (1 - index / 4),
        name=["joint"], position=[offset], velocity=[velocity],
    ) for index in range(5)]
    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(max_joint_state_age_s=.5, home_joint_tolerance_rad=.04)
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(completed_endpoint_samples=lambda _group: samples)
    fallback = Mock(return_value=None)
    monkeypatch.setattr(task_workflow.OpenYamPickAndPlaceModule, "_await_home", fallback)
    target = JointState(name=["joint"], position=[0.0])

    assert engine._await_home(target, "manipulator") is None
    assert fallback.called is not reused


class NativeRuntime:
    def __init__(self):
        self.context = TaskContext(
            "task", 3, "actor", "manipulator", "control", time.monotonic() + 5
        )
        self.effects = []
        self.planning_actions = []
        self.counter = 0
        self.plans = {}
        self.active_operation = None

    def ar_task_read(self, context, action, body):
        assert context.identity == self.context.identity
        if action == "task_context":
            return self.context
        if action == "operation_status":
            return {"execution": "completed", "operation_id": self.active_operation}
        if action == "full_scene_clear_at_feedback":
            return True
        if action == "placement_arm_occluders":
            return 0.0, ()
        if action == "get_state":
            return SimpleNamespace(groups={"manipulator": SimpleNamespace(
                joints=SimpleNamespace(ts=time.time()), gripper_position=0.4,
                end_effector_pose=PoseStamped(frame_id="world"),
            )})
        raise AssertionError(action)

    def ar_task_command(self, context, action, body):
        assert context == self.context
        if action.startswith("plan_"):
            self.planning_actions.append((action, body))
            self.counter += 1
            plan = {
                "plan_id": str(self.counter),
                "trajectory": [{"time": 0, "positions": [0]}, {"time": 1, "positions": [0.2]}],
                "joint_names": ["arm/yam_joint1"],
            }
            self.plans[plan["plan_id"]] = plan
            return plan
        self.effects.append((action, body))
        if action == "confirm_pending_release":
            obstacle = next(data["obstacle"] for name, data in reversed(self.effects)
                            if name == "prepare_payload_release")
            return {"status": "completed", "obstacle": obstacle.name}
        if action == "execute_retained_plan":
            self.active_operation = f"operation-{len(self.effects)}"
            return {"status": "accepted", "operation_id": self.active_operation}
        return {"status": "completed"}

    def ar_task_retire(self, context):
        self.context = replace(self.context, deadline=time.monotonic() - 1)


class Presentation:
    def __init__(self):
        self.presented = []
        self.arrived = []
        self.on_present = lambda: None

    def ar_present_retained_plan(self, task_id, operation_id, plan):
        self.presented.append((task_id, operation_id, plan))
        self.on_present()

    def ar_record_retained_arrival(self, task_id, operation_id):
        self.arrived.append((task_id, operation_id))


def gateway():
    runtime = NativeRuntime()
    presentation = Presentation()
    return WorkflowGateway(runtime, runtime.context, presentation), runtime, presentation


def test_pose_joint_and_cartesian_legs_preview_exact_executed_plan():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded
    assert port.execute().succeeded
    assert port.plan_to_joints(
        {"manipulator": JointState(name=["arm/yam_joint1"], position=[0.3])}
    ).succeeded
    assert port.execute().succeeded
    assert port.move_to_contact(PoseStamped(frame_id="world"), "manipulator").success
    assert len(presentation.presented) == 3
    assert [runtime.plans[body["plan_id"]] for action, body in runtime.effects] == [
        plan for _, _, plan in presentation.presented
    ]
    assert [(task_id, operation_id) for task_id, operation_id, _ in presentation.presented] == (
        presentation.arrived
    )
    assert all(action == "execute_retained_plan" for action, _ in runtime.effects)


def test_stop_before_native_admission_prevents_dispatch_and_presentation():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded
    port.retire()
    assert not port.execute().succeeded
    assert runtime.effects == []
    assert presentation.presented == []


def test_failed_presentation_does_not_invalidate_admitted_motion():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded

    def fail_presentation():
        assert runtime.effects[0][0] == "execute_retained_plan"
        raise OSError("XR presentation unavailable")

    presentation.on_present = fail_presentation
    assert port.execute().succeeded
    assert presentation.arrived == [("task", "operation-1")]


def test_only_the_checked_operation_can_signal_measured_arrival():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded
    read = runtime.ar_task_read
    samples = iter(["previous-operation", "operation-1"])

    def read_with_stale_completion(context, action, body):
        if action == "operation_status":
            assert not presentation.arrived
            return {"execution": "completed", "operation_id": next(samples)}
        return read(context, action, body)

    runtime.ar_task_read = read_with_stale_completion
    assert port.execute().succeeded
    assert presentation.arrived == [("task", "operation-1")]
    assert list(samples) == []


def test_authoritative_heartbeat_refreshes_worker_context_without_new_task_generation():
    port, runtime, _ = gateway()
    runtime.context = replace(runtime.context, deadline=time.monotonic() + 10)
    assert port.current()
    assert port.context == runtime.context
    assert port.context.task_generation == 3


def test_checked_grasp_transit_is_retained_without_planning_it_a_second_time():
    port, runtime, presentation = gateway()
    pose = PoseStamped(frame_id="world")
    result = port.check_grasp_path(pose, pose, "manipulator")
    assert result.success
    assert [action for action, _ in runtime.planning_actions] == ["plan_grasp_transit"]
    assert presentation.presented == []
    assert runtime.effects == []
    assert port.execute_grasp_transit(result.metadata["plan_id"], "manipulator").success
    assert len(presentation.presented) == 1


@pytest.mark.parametrize(("reused", "joined", "start_changes", "retry_changes"), [
    (True, True, False, False),
    (True, True, True, False),
    (True, True, True, True),
    (True, False, True, False),
    (True, False, False, False),
    (False, False, False, False),
])
def test_prechecked_transit_tries_one_fresh_join_then_checked_split_on_start_change(
    reused, joined, start_changes, retry_changes,
):
    from openyam_coordinator_agentic.placement_preview import PlacementPath

    port, runtime, presentation = gateway()
    pose = PoseStamped(frame_id="world")
    path = PlacementPath(pose, pose, pose, None, None, "apple", (.05,) * 3, np.eye(4))
    prepared = {
        "plan_id": "checked", "trajectory": [{"time": 0, "positions": [0]}],
        "_pickup_path_reused": reused, "_pickup_contact_joined": joined,
    }
    planner = SimpleNamespace(ar_prepare_pick_transit=Mock(
        side_effect=[prepared, {**prepared, "plan_id": "refreshed"}],
    ))
    native_command = runtime.ar_task_command

    def command(context, action, body):
        if action == "execute_retained_plan" and (
            (start_changes and body["plan_id"] == "checked")
            or (retry_changes and body["plan_id"] == "refreshed")
        ):
            return {"status": "rejected", "code": "pregrasp_start_changed"}
        return native_command(context, action, body)

    runtime.ar_task_command = command
    result = port.prepare_pick_transit(planner, path)
    planner.ar_prepare_pick_transit.assert_called_once_with(runtime.context, path)
    executed = port.execute_grasp_transit(result.metadata["plan_id"], "manipulator")
    assert executed.success
    split = start_changes and (not joined or retry_changes)
    expected_id = "1" if split else "refreshed" if start_changes else "checked"
    assert planner.ar_prepare_pick_transit.call_count == 1 + int(joined and start_changes)
    assert port.pickup_transit_prechecked is (reused and not split)
    assert port.pickup_contact_pose is (pose if reused and joined and not split else None)
    assert runtime.effects == [("execute_retained_plan", {"plan_id": expected_id})]
    assert [plan["plan_id"] for _, _, plan in presentation.presented] == [expected_id]
    assert len(runtime.planning_actions) == int(split)
    assert all(not key.startswith("_") for _, _, plan in presentation.presented for key in plan)


@pytest.mark.parametrize("blocker", ["uncertain", "retired", "source-replaced"])
def test_joined_replan_dispatch_keeps_task_and_source_fences(blocker):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.placement_preview import PlacementPath

    _, runtime, presentation = gateway()
    before_effect = Mock(return_value=WorkflowOutcome.fail("STALE_OBSERVATION", "Source changed"))
    port = WorkflowGateway(
        runtime, runtime.context, presentation, before_pick_effect=before_effect,
    )
    pose = PoseStamped(frame_id="world")
    path = PlacementPath(pose, pose, pose, None, None, "source", (.05,) * 3, np.eye(4))
    prepared = {"plan_id": "initial", "_pickup_path_reused": True, "_pickup_contact_joined": True}
    planner = SimpleNamespace(ar_prepare_pick_transit=Mock(
        side_effect=[prepared, {**prepared, "plan_id": "fresh"}],
    ))
    original = runtime.ar_task_command

    def command(context, action, body):
        if action == "execute_retained_plan" and body["plan_id"] == "initial":
            if blocker == "uncertain":
                raise TimeoutError("Native acknowledgement lost")
            if blocker == "retired":
                runtime.ar_task_retire(context)
            return {"status": "rejected", "code": "pregrasp_start_changed"}
        return original(context, action, body)

    runtime.ar_task_command = command
    result = port.prepare_pick_transit(planner, path)
    executed = port.execute_grasp_transit(result.metadata["plan_id"], "manipulator")
    assert not executed.success
    assert (executed.error_code == "STALE_OBSERVATION") is (blocker == "source-replaced")
    assert planner.ar_prepare_pick_transit.call_count == 1 + int(blocker == "source-replaced")
    assert before_effect.call_count == int(blocker == "source-replaced")
    assert runtime.effects == presentation.presented == []


@pytest.mark.parametrize(("reject_again", "retired"), [(False, False), (True, False), (False, True)])
def test_checked_joint_return_replans_at_most_once_after_no_effect_rejection(reject_again, retired):
    port, runtime, presentation = gateway()
    native_command = runtime.ar_task_command
    dispatches = []

    def command(context, action, body):
        if action == "execute_retained_plan":
            dispatches.append(body["plan_id"])
            if len(dispatches) == 1 or reject_again:
                if retired:
                    runtime.ar_task_retire(context)
                return {"status": "rejected", "code": "pregrasp_start_changed"}
        return native_command(context, action, body)

    runtime.ar_task_command = command
    target = JointState(name=["joint"], position=[.4])
    assert port.plan_to_joints({"manipulator": target}, speed_scale=.35).succeeded
    assert port.execute().succeeded is (not reject_again and not retired)
    assert dispatches == (["1"] if retired else ["1", "2"])
    joint_request = ("plan_to_joints", {"joints": {"joint": .4}, "speed_scale": .35})
    assert runtime.planning_actions == [joint_request] * len(dispatches)
    assert len(presentation.presented) == int(not reject_again and not retired)


@pytest.mark.parametrize("break_seam", [None, "position", "velocity", "joint_names"])
def test_join_checked_pickup_preserves_original_leg_timing_and_stationary_seam(break_seam):
    from dimos.manipulation.manipulation_spec import PlanResult, PlanStatus
    from dimos.manipulation.planning.spec.models import GeneratedPlan
    from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
    from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
    from openyam_coordinator_agentic.placement_preview import join_checked_pickup

    def checked(points, name):
        return PlanResult(
            PlanStatus.SUCCEEDED, "",
            GeneratedPlan(("arm",), JointTrajectory(points=points, joint_names=[name])),
        )

    transit = checked([
        TrajectoryPoint(0.0, [.0], [.0]), TrajectoryPoint(.6, [.5], [1.0]),
        TrajectoryPoint(1.0, [1.0], [.0]),
    ], "joint")
    insertion = checked([
        TrajectoryPoint(0.0, [1.01 if break_seam == "position" else 1.0],
                        [.01 if break_seam == "velocity" else .0]),
        TrajectoryPoint(.2, [.8], [-.5]), TrajectoryPoint(.5, [.7], [.0]),
    ], "other" if break_seam == "joint_names" else "joint")
    result = join_checked_pickup(transit, insertion)
    if break_seam is not None:
        assert result is None
    else:
        assert result is not None
        assert result.plan.plan_id not in {transit.plan.plan_id, insertion.plan.plan_id}
        assert result.plan.trajectory.duration == 1.5
        assert [
            (p.time_from_start, p.positions[0], p.velocities[0]) for p in result.plan.trajectory.points
        ] == [(.0, .0, .0), (.6, .5, 1.0), (1.0, 1.0, .0), (1.2, .8, -.5), (1.5, .7, .0)]
        assert insertion.plan.trajectory.points[-1].time_from_start == .5


@pytest.mark.parametrize("joined", [False, True])
def test_pickup_route_always_settles_and_revalidates_contact_geometry(joined):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(transit_position_tolerance_m=.025)
    grasp = PoseStamped(frame_id="world")
    pregrasp = PoseStamped(frame_id="world", position=[0, 0, .04])
    engine._manipulation = SimpleNamespace(
        execute_grasp_transit=Mock(return_value=WorkflowOutcome.ok("Arm reached target")),
        pickup_contact_pose=grasp if joined else None,
        move_to_contact=Mock(return_value=WorkflowOutcome.ok("Arm reached contact")),
    )
    engine._await_pose = Mock(return_value=None)
    engine._log_reached_pose = Mock()
    geometry_failure = WorkflowOutcome.fail("CONTACT_NOT_SUPPORTED", "No balanced contact")
    engine._validate_attained_contact = Mock(return_value=(grasp, geometry_failure))

    assert engine._move_checked_pregrasp(pregrasp, "arm", "pickup") is None
    assert engine._approach_supported_contact(
        pregrasp, grasp, "arm", None, None, raw_score=.8,
    ) == (grasp, geometry_failure)
    assert engine._manipulation.move_to_contact.call_count == int(not joined)
    assert [call.args[0] for call in engine._await_pose.call_args_list] == (
        [grasp] if joined else [pregrasp, grasp]
    )
    assert engine._await_pose.call_args.kwargs["position_tolerance_m"] == float("inf")
    engine._validate_attained_contact.assert_called_once_with(
        grasp, "arm", None, None, .8, historical_fallback=False, stage="preclose", round_shell=None,
    )


def test_successful_pickup_arms_idle_return_with_the_lifted_payload():
    from openyam_coordinator_agentic.manipulation_intent import (
        AcceptedIntent,
        HeldObject,
        rigid_matrix,
    )
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    source = rigid_matrix(np.eye(4))
    bounds = (.05, .06, .1)
    intent = AcceptedIntent(
        "task", 3, "actor", "manipulator", "control", "apple", 1, 0,
        "map", "odom", source, source, bounds, attempt_id="pickup-1",
    )
    lifting = HeldObject("apple", 1, source, bounds, 1, state="lifting", jaw_position=.4)
    runtime = NativeRuntime()
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine._task_runtime = runtime
    engine._task_presentation = SimpleNamespace(ar_record_held_object=Mock())
    engine._return_home = Mock()

    def picked(accepted):
        assert accepted is intent
        engine._held_context = lifting
        return WorkflowOutcome.ok("Pick complete")

    engine._pick_accepted_source = picked
    result, held = engine.run_accepted_intent(intent, runtime.context, None)

    assert result.success
    assert held == replace(lifting, state="held")
    engine._task_presentation.ar_record_held_object.assert_called_once_with("task", held)
    engine._return_home.assert_not_called()
    assert [action for action, _ in runtime.effects] == ["retire_observed_source", "arm_idle_return"]
    assert runtime.effects[-1] == ("arm_idle_return", {"phase": "holding"})
    assert result.metadata["rest_phase"] == "holding"


def test_failed_pickup_does_not_retire_source_proxy():
    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent, rigid_matrix
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    source = rigid_matrix(np.eye(4))
    intent = AcceptedIntent(
        "task", 3, "actor", "manipulator", "control", "object", 1, 0,
        "map", "odom", source, source, (.05, .06, .1), attempt_id="pickup-1",
    )
    runtime = NativeRuntime()
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine._task_runtime = runtime
    engine._task_presentation = SimpleNamespace()
    engine._pick_accepted_source = Mock(return_value=WorkflowOutcome.fail("HOLD_LOST", "Grip lost"))
    engine._task_failure = Mock(return_value=(WorkflowOutcome.fail("HOLD_LOST", "Grip lost"), None))
    engine._holding_object = False

    result, _ = engine.run_accepted_intent(intent, runtime.context, None)

    assert not result.success
    assert all(action != "retire_observed_source" for action, _ in runtime.effects)


def test_pickup_retry_moves_away_from_recorded_camera_after_lifting():
    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.camera_position_m = (-.2856359, -.2095992, .5150465)
    engine.config.lift_distance_m = .1
    source = np.eye(4)
    source[:3, 3] = [.07844, -.30950, .02099]
    intent = SimpleNamespace(task_id="task", group_id="arm", frozen_box_pose=source)
    engine._accepted_intent = intent
    contact = PoseStamped(frame_id="world", position=[.02735, -.30363, .057])
    reached = PoseStamped(frame_id="world", position=[.02735, -.30363, .0956])
    lifted = PoseStamped(frame_id="world", position=[.02735, -.30363, .1369])
    engine._last_grasp_leg = (contact, contact, "arm")
    engine._fresh_group_pose = Mock(side_effect=[reached, lifted, lifted])
    engine._servo = Mock(return_value=None)
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._task_current = lambda: True

    assert engine._clear_view_for_pickup_retry(from_lift=True) is None

    assert engine._servo.call_count == 2
    start, target, group = engine._servo.call_args.args
    assert start is lifted and group == "arm"
    shift = target.position.to_numpy() - lifted.position.to_numpy()
    assert shift[2] == 0
    assert shift[:2] @ (lifted.position.to_numpy()[:2] - np.array(engine.config.camera_position_m[:2])) >= 0
    assert np.linalg.norm(shift) == pytest.approx(.08)


def test_pickup_retry_shortens_only_a_rejected_clearance_plan():
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.camera_position_m = (-.28, -.21, .51)
    source = np.eye(4)
    source[:3, 3] = [.08, -.31, .02]
    intent = SimpleNamespace(task_id="task", group_id="arm", frozen_box_pose=source)
    reached = PoseStamped(frame_id="world", position=[.03, -.30, .14])
    engine._fresh_group_pose = Mock(return_value=reached)
    engine._servo = Mock(side_effect=[WorkflowOutcome.fail("PLANNING_FAILED", "no route"), None])
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._task_current = lambda: True

    assert engine._reposition_at_pickup_clearance(intent, distance_m=.08) is None
    distances = [
        np.linalg.norm(call.args[1].position.to_numpy() - reached.position.to_numpy())
        for call in engine._servo.call_args_list
    ]
    assert distances == pytest.approx([.08, .05])


def test_camera_clearance_moves_outward_from_sightline_on_either_side():
    from openyam_coordinator_agentic.task_workflow import _camera_clearance_direction

    camera = np.array([0., 0., 1.])
    source = np.array([1., 0., 0.])
    for position in (np.array([.6, .1, .5]), np.array([.4, -.1, .5])):
        line = np.array([.5, 0.])
        direction = _camera_clearance_direction(position, camera, source)
        assert direction @ (position[:2] - line) > 0
        assert direction @ position[:2] >= -1e-12
        assert np.linalg.norm(direction) == pytest.approx(1)


def test_camera_clearance_has_deterministic_coincident_fallback():
    from openyam_coordinator_agentic.task_workflow import _camera_clearance_direction

    camera = np.array([0., 0., 1.])
    source = np.array([1., 0., 0.])
    np.testing.assert_allclose(_camera_clearance_direction(np.array([.5, 0., .5]), camera, source), [1., 0.])


def test_retired_place_cannot_use_the_overlapping_reset_invocations_gateway():
    from openyam_coordinator_agentic.manipulation_intent import (
        AcceptedIntent,
        HeldObject,
        rigid_matrix,
    )
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    identity = rigid_matrix(np.eye(4))
    bounds = (.05, .06, .1)
    intent = AcceptedIntent(
        "task", 3, "actor", "manipulator", "control", "apple", 1, 0,
        "map", "odom", identity, identity, bounds,
    )
    place_context = TaskContext("task", 3, "actor", "manipulator", "control", time.monotonic() + 10)
    reset_context = replace(place_context, task_id="reset", task_generation=0, actor_session="idle")
    held = HeldObject("apple", 1, identity, bounds, 1)
    current = place_context
    place_started, reset_started, release_reset = Event(), Event(), Event()
    effects = []

    def read(context, action, _body):
        assert action == "task_context"
        if context != current:
            raise ValueError("Task retired")
        return current

    def command(context, action, _body):
        assert context == current
        effects.append((context.task_id, action))
        return {"status": "completed"}

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine._task_runtime = SimpleNamespace(ar_task_read=read, ar_task_command=command)
    engine._task_presentation = SimpleNamespace()

    preview_filter = engine._grasp_quality = object()
    execute_filter = engine._execution_grasp_quality = object()

    def place(_intent, _held):
        assert engine._grasp_quality is execute_filter
        engine._last_grasp_quality["place"] = True
        place_started.set()
        assert reset_started.wait(2)
        assert engine._operation.task_id == place_context.task_id
        assert engine._held_context is None
        assert engine._last_grasp_quality == {"place": True}
        assert not engine._task_current()
        with pytest.raises(RuntimeError, match="retired"):
            engine._manipulation.command("set_gripper_position", value=0.0)
        return WorkflowOutcome.fail("CANCELLED", "Place retired"), None

    def recover(_group, _goal):
        assert engine._operation.task_id == reset_context.task_id
        assert engine._held_context is held
        assert engine._last_grasp_quality == {}
        reset_started.set()
        assert release_reset.wait(2)
        engine._manipulation.command("set_gripper_position", value=1.0)
        return WorkflowOutcome.ok("Reset prepared"), None

    engine._run_operation = place
    engine._recover_for_reset = recover
    with ThreadPoolExecutor(2) as workers:
        place_result = workers.submit(engine.run_accepted_intent, intent, place_context, None)
        assert place_started.wait(2)
        assert engine._grasp_quality is preview_filter
        current = reset_context
        reset_result = workers.submit(engine.prepare_supported_reset, reset_context, held, None, None)
        try:
            assert place_result.result(timeout=3)[0].error_code == "CANCELLED"
        finally:
            release_reset.set()
        assert reset_result.result(timeout=3)[0].success

    assert effects == [("reset", "set_gripper_position")]


@pytest.mark.parametrize(
    ("reset_accepted", "height_error", "correction"),
    [(True, 0.0, False), (False, 0.0, False), (False, 0.015, False), (True, 0.011, True)],
)
@pytest.mark.parametrize(("use_ready", "ready_opening"), [(False, 1), (True, 1), (True, None)])
@pytest.mark.parametrize("placement_visible", [True, False])
def test_full_pose_placement_uses_frozen_object_transform_then_moves_to_preset(
    reset_accepted, height_error, correction, use_ready, ready_opening, placement_visible,
):
    import numpy as np
    from scipy.spatial.transform import Rotation

    from openyam_coordinator_agentic.manipulation_intent import (
        AcceptedIntent,
        HeldObject,
        rigid_matrix,
    )
    from openyam_coordinator_agentic.task_workflow import (
        TaskBoundPickAndPlaceModule,
        matrix_pose,
        pose_matrix,
    )

    target = np.eye(4)
    target[:3, :3] = Rotation.from_euler("xyz", [0.3, -0.2, 1.1]).as_matrix()
    target[:3, 3] = [0.4, -0.2, 0.3]
    tcp_object = np.eye(4)
    tcp_object[:3, 3] = [0.02, 0.01, -0.08]
    intent = AcceptedIntent(
        "task",
        3,
        "actor",
        "manipulator",
        "control",
        "cup",
        1,
        2,
        "map",
        "odom",
        rigid_matrix(target),
        rigid_matrix(np.eye(4)),
        (0.05, 0.06, 0.1),
        attachment_revision=1,
    )
    held = HeldObject("cup", 1, rigid_matrix(tcp_object), (0.05, 0.06, 0.1), 1,
                      jaw_position=0.4)
    runtime = NativeRuntime()
    home = JointState(name=["arm/yam_joint1"], position=[0])
    ready = JointState(name=["arm/yam_joint1"], position=[0.1])
    read = runtime.ar_task_read

    def read_with_home(context, action, body):
        if action == "payload_identity":
            return [held.object_id, held.attachment_revision]
        if action == "gripper_measurement":
            return time.time(), 0.4
        if action == "full_scene_clear_at_feedback":
            return len(reached) > 2 + correction
        reply = read(context, action, body)
        if action == "get_state":
            reply.groups["manipulator"].joint_presets = (
                {"home": home, "ready": ready} if use_ready else {"home": home}
            )
        return reply

    runtime.ar_task_read = read_with_home
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        planning_frame="world", pregrasp_offset=0.1, max_joint_state_age_s=0.5,
        max_hold_aperture_change=0.1, grasp_verification=SimpleNamespace(held_low=0.1, held_high=0.8),
        contact_position_tolerance_m=0.025, contact_orientation_tolerance_deg=8.0,
        transit_position_tolerance_m=0.025,
    )
    engine._task_runtime = runtime
    records = []
    presentation = Presentation()
    native_command = runtime.ar_task_command

    def command(context, action, body):
        if action == "execute_retained_plan" and not reset_accepted:
            return {"status": "rejected", "message": "Native reset rejected"}
        return native_command(context, action, body)

    runtime.ar_task_command = command

    def present_reset(task_id, operation_id, plan):
        assert len(reached) == 3 + correction
        assert [action for action, _ in runtime.effects] == ["prepare_payload_release", "confirm_pending_release", "execute_retained_plan"]
        assert records == [("task", None)]
        presentation.ar_present_retained_plan(task_id, operation_id, plan)

    engine._task_presentation = SimpleNamespace(
        ar_record_held_object=lambda task_id, value: records.append((task_id, value)),
        ar_present_retained_plan=present_reset,
        ar_record_retained_arrival=presentation.ar_record_retained_arrival,
    )
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=lambda: None)
    engine._scene = SimpleNamespace(
        record_released_object=lambda *_: None, placement_area_error=Mock(return_value=None),
        placement_support=Mock(return_value=PlacementSupport(PlacementSupportState.CLEAR, "")),
        verify_resting_placement=Mock(return_value=(
            {"object_id": intent.object_id, "observation_revision": 42}
            if placement_visible else None
        )),
    )
    def checked_exit(context, obstacle, target, _release, *, prepare, **_options):
        assert prepare
        engine._task_runtime.ar_task_command(context, "prepare_payload_release", {"obstacle": obstacle})
        return target

    engine._placement_preview = SimpleNamespace(ar_check_release_exit=checked_exit)
    engine._payload_observation_pose = lambda place: engine._offset_pose(place, .1)
    engine._place_observed_payload = lambda place, observation, group, **_kwargs: (
        place, engine._servo(engine._fresh_group_pose(group), place, group)
    )
    engine._attach_payload = lambda group: None
    reached = []
    engine._move = lambda pose, group: reached.append(pose) or None
    def servo(start, end, group, **options):
        if len(reached) == 2 + correction:
            assert options["position_tolerance_m"] == 0.025
            assert "retreat_obstacle" in options
        else:
            assert "position_tolerance_m" not in options
            if correction and len(reached) == 2:
                assert np.allclose(pose_matrix(start), pose_matrix(measured_tcp))
                correction_target = target.copy()
                correction_target[0, 3] -= .009
                correction_target[2, 3] -= .008
                assert np.allclose(pose_matrix(end) @ tcp_object, correction_target)
        reached.append(end)

    engine._servo = servo
    measured_object = target.copy()
    measured_object[0, 3] += 0.009
    measured_object[2, 3] += height_error
    measured_tcp = matrix_pose(measured_object @ np.linalg.inv(tcp_object), "world")
    corrected_object = target.copy()
    corrected_object[0, 3] += 0.002
    corrected_tcp = matrix_pose(corrected_object @ np.linalg.inv(tcp_object), "world")
    engine._fresh_group_pose = (
        Mock(side_effect=[measured_tcp, measured_tcp, corrected_tcp])
        if correction else lambda _: measured_tcp
    )
    engine._open_for_reset = lambda group: None
    engine._await_home = Mock(return_value=None)
    engine._reset_jaw_evidence = Mock(return_value=ready_opening)
    result, remaining = engine.run_accepted_intent(intent, runtime.context, held)
    if height_error and not correction:
        assert not result.success
        assert not any(action == "confirm_pending_release" for action, _ in runtime.effects)
        assert remaining is not None
        return
    expected_success = reset_accepted and (not use_ready or ready_opening == 1)
    assert result.success is expected_success
    assert remaining is None
    # preplace, target, retract: complete target orientation is retained.
    assert np.allclose(pose_matrix(reached[1]) @ tcp_object, target)
    assert records == [("task", None)]
    assert result.metadata["object_release_verified"] is True
    assert result.metadata["placement_verified"] is placement_visible
    assert result.metadata["resting_observation"] == (
        {"object_id": intent.object_id, "observation_revision": 42}
        if placement_visible else None
    )
    placed = "Object placed" if placement_visible else "Object released"
    assert result.metadata["arm_recovery_verified"] is expected_success
    assert runtime.effects[1][0] == "confirm_pending_release"
    assert np.allclose(
        pose_matrix(runtime.effects[0][1]["obstacle"].pose),
        corrected_object if correction else measured_object,
    )
    target_joint = 0.1 if use_ready else 0
    assert runtime.planning_actions == [
        ("plan_to_joints", {"joints": {"arm/yam_joint1": target_joint}}),
    ]
    assert len(presentation.presented) == int(reset_accepted)
    assert result.metadata["placement_released"]
    if expected_success:
        if use_ready:
            assert result.message == f"{placed}. Arm ready."
            assert result.metadata["rest_phase"] == "ready"
            engine._await_home.assert_called_once_with(ready, "manipulator", pose_name="Ready")
            engine._reset_jaw_evidence.assert_called_once_with("manipulator")
            assert [action for action, _ in runtime.effects] == [
                "prepare_payload_release", "confirm_pending_release", "execute_retained_plan", "arm_idle_return",
            ]
            assert runtime.effects[-1][1] == {"phase": "ready"}
        else:
            assert result.message == f"{placed}. Arm reset."
            engine._await_home.assert_called_once_with(home, "manipulator")
            assert [action for action, _ in runtime.effects] == [
                "prepare_payload_release", "confirm_pending_release", "execute_retained_plan",
            ]
    elif not reset_accepted:
        assert result.message == (
            f"{placed}. Ready incomplete." if use_ready else f"{placed}. Reset incomplete."
        )
        assert [action for action, _ in runtime.effects] == ["prepare_payload_release", "confirm_pending_release"]
    else:
        assert result.message == f"{placed}. Ready incomplete."
        assert result.metadata["ready_reason"] == "Open gripper was not confirmed at Ready"
        assert [action for action, _ in runtime.effects] == [
            "prepare_payload_release", "confirm_pending_release", "execute_retained_plan",
        ]


def test_release_admission_change_surfaces_native_reason_without_repeating_stale_open():
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    port, runtime, _ = gateway()
    reason = "Arm moved since release was checked"
    runtime.ar_task_command = Mock(return_value={
        "status": "rejected", "code": "release_start_changed", "message": reason,
    })
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(grasp_verification=SimpleNamespace(open_position=1.0))
    engine._task_current = port.current
    engine._manipulation = port
    engine._command_and_settle = lambda position, group, **_: port.set_gripper_position(position, group)

    outcome = engine._release_at_placement("manipulator")

    assert outcome.error_code == "RELEASE_EXIT_BLOCKED"
    assert outcome.message == reason
    assert outcome.metadata["release_attempts"] == 1
    assert not port.effect_uncertain
    runtime.ar_task_command.assert_called_once_with(
        runtime.context, "set_gripper_position", {"value": 1.0},
    )


def test_release_holds_payload_if_attained_footprint_leaves_checked_support():
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine._scene = SimpleNamespace(placement_area_error=Mock())
    engine._check_supported_release = Mock()
    planned = np.eye(4)
    intent = SimpleNamespace(group_id="arm", native_destination=planned, box_size=(.04, .08, .05))
    measured = planned.copy()
    measured[:2, :2] = [[0, -1], [1, 0]]
    measured[0, 3] = .01

    outcome = engine._finish_placement(intent, PoseStamped(frame_id="world"), measured)

    assert outcome.error_code == "INVALID_PLACEMENT"
    assert outcome.message == "Release moved outside the checked support"
    engine._scene.placement_area_error.assert_not_called()
    engine._check_supported_release.assert_not_called()


def test_held_placement_does_not_restore_payload_cleared_by_reset():
    from openyam_coordinator_agentic import task_workflow

    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine._check_placement_support = Mock(return_value=None)
    engine._manipulation = SimpleNamespace(read=Mock(return_value=None))
    engine._position_payload_for_release = Mock()
    held = SimpleNamespace(object_id="apple", state="held", attachment_revision=2)
    intent = SimpleNamespace(attempt_id=None, object_id="apple", attachment_revision=2)

    outcome, attachment = engine._run_operation(intent, held)

    assert outcome.error_code == "STALE_ATTACHMENT"
    assert attachment is None
    engine._manipulation.read.assert_called_once_with("payload_identity")
    engine._position_payload_for_release.assert_not_called()


def test_held_placement_uses_the_planning_depth_result_through_release():
    from openyam_coordinator_agentic import task_workflow

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.pregrasp_offset = .06
    engine.config.planning_frame = "world"
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False, context=object(),
        read=Mock(return_value=("cup", 2)), get_state=Mock(return_value=SimpleNamespace(groups={})),
    )
    native_destination = np.eye(4)
    native_destination[:3, 3] = [.07, -.25, .02]
    intent = SimpleNamespace(
        task_id="place", group_id="arm", object_id="cup", label="cup", attempt_id=None,
        attachment_revision=2, native_destination=native_destination, box_size=(.06,) * 3,
    )
    held = SimpleNamespace(
        object_id="cup", state="held", attachment_revision=2,
        placement_tcp=lambda intent: intent.native_destination,
    )
    engine._held_context = held
    engine._operation = task_workflow.OpenYamOperation(
        "place", 1, intent, task_workflow.OperationStage.OBSERVE,
    )
    engine._scene = SimpleNamespace(
        placement_support=Mock(side_effect=[
            PlacementSupport(PlacementSupportState.CLEAR, "", 10.),
            PlacementSupport(PlacementSupportState.OCCUPIED, "Payload obscures floor", 20.),
        ]),
        placement_area_error=Mock(side_effect=AssertionError("Late destination RGB-D request")),
        record_released_object=Mock(), verify_resting_placement=Mock(return_value={
            "object_id": intent.object_id, "observation_revision": 42,
        }),
    )
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=Mock())
    engine._task_presentation = SimpleNamespace(ar_record_held_object=Mock())
    engine._move = Mock(return_value=None)
    engine._place_observed_payload = Mock(side_effect=lambda target, *_: (target, None))
    release = PoseStamped(ts=20., frame_id="world", position=[.07, -.25, .02])
    engine._measure_release_pose = Mock(return_value=(release, native_destination, None))
    engine._placement_preview = SimpleNamespace(ar_check_release_exit=Mock(return_value=release))
    engine._release_supported = Mock(return_value=None)
    engine._return_home_after_release = Mock(return_value=None)

    outcome, attachment = engine._run_operation(intent, held)

    assert outcome.success and attachment is None
    engine._scene.placement_support.assert_not_called()
    engine._move.assert_called_once()
    engine._place_observed_payload.assert_called_once()
    engine._placement_preview.ar_check_release_exit.assert_called_once()
    assert engine._placement_preview.ar_check_release_exit.call_args.kwargs == {
        "home_only": False, "prepare": True,
    }
    engine._release_supported.assert_called_once()
    engine._scene.placement_area_error.assert_not_called()
    engine._scene.verify_resting_placement.assert_called_once()


@pytest.mark.parametrize("redetection_misses", [0, 1, 2])
def test_pickup_perception_uses_its_own_two_retry_budget(redetection_misses):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(max_pick_attempts=3)
    engine._held_context = None
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._scene = SimpleNamespace(confirm_pickup_source=Mock(return_value=True))
    intent = SimpleNamespace(task_id="task", object_id="apple", group_id="arm", observation_revision=1)
    miss = WorkflowOutcome.fail("PERCEPTION_FAILED", "Live depth unavailable")
    engine._pick_once = Mock(return_value=miss)
    engine._refresh_pickup_intent = Mock(side_effect=[*[None] * redetection_misses, intent, intent])
    engine._clear_view_for_pickup_retry = Mock(side_effect=AssertionError("No motion to clear"))

    result = engine._pick_accepted_source(intent)

    assert result is miss and result.metadata["grasp_attempts"] == 0
    assert engine._refresh_pickup_intent.call_count == 2
    assert engine._pick_once.call_count == 3 - redetection_misses
    engine._clear_view_for_pickup_retry.assert_not_called()


@pytest.mark.parametrize("error_code", ["PERCEPTION_FAILED", "STALE_OBSERVATION"])
def test_pickup_reacquires_when_source_revision_changed(error_code):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(max_pick_attempts=3)
    engine._held_context = None
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._scene = SimpleNamespace(confirm_pickup_source=Mock(return_value=False))
    intent = SimpleNamespace(task_id="task", object_id="object", group_id="arm", observation_revision=3)
    newer = SimpleNamespace(task_id="task", object_id="object", group_id="arm", observation_revision=4)
    engine._pick_once = Mock(side_effect=[WorkflowOutcome.fail(error_code, "Source changed"),
                                         WorkflowOutcome.ok("Picked")])
    engine._refresh_pickup_intent = Mock(return_value=newer)
    result = engine._pick_accepted_source(intent)
    assert result.success
    engine._refresh_pickup_intent.assert_called_once()
    assert engine._pick_once.call_count == 2


@pytest.mark.parametrize("mode", ["cleared", "retreat_failed", "reset_preempted"])
def test_changed_pickup_at_contact_retreats_before_retry(mode):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.pick_and_place_module import OpenYamPickAndPlaceModule

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.transit_position_tolerance_m = .025
    contact = PoseStamped(frame_id="world", position=[.2, 0, .03])
    pregrasp = PoseStamped(frame_id="world", position=[.2, 0, .08])
    engine._last_grasp_leg = (pregrasp, contact, "arm")
    engine._task_current = lambda: mode != "reset_preempted"
    blocked = WorkflowOutcome.fail("PLANNING_FAILED", "Retreat blocked")
    engine._servo = Mock(return_value=blocked if mode == "retreat_failed" else None)
    failure = WorkflowOutcome.fail("STALE_OBSERVATION", "Source changed")

    result = OpenYamPickAndPlaceModule._retreat_changed_pickup(engine, failure, contact, pregrasp, "arm")

    if mode == "reset_preempted":
        engine._servo.assert_not_called()
        assert result is failure
    elif mode == "retreat_failed":
        assert result is blocked
        assert engine._last_grasp_leg == (pregrasp, contact, "arm")
    else:
        assert result is failure
        assert engine._last_grasp_leg is None
        engine._servo.assert_called_once_with(
            contact, pregrasp, "arm", position_tolerance_m=engine.config.transit_position_tolerance_m,
        )


def test_failed_placement_returns_held_object_for_webxr_reset():
    from openyam_coordinator_agentic.manipulation_intent import (
        AcceptedIntent,
        HeldObject,
        rigid_matrix,
    )
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    identity = rigid_matrix(np.eye(4))
    relocated = np.eye(4)
    relocated[:3, 3] = [.03, -.34, .02]
    source = rigid_matrix(relocated)
    bounds = (.05, .06, .06)
    intent = AcceptedIntent(
        "task", 3, "actor", "manipulator", "control", "apple", 1, 2,
        "map", "odom", identity, identity, bounds,
    )
    refreshed = replace(intent, observation_revision=2, frozen_box_pose=source)
    held = HeldObject("apple", 2, identity, bounds, 1, jaw_position=.4, label="apple")
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        planning_frame="world", pregrasp_offset=.06,
        max_joint_state_age_s=.5, contact_position_tolerance_m=.025,
        grasp_verification=SimpleNamespace(held_low=.1, held_high=.8),
    )
    engine._hold_feedback = lambda _: (time.time(), .4)
    engine._task_runtime = NativeRuntime()
    engine._task_presentation = SimpleNamespace(ar_record_held_object=Mock())
    support = PlacementSupport(PlacementSupportState.CLEAR, "")
    engine._scene = SimpleNamespace(
        placement_area_error=Mock(return_value=None),
        placement_support=Mock(return_value=support),
        record_released_object=Mock(),
    )
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=Mock())
    engine._return_home = Mock()
    engine._return_home_after_release = Mock(return_value=None)
    engine._release_at_placement = Mock(return_value=None)

    def pick(accepted):
        assert accepted is intent
        engine._accepted_intent = refreshed
        engine._held_context = held
        engine._holding_object = True
        return WorkflowOutcome.ok("Picked")

    engine._pick_accepted_source = pick
    failure = WorkflowOutcome.fail("EXECUTION_FAILED", "Arm moved outside the placement tolerance")
    engine._position_payload_for_release = Mock(return_value=(None, None, None, failure))

    outcome, remaining = engine.run_accepted_intent(intent, engine._task_runtime.context, None)

    assert remaining == held
    assert outcome is failure
    engine._position_payload_for_release.assert_called_once_with(intent)
    engine._release_at_placement.assert_not_called()
    engine._return_home_after_release.assert_not_called()
    engine._return_home.assert_not_called()
    assert [action for action, _ in engine._task_runtime.effects] == ["retire_observed_source"]


def test_release_correction_proceeds_with_uncertain_attachment():
    from openyam_coordinator_agentic.grasp_quality import pose_matrix
    from openyam_coordinator_agentic.manipulation_intent import HeldObject, rigid_matrix
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.06, .06, .06), 1,
                      state="uncertain", jaw_position=.4)
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        contact_position_tolerance_m=.025, contact_orientation_tolerance_deg=8.0,
    )
    target = PoseStamped(frame_id="world", position=[.1, -.3, .06])
    error = PoseStamped(frame_id="world", position=[.112, -.3, .06])
    engine._fresh_group_pose = Mock(side_effect=[error, target])
    engine._hold_feedback = Mock(side_effect=AssertionError("Correction needs fresh pose only"))
    engine._servo = Mock(return_value=None)

    reached, released, failure = engine._measure_release_pose(target, "arm", held)

    assert failure is None and reached is target
    np.testing.assert_allclose(released, pose_matrix(target))
    engine._servo.assert_called_once()


@pytest.mark.parametrize(("offset", "outcome"), [
    ((.000, -.0057, .0036), "accepted"),
    ((.0015, -.0075, .0035), "accepted"),
    ((.0200, .000, .0035), "corrected"),
    ((.0007, -.0075, .0144), "corrected"),
    ((.0042, -.0129, .0196), "corrected"),
    ((.0042, -.0129, -.0196), "rejected"),
    ((.0042, -.0129, .0260), "rejected"),
])
def test_release_correction_replays_settled_tcp_errors(offset, outcome):
    from openyam_coordinator_agentic.manipulation_intent import HeldObject, rigid_matrix
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.06, .06, .06), 1, jaw_position=.4)
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        contact_position_tolerance_m=.025, contact_orientation_tolerance_deg=8.0,
    )
    target = PoseStamped(frame_id="world", position=[.1, -.3, .06])
    initial = PoseStamped(
        frame_id="world", position=(np.array([.1, -.3, .06]) + offset).tolist(),
    )
    engine._fresh_group_pose = Mock(side_effect=[initial, target])
    engine._servo = Mock(return_value=None)

    reached, released, failure = engine._measure_release_pose(target, "arm", held)

    if outcome == "corrected":
        assert failure is None and reached is target
        np.testing.assert_allclose(released[:3, 3], [.1, -.3, .06])
        engine._servo.assert_called_once()
        start, goal, group = engine._servo.call_args.args
        assert start is initial and group == "arm"
        xy = np.array(offset[:2])
        expected = np.array([.1, -.3]) - xy * min(1, .010 / np.linalg.norm(xy))
        np.testing.assert_allclose(goal.position.to_list(), [*expected, .052 if offset[2] > .01 else .06])
        assert goal.orientation == target.orientation
    elif outcome == "accepted":
        assert failure is None and reached is initial
        np.testing.assert_allclose(released[:3, 3], np.array([.1, -.3, .06]) + offset)
        engine._servo.assert_not_called()
    else:
        assert reached is released is None and failure.error_code == "EXECUTION_FAILED"
        engine._servo.assert_not_called()


@pytest.mark.parametrize("plan_rejected", [False, True])
@pytest.mark.parametrize("label", ["apple", "cup", "bottle"])
def test_carried_correction_uses_measured_geometry_independent_of_label(plan_rejected, label):
    from openyam_coordinator_agentic.manipulation_intent import HeldObject, rigid_matrix
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    held = HeldObject("same-instance", 1, rigid_matrix(np.eye(4)), (.07, .07, .07), 1,
                      label=label, jaw_position=.4)
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    target = PoseStamped(frame_id="world", position=[.04, -.30, .04])
    observation_pose = PoseStamped(ts=30., frame_id="world", position=[.04, -.30, .06])
    engine.config = SimpleNamespace(
        contact_position_tolerance_m=.025, contact_orientation_tolerance_deg=8.0,
    )
    engine._held_context = held
    engine._task_current = lambda: True
    scene = b"scene-with-held-geometry"
    engine._manipulation = SimpleNamespace(read=Mock(return_value=scene))
    engine._operation = SimpleNamespace(task_id="task")
    engine._task_presentation = SimpleNamespace(ar_record_held_object=Mock())
    engine._fresh_group_pose = Mock(return_value=observation_pose)
    engine._scene = SimpleNamespace(observe_carried_object=Mock(return_value=(.04, -.336, .059)))
    engine._attach_payload = Mock()
    engine._servo = Mock(side_effect=[
        WorkflowOutcome.fail("PLANNING_FAILED", "Blocked") if plan_rejected else None,
        None,
    ])

    corrected, failure = engine._place_observed_payload(target, observation_pose, "arm")

    assert failure is None
    np.testing.assert_allclose(
        np.asarray(engine._held_context.tcp_from_object)[:3, 3], [0, -.036, 0],
    )
    engine._attach_payload.assert_called_once_with(
        "arm", held=engine._held_context, expected_scene=scene,
    )
    assert engine._held_context.attachment_revision == held.attachment_revision
    assert engine._held_context.label == label
    engine._task_presentation.ar_record_held_object.assert_called_once_with("task", engine._held_context)
    assert engine._scene.observe_carried_object.call_args.kwargs == {"after_ts": 30.}
    start, checked, group = engine._servo.call_args_list[0].args
    assert start is observation_pose and group == "arm"
    np.testing.assert_allclose(checked.position.to_list(), [.04, -.28, .04])
    assert corrected is (target if plan_rejected else checked)
    if plan_rejected:
        assert engine._servo.call_args.args == (observation_pose, target, "arm")


@pytest.mark.parametrize("transfer", ["direct", "planning_fallback", "execution_retry"])
def test_loaded_apple_can_move_directly_to_observation_pose(transfer):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.pregrasp_offset = .06
    engine.config.planning_frame = "world"
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._held_context = SimpleNamespace(label="apple", placement_tcp=lambda _: np.eye(4))
    expected_moves = [.02]
    outcome = [None]
    if transfer == "planning_fallback":
        outcome.insert(0, WorkflowOutcome.fail("PLANNING_FAILED", "Blocked direct transfer"))
        expected_moves.append(.06)
    elif transfer == "execution_retry":
        outcome.insert(0, WorkflowOutcome.fail("EXECUTION_FAILED", "Missed direct transfer"))
        expected_moves.append(.02)
    engine._move = Mock(side_effect=outcome)
    engine._servo = Mock(return_value=None)
    engine._place_observed_payload = Mock(side_effect=lambda target, *_args, **_kwargs: (target, None))
    release = PoseStamped(frame_id="world")
    engine._fresh_group_pose = Mock(return_value=release)
    engine._measure_release_pose = Mock(return_value=(release, np.eye(4), None))

    _, reached, _, failure = engine._position_payload_for_release(
        SimpleNamespace(task_id="task", group_id="arm"),
    )

    assert reached is release and failure is None
    assert [entry.args[0].position.z for entry in engine._move.call_args_list] == expected_moves
    assert engine._servo.call_count == (transfer == "planning_fallback")
    if transfer == "planning_fallback":
        start, destination, group = engine._servo.call_args.args
        assert (start.position.z, destination.position.z, group) == (.06, .02, "arm")
    engine._place_observed_payload.assert_called_once()
    assert engine._place_observed_payload.call_args.args[1].position.z == .02
    engine._measure_release_pose.assert_called_once()


@pytest.mark.parametrize(("clear", "blocked"), [(True, False), (False, False), (False, True)])
def test_home_after_release_requires_full_clearance_or_scoped_retreat(clear, blocked):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine._manipulation = SimpleNamespace(read=Mock(return_value=clear))
    pose = PoseStamped(frame_id="world")
    retreat = PoseStamped(frame_id="world", position=[0, 0, .06])
    failure = WorkflowOutcome.fail("PLANNING_FAILED", "Retreat blocked") if blocked else None
    engine._retreat_after_release = Mock(return_value=failure)
    engine._return_home = Mock(return_value=None)

    assert engine._return_home_after_release(pose, retreat, "arm", "placed:apple") is failure
    engine._manipulation.read.assert_called_once_with("full_scene_clear_at_feedback")
    if clear:
        engine._retreat_after_release.assert_not_called()
    else:
        engine._retreat_after_release.assert_called_once_with(pose, retreat, "arm", "placed:apple")
    if blocked:
        engine._return_home.assert_not_called()
    else:
        engine._return_home.assert_called_once_with("arm", settle_for_scan=True)


@pytest.mark.parametrize(("clearance", "direct", "expected_legs", "failure_code"), [
    ([True], False, 1, None),
    ([False, True], False, 2, None),
    ([False, False], False, 2, "RESET_FAILED"),
    ([True], True, 1, None),
    ([False, False], True, 2, "RESET_FAILED"),
])
def test_release_retreat_rechecks_full_scene_from_attained_pose(
    clearance, direct, expected_legs, failure_code,
):
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(transit_position_tolerance_m=.025)
    engine._accepted_intent = SimpleNamespace(label="apple" if direct else "cup")
    engine._manipulation = SimpleNamespace(
        read=Mock(side_effect=clearance),
    )
    engine._servo = Mock(return_value=None)
    released = PoseStamped(frame_id="world", position=[.104, -.42, .055])
    target = PoseStamped(frame_id="world", position=[.104, -.42, .112])
    attained = PoseStamped(frame_id="world", position=[.104, -.42, .104])
    engine._fresh_group_pose = Mock(return_value=attained)

    result = engine._retreat_after_release(released, target, "arm", "placed:apple")

    assert (None if result is None else result.error_code) == failure_code
    assert engine._servo.call_count == engine._manipulation.read.call_count == expected_legs
    engine._servo.assert_any_call(
        released, target, "arm", position_tolerance_m=.025, retreat_obstacle="placed:apple",
    )
    if expected_legs > 1:
        start, goal, group = engine._servo.call_args.args
        assert start is attained and group == "arm"
        assert goal.z == pytest.approx(.137)
        assert engine._servo.call_args.kwargs["retreat_extension"] is True


def test_pending_closure_is_recorded_before_rpc_and_survives_lost_reply():
    import numpy as np
    import pytest

    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent, rigid_matrix
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    identity = rigid_matrix(np.eye(4))
    intent = AcceptedIntent(
        "task",
        3,
        "actor",
        "manipulator",
        "control",
        "cup",
        1,
        2,
        "map",
        "odom",
        identity,
        identity,
        (0.05, 0.06, 0.1),
    )
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(grasp_verification=SimpleNamespace(closed_position=0))
    engine._accepted_intent = intent
    engine._held_context = None
    events = []
    engine._task_presentation = SimpleNamespace(
        ar_record_held_object=lambda task_id, held: events.append(("context", held.state)),
    )
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=lambda: None)
    engine._scene = SimpleNamespace(set_object_state=lambda *_: None)
    def lost_reply(*args, **kwargs):
        events.append(("effect", "close"))
        raise TimeoutError("closure may have reached coordinator")

    engine._grasp_quality = SimpleNamespace(contact_opening_fraction=lambda _report: None)
    engine._last_grasp_quality = {}
    engine._hold_feedback = lambda _: None
    engine._manipulation = SimpleNamespace(
        get_state=lambda: SimpleNamespace(
            groups={"manipulator": SimpleNamespace(end_effector_pose=PoseStamped(frame_id="world"))}
        ),
        set_gripper_position=lost_reply,
    )
    with pytest.raises(TimeoutError):
        engine._command_and_settle(0, "manipulator")
    assert events[:2] == [("context", "uncertain"), ("effect", "close")]
    assert engine._held_context.object_id == "cup"
    assert engine._held_context.state == "uncertain"


def test_short_standoff_rechecks_only_candidates_blocked_during_sweep():
    from dataclasses import dataclass

    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    @dataclass
    class Batch:
        header: str
        candidates: list[str]

    raw = Batch("world", ["checked", "tilted", "blocked"])
    checked = []
    def filter_batch(batch, _cloud, _scene, *, approach_distance, historical_fallback, **_kwargs):
        assert not historical_fallback
        checked.append((batch.candidates, approach_distance))
        if approach_distance == 0.06:
            return Batch("world", ["checked"]), {
                "retained": [{"raw_score": 0.9}], "sweep_blocked": [2],
                "rejected": {"approach_tilt": 1, "scene_insertion_collision": 1},
            }
        return Batch("world", ["blocked"]), {
            "retained": [{"raw_score": 0.8}], "sweep_blocked": [], "rejected": {},
        }

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        pregrasp_offset=0.06, pregrasp_fallback_offset_m=0.04, support_plane_z_m=0
    )
    engine._grasp_generator = SimpleNamespace(propose_grasps=lambda _: raw)
    engine._grasp_quality = SimpleNamespace(filter=filter_batch)
    candidates, report = engine._prepare_candidates(object(), object())
    assert checked == [(raw.candidates, 0.06), (["blocked"], 0.04)]
    assert candidates.candidates == ["checked", "blocked"]
    assert [item["checked_standoff"] for item in report["retained"]] == [0.06, 0.04]


def test_historical_geometry_reuses_raw_proposals_after_both_strict_distances_fail():
    from dimos.msgs.geometry_msgs.Pose import Pose
    from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
    from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
    from dimos.msgs.std_msgs.Header import Header
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    top, side = GraspCandidate(Pose(), score=0.9), GraspCandidate(Pose(), score=0.85)
    raw = GraspCandidateArray(Header(time.time(), "world"), [top, side])
    calls = []
    generations = []

    def filter_batch(batch, _cloud, _scene, *, approach_distance, historical_fallback, **kwargs):
        calls.append((batch.candidates, approach_distance, historical_fallback))
        assert kwargs["failed_grasps"] == ["previous"]
        retained = [side] if historical_fallback and approach_distance == 0.04 else []
        nominal = approach_distance == 0.06
        blocked = [int(historical_fallback)] if nominal else []
        return GraspCandidateArray(batch.header, retained), {
            "retained": [{"raw_score": item.score} for item in retained],
            "sweep_blocked": blocked,
            "rejected": {"scene_insertion_collision": 1} if not retained else {},
        }

    def propose(cloud):
        generations.append(cloud)
        return raw

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        pregrasp_offset=0.06, pregrasp_fallback_offset_m=0.04, support_plane_z_m=0
    )
    engine._grasp_generator = SimpleNamespace(propose_grasps=propose)
    engine._grasp_quality = SimpleNamespace(filter=filter_batch)
    cloud = object()
    candidates, report = engine._prepare_candidates(cloud, object(), failed_grasps=["previous"])
    assert generations == [cloud]
    assert calls == [
        ([top, side], 0.06, False),
        ([top], 0.04, False),
        ([top, side], 0.06, True),
        ([side], 0.04, True),
    ]
    assert candidates.candidates == [side]
    assert report["historical_fallback"] == {
        "rejected": {"scene_insertion_collision": 1},
        "retained_count": 1,
        "shorter_standoff_rejected": {},
    }
    assert report["retained"] == [
        {"raw_score": 0.85, "checked_standoff": 0.04, "historical_fallback": True},
    ]

    variant_checks = []

    def filter_half_turn(batch, _cloud, _scene, *, approach_distance, historical_fallback, **_):
        assert approach_distance == 0.04
        assert historical_fallback
        variant_checks.append(batch)
        if len(variant_checks) <= 2:
            return batch, {"rejected": {}}
        return type(batch)(batch.header, []), {"rejected": {"collision": 1}}

    engine._grasp_quality = SimpleNamespace(filter=filter_half_turn)
    options = list(engine._planning_options(candidates, cloud, object(), report))
    assert [(distance, variant) for _, _, _, distance, variant in options] == [
        (0.04, "generated"), (0.04, "half_turn"), (0.04, "tool_x_12"),
    ]

    # Another observed grasp receives a checked attempt before variants consume the budget.
    diverse = type(candidates)(candidates.header, [side, top])
    diverse_report = {"retained": report["retained"] * 2}
    options = engine._planning_options(diverse, cloud, object(), diverse_report)
    assert [(rank, variant) for rank, _, _, _, variant in (next(options), next(options))] == [
        (0, "generated"), (1, "generated"),
    ]


def preview_reproposal_fixture(first_error, *, chosen=None):
    from dimos.msgs.geometry_msgs.Pose import Pose
    from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
    from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
    from dimos.msgs.std_msgs.Header import Header
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        max_grasp_attempts=20, planning_frame="world", lift_distance_m=0.10,
        pregrasp_offset=.06, support_plane_z_m=0, hold_verification_s=1.0,
    )
    engine._preview_grasps = OrderedDict()
    engine._preview_geometry = OrderedDict()
    engine._preview_grasps_lock = Lock()
    cloud = SimpleNamespace(frame_id="world", ts=time.time(), points_f32=lambda: np.ones((1, 3)))
    scene = object()
    engine._observed_geometry = lambda object_id, revision: (cloud, scene)
    engine._scene = SimpleNamespace(
        confirm_pickup_source=lambda object_id, revision: True,
        placement_area_error=Mock(return_value=None),
    )
    proposals, attempted = [], []

    def prepare(pointcloud, scene_cloud, **kwargs):
        assert (pointcloud, scene_cloud) == (cloud, scene)
        proposals.append(pointcloud)
        positions = ([.30, .32] if chosen is not None else [.30]) if len(proposals) == 1 else [.301, .32]
        candidates = [GraspCandidate(Pose(position=[x, 0, 0]), score=0.9) for x in positions]
        return GraspCandidateArray(Header(time.time(), "world"), candidates), {
            "retained": [{"raw_score": candidate.score} for candidate in candidates],
        }

    def options(candidates, _cloud, _scene, _quality, **kwargs):
        for index, candidate in enumerate(candidates.candidates):
            grasp = PoseStamped(frame_id="world", position=candidate.pose.position)
            yield index, candidate, grasp, 0.06, "generated"

    def plan(_group, paths, *, fast_pregrasp=False):
        attempted.append([path.grasp.x for path in paths])
        if len(attempted) == 1 and first_error is not None:
            raise first_error
        result = {"plan_id": "plan-from-second-batch"}
        if chosen is not None:
            if len(attempted) <= chosen:
                from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted

                raise PreviewCandidatesExhausted("IK failed: NO_SOLUTION", 0)
            result["_candidate_index"] = 0
        return result

    engine._prepare_candidates = prepare
    engine._planning_options = options
    engine._placement_preview = SimpleNamespace(ar_preview_placement=plan)
    return engine, proposals, attempted


def test_preview_tries_a_small_batch_and_keeps_the_full_draw_after_rejection():
    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted

    engine, _proposals, attempted = preview_reproposal_fixture(
        PreviewCandidatesExhausted("IK failed: NO_SOLUTION", 0),
    )
    engine.config.initial_grasp_samples = 200
    prepare = Mock(wraps=engine._prepare_candidates)
    engine._prepare_candidates = prepare
    result = engine.preview_staged_placement("apple", 1, "arm", np.eye(4), None, (.06, .06, .06))

    assert result["plan_id"] == "plan-from-second-batch"
    assert [call.kwargs.get("sample_limit") for call in prepare.call_args_list] == [200, None]
    assert attempted == [[.30], [.32]]


def test_preview_tries_other_candidates_before_full_seed_search():
    from openyam_coordinator_agentic.placement_preview import PreviewPregraspDeferred

    engine, _, _ = preview_reproposal_fixture(None, chosen=1)
    calls = []

    def plan(_group, paths, *, fast_pregrasp=False):
        calls.append((paths[0].grasp.x, fast_pregrasp))
        if fast_pregrasp:
            raise PreviewPregraspDeferred("IK failed: NO_SOLUTION")
        return {"plan_id": "full-budget", "_candidate_index": 0}

    engine._placement_preview.ar_preview_placement = plan
    result = engine.preview_staged_placement("apple", 1, "arm", np.eye(4), None, (.06, .06, .06))

    assert result == {"plan_id": "full-budget"}
    assert calls == [(.30, True), (.32, True), (.30, False)]


def test_preview_reuses_paired_geometry_and_does_not_apply_shell_bite_to_learned_grasp(monkeypatch):
    from openyam_coordinator_agentic import task_workflow

    engine, _, attempted = preview_reproposal_fixture(None, chosen=0)
    frozen = engine._observed_geometry("apple", 1)
    engine._observed_geometry = Mock(return_value=frozen)
    engine._scene.get_live_pickup_snapshot = Mock(side_effect=AssertionError("Preview reran live scan"))
    engine._checked_geometry = lambda cloud, scene: (cloud, scene)
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    monkeypatch.setattr(task_workflow, "fit_round_shell", lambda *_: shell)

    def batches(cloud, scene, **_):
        assert scene is frozen[1]
        candidates, quality = engine._prepare_candidates(*frozen)
        yield candidates, quality, engine._planning_options(candidates, cloud, scene, quality)

    engine._proposal_batches = batches
    engine._grasp_quality = SimpleNamespace(shell_bite=Mock(side_effect=AssertionError("learned grasp")))
    engine.prepare_pickup_preview_geometry("apple", 1)
    result = engine.preview_staged_placement(
        "apple", 1, "arm", np.eye(4), None, (.06, .06, .06), label="apple",
    )
    assert result["plan_id"] == "plan-from-second-batch"
    assert attempted == [[.30]]
    engine._grasp_quality.shell_bite.assert_not_called()
    engine._scene.get_live_pickup_snapshot.assert_not_called()
    engine._observed_geometry.assert_called_once_with("apple", 1)


def test_mixed_axes_shell_search_waits_until_initial_learned_candidates_are_exhausted():
    engine, _, _ = preview_reproposal_fixture(None)
    cloud, scene = engine._observed_geometry("instance", 1)
    initial = engine._prepare_candidates(cloud, scene)
    engine._fitted_shell_batch = Mock(return_value=(*initial, iter(())))
    engine._prepare_candidates = Mock(return_value=initial)
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    batches = engine._proposal_batches(cloud, scene, round_shell=shell, may_repropose=lambda: True)

    next(batches)
    engine._fitted_shell_batch.assert_called_once_with(cloud, scene, shell, None)
    engine._prepare_candidates.assert_not_called()
    next(batches)
    engine._prepare_candidates.assert_called_once_with(cloud, scene, failed_grasps=None)
    assert engine._fitted_shell_batch.call_count == 1
    next(batches)
    engine._fitted_shell_batch.assert_called_with(cloud, scene, shell, None, mixed_axes_only=True)
    assert engine._prepare_candidates.call_count == 1


def test_preview_geometry_requests_share_one_pending_snapshot_and_recheck_revision():
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    engine, _, _ = preview_reproposal_fixture(None)
    load = engine._observed_geometry
    entered, release = Event(), Event()

    def snapshot(*key):
        entered.set()
        assert release.wait(2)
        return load(*key)

    engine._observed_geometry = Mock(side_effect=snapshot)
    with ThreadPoolExecutor(max_workers=2) as pool:
        warm = pool.submit(engine._pickup_preview_geometry, "apple", 1)
        assert entered.wait(2)
        explicit = pool.submit(engine._pickup_preview_geometry, "apple", 1)
        release.set()
        assert warm.result(timeout=2) is explicit.result(timeout=2)
    engine._observed_geometry.assert_called_once_with("apple", 1)
    engine._scene.confirm_pickup_source = lambda *_: False
    with pytest.raises(ValueError, match="observation changed"):
        engine._pickup_preview_geometry("apple", 1)


def test_preview_reproposes_once_after_checked_exhaustion_and_skips_duplicate_tcp():
    from dimos.protocol.rpc.rpc_utils import RemoteError
    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted

    exhausted = RemoteError(
        PreviewCandidatesExhausted.__name__, PreviewCandidatesExhausted.__module__,
        ("IK failed: joint limits", 0), "planner trace",
    )
    engine, proposals, attempted = preview_reproposal_fixture(exhausted)
    result = engine.preview_staged_placement("apple", 1, "arm", np.eye(4), None, (.06, .06, .06))
    assert result == {"plan_id": "plan-from-second-batch"}
    assert len(proposals) == 2
    assert attempted == [[0.30], [0.32]]


@pytest.mark.parametrize("collision_on_first_batch", [False, True])
def test_preview_reports_the_deepest_failure_across_remote_proposal_batches(collision_on_first_batch):
    from dimos.protocol.encode.cbor import decode, encode
    from dimos.protocol.rpc.rpc_utils import deserialize_exception, serialize_exception
    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted

    placement_collision = "Cartesian planning failed: COLLISION: obstacle at destination"
    failures = [
        PreviewCandidatesExhausted(placement_collision, 4),
        PreviewCandidatesExhausted("IK failed: NO_SOLUTION", 0),
    ]
    if not collision_on_first_batch:
        failures.reverse()
    failures.insert(1 if collision_on_first_batch else 2, PreviewCandidatesExhausted(placement_collision, 4))
    remote_failures = iter(
        deserialize_exception(decode(encode(serialize_exception(error)))) for error in failures
    )
    engine, proposals, attempted = preview_reproposal_fixture(None)

    def plan(_group, paths, *, fast_pregrasp=False):
        attempted.append([path.grasp.x for path in paths])
        raise next(remote_failures)

    engine._placement_preview.ar_preview_placement = plan
    destination = np.eye(4)
    destination[1, 3] = .05
    with pytest.raises(ValueError) as exhausted:
        engine.preview_staged_placement("apple", 1, "arm", np.eye(4), destination, (.06, .06, .06))
    assert str(exhausted.value) == placement_collision
    assert len(proposals) == 2
    assert attempted == ([[.30], [.30], [.32]] if collision_on_first_batch else [[.30], [.32], [.32]])


def test_preview_does_not_repropose_after_scene_change():
    engine, proposals, attempted = preview_reproposal_fixture(ValueError("Planning scene changed"))
    with pytest.raises(ValueError, match="Planning scene changed"):
        engine.preview_staged_placement("apple", 1, "arm", np.eye(4), None, (.06, .06, .06))
    assert len(proposals) == 1
    assert attempted == [[0.30]]


@pytest.mark.parametrize("fast", [False, True])
def test_preview_reports_a_colliding_initial_pose_without_retrying_candidates(monkeypatch, fast):
    import pickle

    from openyam_coordinator_agentic import placement_preview

    calls = []

    def plan(action, *_args, **_kwargs):
        calls.append(action)
        return SimpleNamespace(
            succeeded=False, plan=None, message="Start configuration is in collision, cannot plan!"
        )

    adapter = SimpleNamespace(
        feedback=JointState(ts=time.time(), name=["joint"], position=[0]),
        scene_snapshot=lambda: pickle.dumps(([], None)),
        config=SimpleNamespace(model=object()),
        _get_worker=lambda **_: SimpleNamespace(call=plan),
        list_planning_groups=lambda: [SimpleNamespace(id="arm", tip_frame="tip")],
    )
    monkeypatch.setattr(placement_preview, "split_finger_sweeps", lambda model: (model, ()))
    pose = PoseStamped(frame_id="world")
    path = placement_preview.PlacementPath(
        pose, pose, pose, None, None, "apple", (.06, .06, .06), np.eye(4)
    )
    with pytest.raises(ValueError, match="Arm starts in collision"):
        placement_preview.preview_placement_path(adapter, "arm", [path], fast_pregrasp=fast)
    assert calls == ["plan_to_poses_fast" if fast else "plan_to_poses"]


@pytest.mark.parametrize("status", ["NO_SOLUTION", "JOINT_LIMITS", "COLLISION"])
def test_preview_defers_seed_misses_in_the_short_tier(monkeypatch, status):
    import pickle

    from openyam_coordinator_agentic import placement_preview

    reason = f"IK failed: {status}"
    planner = Mock(return_value=SimpleNamespace(succeeded=False, plan=None, message=reason))
    adapter = SimpleNamespace(
        feedback=JointState(ts=time.time(), name=["joint"], position=[0]),
        scene_snapshot=lambda: pickle.dumps(([], None)),
        config=SimpleNamespace(model=object()),
        _get_worker=lambda **_: SimpleNamespace(call=planner),
        list_planning_groups=lambda: [SimpleNamespace(id="arm", tip_frame="tip")],
    )
    monkeypatch.setattr(placement_preview, "split_finger_sweeps", lambda model: (model, ()))
    pose = PoseStamped(frame_id="world")
    path = placement_preview.PlacementPath(
        pose, pose, pose, None, None, "apple", (.06, .06, .06), np.eye(4)
    )

    with pytest.raises(placement_preview.PreviewPregraspDeferred, match=reason):
        placement_preview.preview_placement_path(adapter, "arm", [path], fast_pregrasp=True)
    assert planner.call_args.args[0] == "plan_to_poses_fast"
    with pytest.raises(placement_preview.PreviewCandidatesExhausted, match=reason):
        placement_preview.preview_placement_path(adapter, "arm", [path])
    assert planner.call_args.args[0] == "plan_to_poses"


def test_fast_preview_pose_restores_the_configured_ik_budget_after_an_error():
    from openyam_coordinator_agentic import checked_motion

    def fail_during_short_plan(_targets):
        assert checked_motion._ik_attempt_cap.get() == 2
        raise ValueError("test solver error")

    planner = SimpleNamespace(plan_to_poses=fail_during_short_plan)
    assert checked_motion._ik_attempt_cap.get() is None
    with pytest.raises(ValueError, match="test solver error"):
        checked_motion.CheckedPlanningModule.plan_to_poses_fast(planner, {})
    assert checked_motion._ik_attempt_cap.get() is None


def test_attained_preview_checks_payload_lift_from_measured_joints(monkeypatch):
    import pickle

    from openyam_coordinator_agentic import placement_preview

    reason = "Cartesian planning failed: COLLISION: loaded lift blocked"
    planner = Mock(return_value=SimpleNamespace(succeeded=False, plan=None, message=reason))
    adapter = SimpleNamespace(
        feedback=JointState(ts=time.time(), name=["joint"], position=[.12]),
        scene_snapshot=lambda: pickle.dumps(([], None)),
        config=SimpleNamespace(model=object()),
        _get_worker=lambda **_: SimpleNamespace(call=planner),
        list_planning_groups=lambda: [SimpleNamespace(id="arm", tip_frame="tip")],
    )
    monkeypatch.setattr(placement_preview, "split_finger_sweeps", lambda model: (model, ()))
    carried_model = object()
    monkeypatch.setattr(placement_preview.PayloadBox, "model_config", lambda *_: carried_model)
    contact = PoseStamped(frame_id="world")
    lift = PoseStamped(frame_id="world", position=[0, 0, .05])
    path = placement_preview.PlacementPath(
        None, contact, lift, None, None, "apple", (.06, .06, .06), np.eye(4),
        starts_at_contact=True,
    )
    with pytest.raises(placement_preview.PreviewCandidatesExhausted, match=reason) as exhausted:
        placement_preview.preview_placement_path(adapter, "arm", [path])
    assert exhausted.value.args[1] == 2
    planner.assert_called_once()
    action, joints, target, group = planner.call_args.args
    assert (action, target, group) == ("plan_absolute_cartesian", lift, "arm")
    assert joints.position == [.12]
    assert planner.call_args.kwargs["planning_model"] is carried_model
    assert pickle.loads(planner.call_args.kwargs["scene"])[1].object_id == "apple"


@pytest.mark.parametrize(("drift", "prechecked", "timed_out"), [
    (.001, True, False), (.001, False, False), (.008, True, False), (.008, True, True),
])
def test_contact_continuation_reuses_nominal_plan_or_checks_measured_pose(
    drift, prechecked, timed_out,
):
    engine, _, _ = preview_reproposal_fixture(None)
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(pickup_transit_prechecked=prechecked)
    engine._accepted_intent = SimpleNamespace(
        object_id="apple", box_size=(.08, .08, .06), frozen_box_pose=np.eye(4),
        native_destination=np.eye(4), attempt_id=None, task_id="task", observation_revision=1,
    )
    check = Mock(side_effect=TimeoutError if timed_out else None)
    engine._placement_preview = SimpleNamespace(ar_check_pick_from_contact=check)
    nominal = PoseStamped(frame_id="world")
    measured = PoseStamped(frame_id="world", position=[drift, 0, 0])
    result = engine._check_attained_pick_path(nominal, measured, "arm")
    if drift < .003 and prechecked:
        check.assert_not_called()
    else:
        assert check.call_count == (2 if timed_out else 1)
        group, path = check.call_args.args
        assert group == "arm"
        assert path.starts_at_contact and path.pregrasp is None
        assert path.tcp_from_object[0, 3] == pytest.approx(-drift)
        assert path.lift.x == path.place.x == path.grasp.x == drift
    if timed_out:
        assert result.error_code == "PLANNING_FAILED"
        assert result.metadata["completed_pick_legs"] == 2
    else:
        assert result is None


@pytest.mark.parametrize(
    ("nominal_rejection", "attained_rejection", "expected_nominal", "expected_attained", "selected"),
    [
        (None, None, [.045], [.045], .045),
        (2, None, [.045, .070], [.070], .070),
        (None, 2, [.045], [.045, .070], .070),
        (1, None, [.045], [], .10),
    ],
)
def test_pickup_route_uses_same_checked_lift_for_contact_and_execution(
    nominal_rejection, attained_rejection, expected_nominal, expected_attained, selected,
):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted

    engine, _, _ = preview_reproposal_fixture(None)
    engine._accepted_intent = SimpleNamespace(
        object_id="apple", box_size=(.08, .08, .06), frozen_box_pose=np.eye(4),
        native_destination=np.eye(4), attempt_id=None, task_id="task", observation_revision=1,
    )
    nominal = Mock(side_effect=[
        PreviewCandidatesExhausted("Route infeasible", nominal_rejection)
        if nominal_rejection is not None else WorkflowOutcome.ok("short"),
        WorkflowOutcome.ok("full"),
    ])
    attained = Mock(side_effect=[
        PreviewCandidatesExhausted("Attained route infeasible", attained_rejection)
        if attained_rejection is not None else None,
        None,
    ])
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(prepare_pick_transit=nominal)
    engine._placement_preview = SimpleNamespace(ar_check_pick_from_contact=attained)
    grasp = PoseStamped(frame_id="world")
    pregrasp = PoseStamped(frame_id="world", position=[0, 0, .04])
    reached = PoseStamped(frame_id="world", position=[.01, 0, 0])

    route = engine._check_pick_candidate(pregrasp, grasp, "arm")
    if route.success:
        assert engine._check_attained_pick_path(grasp, reached, "arm") is None
    else:
        assert route.metadata["completed_pick_legs"] == nominal_rejection
    assert [call.args[1].lift.position.z for call in nominal.call_args_list] == expected_nominal
    assert [call.args[1].lift.position.z for call in attained.call_args_list] == expected_attained
    assert engine._pickup_lift_distance_m() == selected


def test_attained_path_timeout_is_set_on_the_wired_preview_rpc_transport():
    engine, _, _ = preview_reproposal_fixture(None)
    rpc = SimpleNamespace(rpc_timeouts={"other_call": 10.0})
    proxy = SimpleNamespace(remote_name="runs/example/manipulation", rpc=rpc)
    engine.set_module_ref("_placement_preview", proxy)
    assert engine._placement_preview is proxy
    assert rpc.rpc_timeouts == {
        "other_call": 10.0,
        "runs/example/manipulation/ar_check_pick_from_contact": 3.0,
    }


def test_preview_reports_placement_collision_ahead_of_later_pickup_ik_failure(monkeypatch):
    import pickle

    from openyam_coordinator_agentic import placement_preview

    point = SimpleNamespace(time_from_start=.1, positions=[.1])
    trajectory = SimpleNamespace(joint_names=["joint"], points=[point], duration=.1)
    success = SimpleNamespace(succeeded=True, plan=SimpleNamespace(trajectory=trajectory))
    placement_collision = "Cartesian planning failed: COLLISION: obstacle at destination"
    failures = (
        SimpleNamespace(succeeded=False, plan=None, message=placement_collision),
        SimpleNamespace(succeeded=False, plan=None, message="IK failed: NO_SOLUTION"),
    )
    results = iter([success] * 4 + list(failures))
    planner = SimpleNamespace(call=Mock(side_effect=lambda *_args, **_kwargs: next(results)))
    adapter = SimpleNamespace(
        feedback=JointState(ts=time.time(), name=["joint"], position=[0]),
        scene_snapshot=lambda: pickle.dumps(([], None)),
        config=SimpleNamespace(model=object()),
        _get_worker=lambda **_: planner,
        list_planning_groups=lambda: [SimpleNamespace(id="arm", tip_frame="tip")],
    )
    monkeypatch.setattr(placement_preview, "split_finger_sweeps", lambda model: (model, ()))
    carried_model = object()
    monkeypatch.setattr(placement_preview.PayloadBox, "model_config", lambda *_: carried_model)
    pose = PoseStamped(frame_id="world")
    path = placement_preview.PlacementPath(
        pose, pose, pose, pose, pose, "apple", (.06, .06, .06), np.eye(4)
    )
    with pytest.raises(placement_preview.PreviewCandidatesExhausted) as exhausted:
        placement_preview.preview_placement_path(adapter, "arm", [path, path])
    assert str(exhausted.value) == placement_collision
    assert list(results) == []
    base_model = adapter.config.model
    assert [call.kwargs["planning_model"] for call in planner.call.call_args_list] == [
        base_model, base_model, carried_model, carried_model, carried_model, base_model,
    ]


@pytest.mark.parametrize("pickup", [False, True])
def test_pickup_reuses_the_exact_preview_candidate_only_after_live_geometry_check(pickup):
    engine, proposals, attempted = preview_reproposal_fixture(None, chosen=1)
    source = np.eye(4)
    destination = np.eye(4)
    destination[1, 3] = .05
    size = (.06, .06, .06)
    result = engine.preview_staged_placement(
        "apple", 1, "arm", source, None if pickup else destination, size,
    )
    assert result == {"plan_id": "plan-from-second-batch"}
    assert attempted == [[.30], [.32]]
    intent = SimpleNamespace(
        object_id="apple", observation_revision=1, group_id="arm", frozen_box_pose=source,
        target_revision=0 if pickup else 7, native_destination=destination, box_size=size,
    )
    engine._accepted_intent = intent
    live_cloud = SimpleNamespace(ts=time.time(), frame_id="world")
    live_scene = object()
    checks = []

    def recheck(batch, cloud, scene, *, approach_distance, **_):
        assert cloud is live_cloud and scene is live_scene
        assert approach_distance == .06
        checks.append(batch.candidates[0].pose.x)
        return batch, {"rejected": {}, "retained": [{"raw_score": .9}]}

    engine._grasp_quality = SimpleNamespace(filter=recheck)
    preferred = engine._preferred_grasp_batch("apple", "arm", live_cloud, live_scene, [])
    assert preferred is not None
    _, quality, options = preferred
    _, _, grasp, standoff, variant = next(options)
    assert (grasp.x, grasp.ts, standoff, variant) == (.32, live_cloud.ts, .06, "preview")
    assert quality["retained"][0]["historical_fallback"] is False
    assert checks == [.32]
    assert len(proposals) == 1

    intent.observation_revision = 2
    assert engine._preferred_grasp_batch("apple", "arm", live_cloud, live_scene, []) is None
    intent.observation_revision = 1
    intent.target_revision = 7 if pickup else 0
    assert engine._preferred_grasp_batch("apple", "arm", live_cloud, live_scene, []) is None
    intent.target_revision = 0 if pickup else 7
    if not pickup:
        intent.native_destination = np.eye(4)
        assert engine._preferred_grasp_batch("apple", "arm", live_cloud, live_scene, []) is None
        intent.native_destination = destination
    assert checks == [.32]

    def blocked(batch, *_args, **_options):
        return type(batch)(batch.header, []), {"rejected": {"scene_insertion_collision": 1}}

    engine._grasp_quality.filter = blocked
    assert engine._preferred_grasp_batch("apple", "arm", live_cloud, live_scene, []) is None


@pytest.mark.parametrize("mode", ["checked", "sweep_blocked", "scene_blocked", "older_clear", "retry"])
def test_verified_shell_seed_rechecks_translated_grasp_against_fresh_geometry(mode):
    engine, _, _ = preview_reproposal_fixture(None)
    engine._accepted_intent = SimpleNamespace(
        object_id="new-apple", observation_revision=7, group_id="arm", frozen_box_pose=np.eye(4),
        target_revision=0, box_size=(.06, .06, .06),
    )
    engine._minimum_observation_ts = 100.0 if mode == "retry" else 0.0
    engine._verified_shell_grasps = {}
    old_center = np.array([-.05, -.30, .02])
    new_center = np.array([-.06, -.305, .021])
    prior = PoseStamped(frame_id="world", position=[-.052, -.29, .057])
    radii = np.array([.032, .034, .030])
    visible = np.array([.05, .02])
    engine._remember_verified_shell_grasp("arm", (old_center, radii, 0.0, visible), prior, .04)
    engine._remember_verified_shell_grasp(
        "arm", (np.array([.07, -.30, .02]), radii, 0.0, visible),
        PoseStamped(frame_id="world", position=[.08, -.30, .05]), .06,
    )
    cloud = SimpleNamespace(ts=103.0, frame_id="world")
    scene = object()
    shell = (new_center, radii, 0.0, visible)

    def filter_seed(proposals, filtered_cloud, filtered_scene, **checks):
        assert (filtered_cloud, filtered_scene) == (cloud, scene)
        distance = checks["approach_distance"]
        assert checks == {
            "support_z": 0, "approach_distance": distance,
            "failed_grasps": [], "historical_fallback": True,
        }
        assert proposals.candidates[0].pose.position.to_list() == pytest.approx(
            [-.062, -.295, .058] if distance == .04 else [-.050, -.305, .051],
        )
        assert proposals.candidates[0].score == pytest.approx(.83)
        if mode == "scene_blocked" or (mode == "older_clear" and distance == .04):
            return type(proposals)(proposals.header, []), {"rejected": {"scene_insertion_collision": 1}}
        return proposals, {"rejected": {}, "retained": [{}]}

    checker = engine._grasp_quality = SimpleNamespace(
        fitted_shell_contact=Mock(return_value=None if mode == "sweep_blocked" else (.004, (.02, .02))),
        fitted_shell_score=Mock(return_value=.83),
        filter=Mock(side_effect=filter_seed),
    )

    preferred = engine._preferred_grasp_batch("new-apple", "arm", cloud, scene, [], round_shell=shell)

    assert (preferred is not None) == (mode in {"checked", "older_clear"})
    if mode == "retry":
        checker.fitted_shell_contact.assert_not_called()
    else:
        transform, checked_shell, standoff = checker.fitted_shell_contact.call_args_list[0].args
        assert transform[:3, 3].tolist() == pytest.approx([-.062, -.295, .058])
        assert checked_shell is shell and standoff == .04
    assert checker.filter.call_count == {
        "checked": 1, "sweep_blocked": 0, "scene_blocked": 2, "older_clear": 2, "retry": 0,
    }[mode]
    if preferred:
        _, quality, options = preferred
        _, _, pose, standoff, variant = next(options)
        assert pose.ts == cloud.ts and standoff == (.06 if mode == "older_clear" else .04)
        assert variant == "verified_shell"
        assert quality["retained"][0]["historical_fallback"] is True


def test_clipped_live_apple_is_a_perception_failure_before_motion():
    from dimos.protocol.rpc.rpc_utils import RemoteError

    engine, _, _ = preview_reproposal_fixture(None)
    engine._accepted_intent = SimpleNamespace(observation_revision=1)
    engine._clear_selection = Mock()
    engine._scene.get_objects = lambda: [{"object_id": "apple", "label": "apple"}]
    message = "Apple is clipped by the RGB-D frame. Keep the apple fully in view."
    engine._scene.get_live_pickup_snapshot = Mock(
        side_effect=RemoteError("ValueError", "builtins", (message,), "remote trace")
    )
    engine._prepare_candidates = Mock()
    engine._open_gripper = Mock()

    outcome = engine._pick_once("apple", "arm")

    engine._scene.get_live_pickup_snapshot.assert_called_once_with("apple", 1)
    assert outcome.error_code == "PERCEPTION_FAILED"
    assert outcome.message == message
    engine._prepare_candidates.assert_not_called()
    engine._open_gripper.assert_not_called()


@pytest.mark.parametrize("mode", ["new", "still_blocked", "same_capture", "retired", "replaced"])
def test_apple_insertion_rejection_rechecks_one_paired_snapshot(monkeypatch, mode):
    from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
    from dimos.msgs.std_msgs.Header import Header
    from openyam_coordinator_agentic import pick_and_place_module
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    original, original_scene = engine._observed_geometry("apple", 1)
    refreshed = SimpleNamespace(
        frame_id="world", ts=original.ts + .02, points_f32=original.points_f32,
    )
    refreshed_scene = object()
    fallback = engine._prepare_candidates(original, original_scene)
    learned = Mock(return_value=fallback)
    engine._prepare_candidates = learned
    engine._minimum_observation_ts = 0.0
    engine._pickup_geometry = Mock(side_effect=[
        (original, original_scene),
        (original, original_scene) if mode == "same_capture" else (refreshed, refreshed_scene),
    ])
    engine._scene.get_objects = lambda: [{"object_id": "apple", "label": "apple"}]
    engine._clear_selection = lambda: None
    engine._failed_grasps = []
    engine._before_pick_effect = lambda _: (
        WorkflowOutcome.fail("STALE_OBSERVATION", "Observation replaced") if mode == "replaced" else None
    )
    engine._task_current = lambda: mode != "retired" or engine._pickup_geometry.call_count < 2
    engine._gripper_group = lambda group: group
    stop = WorkflowOutcome.fail("CANCELLED", "End test before gripper motion")
    engine._open_gripper = Mock(return_value=stop)
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False, show_grasp_proposals=Mock(),
    )
    engine.config.fitted_shell_standoff_m = .06
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    monkeypatch.setattr(pick_and_place_module, "fit_round_shell", lambda *_: shell)

    def fitted(cloud, scene, **_):
        assert scene is (original_scene if cloud is original else refreshed_scene)
        header = Header(cloud.ts, "world")
        if cloud is refreshed and mode == "new":
            return GraspCandidateArray(header, fallback[0].candidates), {
                "retained": [{"checked_standoff": .06}], "rejected": {},
            }
        return GraspCandidateArray(header, []), {
            "retained": [], "rejected": {"scene_insertion_collision": 152},
        }

    engine._grasp_quality = SimpleNamespace(shell_candidates=Mock(side_effect=fitted))
    result = engine._pick_once("apple", "arm")

    assert engine._pickup_geometry.call_count == (1 if mode == "replaced" else 2)
    assert engine._grasp_quality.shell_candidates.call_count == (
        2 if mode in {"new", "still_blocked"} else 1
    )
    if mode in {"retired", "replaced"}:
        assert result.error_code == ("CANCELLED" if mode == "retired" else "STALE_OBSERVATION")
        engine._open_gripper.assert_not_called()
    else:
        assert result is stop
        engine._open_gripper.assert_called_once()
    if mode in {"still_blocked", "same_capture"}:
        pair = (refreshed, refreshed_scene) if mode == "still_blocked" else (original, original_scene)
        learned.assert_called_once_with(*pair, failed_grasps=[])
    else:
        learned.assert_not_called()


@pytest.mark.parametrize("route", ["unreachable", "uncertain", "dispatched"])
def test_pickup_reproposes_only_after_motion_free_exhaustion(route):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, proposals, _ = preview_reproposal_fixture(None)
    engine._pickup_geometry = lambda object_id: engine._observed_geometry(object_id, 1)
    engine._scene.get_objects = lambda: [{"object_id": "apple"}]
    engine._clear_selection = lambda: None
    engine._observation_failure = lambda cloud: None
    engine._before_pick_effect = lambda object_id: None
    engine._gripper_group = lambda group: group
    engine._failed_grasps = []
    opened, checked, moved = [], [], []
    engine._open_gripper = lambda *args: opened.append(args)

    def check(pregrasp, grasp, group):
        checked.append(grasp.x)
        if route == "dispatched":
            return WorkflowOutcome.ok("Transit ready", plan_id="planned")
        return WorkflowOutcome.fail("PLANNING_FAILED", "IK failed: joint limits")

    def move(*args):
        moved.append(args)
        return WorkflowOutcome.fail("PLANNING_FAILED", "Insertion unavailable")

    engine._manipulation = SimpleNamespace(
        effect_uncertain=route == "uncertain", show_grasp_proposals=lambda candidates: None,
        check_grasp_path=check,
    )
    engine._move_checked_pregrasp = move
    assert not engine._pick_once("apple", "arm").success
    assert len(opened) == 1
    assert len(proposals) == (2 if route == "unreachable" else 1)
    assert checked == ([0.30, 0.32] if route == "unreachable" else [0.30])
    assert len(moved) == (1 if route == "dispatched" else 0)


@pytest.mark.parametrize("retreat_clear", [True, False])
def test_pickup_retracts_open_jaws_before_retrying_unsupported_contact(retreat_clear):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, proposals, _ = preview_reproposal_fixture(None)
    engine._pickup_geometry = lambda object_id: engine._observed_geometry(object_id, 1)
    engine._scene.get_objects = lambda: [{"object_id": "apple"}]
    engine._clear_selection = lambda: None
    engine._observation_failure = lambda cloud: None
    engine._before_pick_effect = lambda object_id: None
    engine._gripper_group = lambda group: group
    engine._open_gripper = lambda *_: None
    engine._failed_grasps = []
    engine._move_checked_pregrasp = lambda *_: None
    steps, checked = [], []
    unsupported = WorkflowOutcome.fail("CONTACT_NOT_SUPPORTED", "Insufficient jaw support")
    blocked = WorkflowOutcome.fail("PLANNING_FAILED", "Retreat blocked")

    original_options = engine._planning_options

    def options(*args, **kwargs):
        for rank, candidate, grasp, standoff, variant in original_options(*args, **kwargs):
            yield rank, candidate, grasp, standoff, variant
            # A shorter insertion to the same contact may fix IK, but it
            # must not spend a second physical attempt on rejected geometry.
            yield rank, candidate, grasp, .04, variant

    def check(pregrasp, grasp, _group):
        checked.append((grasp.x, pregrasp.z))
        return WorkflowOutcome.ok("Transit ready", plan_id="planned")

    def approach(_pregrasp, grasp, _group, *_geometry, **_metrics):
        steps.append(("approach", grasp.x))
        return grasp, unsupported

    engine.config.transit_position_tolerance_m = .015

    def retreat(start, target, _group, *, position_tolerance_m):
        steps.append(("retreat", start.x))
        assert target.z > start.z
        assert position_tolerance_m == .015
        return None if retreat_clear else blocked

    def close(*_):
        pytest.fail("Unsupported contact must leave the jaws open")

    engine._approach_supported_contact = approach
    engine._planning_options = options
    engine._servo = retreat
    engine._close_stationary_and_verify = close
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False, show_grasp_proposals=lambda _: None,
        check_grasp_path=check,
    )
    result = engine._pick_once("apple", "arm")
    assert result is (unsupported if retreat_clear else blocked)
    assert steps == [("approach", .30), ("retreat", .30)]
    assert len(proposals) == 1
    assert checked == [(.30, .06)]


@pytest.mark.parametrize("mode", [
    "drift", "usable_drift", "settle_failed", "retired", "empty", "padded_fit", "loaded_lift",
    "learned_with_shell",
])
def test_pickup_revalidates_geometry_after_final_settle_before_closing(mode, monkeypatch):
    from openyam_coordinator_agentic import pick_and_place_module
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, proposals, _ = preview_reproposal_fixture(None)
    engine._pickup_geometry = lambda object_id: engine._observed_geometry(object_id, 1)
    engine._scene.get_objects = lambda: [{"object_id": "apple"}]
    engine._clear_selection = lambda: None
    engine._observation_failure = lambda cloud: None
    engine._before_pick_effect = lambda object_id: None
    engine._gripper_group = lambda group: group
    engine._open_gripper = lambda *_: None
    engine._failed_grasps = []
    engine._holding_object = False
    engine._move_checked_pregrasp = lambda *_: None
    engine._log_reached_pose = lambda *_: None
    engine._task_current = lambda: mode != "retired"
    engine._held_context = None
    engine.config.transit_position_tolerance_m = .015
    engine.config.contact_orientation_tolerance_deg = 3.0
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False,
        show_grasp_proposals=lambda _: None,
        check_grasp_path=lambda *_: WorkflowOutcome.ok("Transit ready", plan_id="planned"),
    )
    checks, retreats, settled, closed = [], [], [], []
    observations = iter([.306, .326])
    engine._fresh_group_pose = lambda _group: PoseStamped(
        frame_id="world", position=[next(observations), 0, 0],
    )
    engine._manipulation.move_to_contact = lambda *_: WorkflowOutcome.ok("Reached")
    engine._servo = lambda start, *_args, **_kwargs: retreats.append(start.x)

    def settle(target, _group, *, position_tolerance_m, motion_started):
        assert position_tolerance_m == float("inf")
        assert motion_started <= time.time()
        settled.append(target.x)
        if mode == "settle_failed":
            return WorkflowOutcome.fail("EXECUTION_FAILED", "Arm did not settle at target")

    def filter_contact(batch, _cloud, _scene, **_kwargs):
        x = batch.candidates[0].pose.x
        checks.append(x)
        accepted = mode != "drift" or x in (.30, .32)
        report = {"rejected": {} if accepted else {"insufficient_capture_fraction": 1}}
        if mode == "padded_fit":
            report["closing_fit"] = {"fits_physical_aperture": True}
        return type(batch)(batch.header, batch.candidates if accepted else []), report

    def close(_group, attained):
        assert mode in {"usable_drift", "empty", "padded_fit", "loaded_lift", "learned_with_shell"}
        closed.append(attained.x)
        if mode == "empty":
            empty = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Nothing in the jaws")
            empty.metadata["verified_empty_close"] = True
            return empty
        return WorkflowOutcome.fail("CANCELLED", "End test at closure")

    engine._await_pose = settle
    engine._grasp_quality = SimpleNamespace(filter=filter_contact)
    if mode == "loaded_lift":
        failed_lift = WorkflowOutcome.fail("PLANNING_FAILED", "IK failed: loaded lift")
        failed_lift.metadata["completed_pick_legs"] = 2
        engine._check_attained_pick_path = Mock(side_effect=[failed_lift, None])
        engine._return_home = Mock(return_value=None)
    if mode == "padded_fit":
        engine._scene.get_objects = lambda: [{"object_id": "apple", "label": "apple"}]
        shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
        monkeypatch.setattr(pick_and_place_module, "fit_round_shell", lambda *_: shell)
        engine.config.fitted_shell_standoff_m = .06
        engine._grasp_quality.shell_bite = lambda pose, _: (pose[0, 3] == .30, .043, .01432)
        engine._correct_shell_contact = Mock(
            side_effect=lambda _obj, attained, *_args, **kwargs: (
                attained, kwargs["original_failure"], None
            ),
        )

        def prepare_apple(cloud, scene, **kwargs):
            candidates, report = engine._prepare_candidates(cloud, scene, **kwargs)
            report["rejected"] = {}
            report["retained"][0]["checked_standoff"] = .06
            report["retained"][0]["proposal_source"] = "round_shell"
            return candidates, report

        engine._grasp_quality.shell_candidates = prepare_apple
    elif mode == "learned_with_shell":
        shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
        monkeypatch.setattr(pick_and_place_module, "fit_round_shell", lambda *_: shell)
        engine._fitted_shell_batch = Mock(return_value=(SimpleNamespace(candidates=[]), {"rejected": {}}, ()))
        engine._grasp_quality.shell_bite = Mock(side_effect=AssertionError("learned grasp"))
    if mode == "retired":
        engine._command_and_settle = lambda *_: pytest.fail("Retired task dispatched closure")
    else:
        engine._close_stationary_and_verify = close
    result = engine._pick_once("apple", "arm")
    if mode == "padded_fit":
        engine._correct_shell_contact.assert_called_once()
    assert not engine._holding_object
    if mode == "drift":
        assert result.error_code == "CONTACT_NOT_SUPPORTED"
        assert settled == [.30]
        assert checks == [.306]
        assert retreats == [.306]
        assert len(proposals) == 1
    elif mode == "loaded_lift":
        assert result.error_code == "PLANNING_FAILED"
        assert engine._check_attained_pick_path.call_count == 1
        assert settled == [.30]
        assert not closed
        assert retreats == [.306]
        engine._return_home.assert_not_called()
    elif mode in {"usable_drift", "empty", "padded_fit", "learned_with_shell"}:
        assert result.error_code == (
            "GRASP_VERIFICATION_FAILED" if mode == "empty" else "CANCELLED"
        )
        assert settled == [.30]
        assert checks == [.306]
        assert closed == [.306]
        assert not retreats
        if mode == "learned_with_shell":
            engine._grasp_quality.shell_bite.assert_not_called()
        if mode == "empty":
            assert len(engine._failed_grasps) == 1
            assert engine._failed_grasps[0][:3, 3] == pytest.approx([-.70, -1, -1])
    else:
        assert result.error_code == ("CANCELLED" if mode == "retired" else "EXECUTION_FAILED")
        assert checks == ([.306] if mode == "retired" else [])
        assert not retreats


@pytest.mark.parametrize(
    ("mode", "error_code", "attempts"),
    [
        ("unchanged", None, 2),
        ("revision_changed", "PERCEPTION_FAILED", 1),
        ("cached_depth", "STALE_OBSERVATION", 1),
        ("budget", "GRASP_VERIFICATION_FAILED", 3),
        ("blocked_retreat", "PLANNING_FAILED", 1),
        ("retired", "CANCELLED", 1),
    ],
)
def test_accepted_pickup_redetects_after_clearing_view(monkeypatch, mode, error_code, attempts):
    from openyam_coordinator_agentic import pick_and_place_module, task_workflow
    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent, rigid_matrix
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    pose = rigid_matrix(np.eye(4))
    intent = AcceptedIntent(
        "task", 1, "actor", "arm", "epoch", "apple", 4, 1, "map", "odom",
        pose, pose, (.07,) * 3,
    )
    engine._accepted_intent = intent
    engine._held_context = None
    engine.config.max_pick_attempts = 3
    engine.config.transit_position_tolerance_m = 0.025
    engine.config.retry_frame_settle_s = .5
    engine.config.max_scene_skew_s = .03
    engine.config.planning_frame = "world"
    clock = SimpleNamespace(now=100.)
    events = []
    engine.config.lift_distance_m = .10
    pregrasp = PoseStamped(frame_id="world", position=[.3, 0, .06])
    grasp = PoseStamped(frame_id="world", position=[.3, 0, 0])
    snapshot_attempt = 0

    def read_snapshot(object_id, revision):
        nonlocal snapshot_attempt
        snapshot_attempt += 1
        events.append(("depth", object_id, revision))
        assert (object_id, revision) == ("apple", 3 + snapshot_attempt)
        if snapshot_attempt > 1 and mode == "revision_changed":
            raise ValueError("Object detection changed. Detect again.")
        stamp = 100. if mode == "cached_depth" else clock.now
        capture = SimpleNamespace(frame_id="world", ts=stamp)
        return capture, capture

    def pick(object_id, group_id):
        try:
            capture, _ = engine._pickup_geometry(object_id)
        except ValueError as exc:
            return WorkflowOutcome.fail("PERCEPTION_FAILED", str(exc))
        if failure := engine._observation_failure(capture):
            return failure
        events.append(("pick", object_id, group_id))
        if snapshot_attempt == 1 or mode == "budget":
            engine._last_grasp_leg = (pregrasp, grasp, group_id)
            empty = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Nothing in the jaws")
            empty.metadata["verified_empty_close"] = True
            return empty
        return WorkflowOutcome.ok("Lift verified")

    def retreat(start, target, group):
        assert (start, group) == (grasp, "arm")
        assert target.position.to_list() == pytest.approx([.3, 0, .08])
        events.append("retreat")
        if mode == "blocked_retreat":
            return WorkflowOutcome.fail("PLANNING_FAILED", "Retreat blocked")

    clock.time = lambda: clock.now
    clock.sleep = lambda _: pytest.fail("Retry must not sleep before requesting a frame")
    monkeypatch.setattr(pick_and_place_module, "time", clock)
    monkeypatch.setattr(task_workflow, "time", clock)
    engine._task_current = lambda: mode != "retired" or clock.now == 100.
    engine._scene.get_live_pickup_snapshot = read_snapshot
    engine._scene.confirm_pickup_source = lambda *_: mode != "revision_changed" or snapshot_attempt == 1
    engine._pick_once = pick
    engine._servo = retreat
    engine._fresh_group_pose = lambda _: grasp
    def detect(object_id, revision, catalog_revision, after_ts, timeout_s):
        assert timeout_s == .5
        clock.now += .1
        assert object_id == "apple" and catalog_revision is None
        assert after_ts < clock.now
        events.append(("detect", revision))
        return {"revision": revision + 1, "center": (.31, 0, 0), "size": (.07,) * 3}

    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._scene.redetect_pickup_source = detect
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=lambda: None)

    result = engine._pick_accepted_source(intent)
    assert result.error_code == error_code
    assert result.success is (error_code is None)
    assert result.metadata["grasp_attempts"] == attempts
    first_pick = [("depth", "apple", 4), ("pick", "apple", "arm")]
    if mode == "blocked_retreat":
        assert events == [*first_pick, "retreat"]
    elif mode == "budget":
        assert events == [
            *first_pick, "retreat", ("detect", 4),
            ("depth", "apple", 5), ("pick", "apple", "arm"), "retreat", ("detect", 5),
            ("depth", "apple", 6), ("pick", "apple", "arm"),
        ]
    else:
        assert events[:3] == [*first_pick, "retreat"]
        assert events[3:] == {
            "unchanged": [("detect", 4), ("depth", "apple", 5), ("pick", "apple", "arm")],
            "revision_changed": [("detect", 4), ("depth", "apple", 5), ("detect", 5),
                                 ("depth", "apple", 6), ("detect", 6), ("depth", "apple", 7)],
            "cached_depth": [("detect", 4), ("depth", "apple", 5), ("detect", 5),
                             ("depth", "apple", 6), ("detect", 6), ("depth", "apple", 7)],
            "retired": [("detect", 4)],
        }[mode]


@pytest.mark.parametrize("mode", ["ambiguous", "held", "uncertain_hold", "uncertain_effect"])
def test_accepted_pickup_does_not_retreat_or_retry_an_ambiguous_close(mode):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    intent = SimpleNamespace(object_id="apple", group_id="arm")
    engine.config.max_pick_attempts = 3
    engine._held_context = None
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    result = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Nothing in the jaws")
    if mode != "ambiguous":
        result.metadata["verified_empty_close"] = True
    picks = []

    def pick(*args):
        picks.append(args)
        engine._holding_object = mode == "held"
        engine._held_context = object() if mode == "uncertain_hold" else None
        engine._manipulation.effect_uncertain = mode == "uncertain_effect"
        return result

    engine._pick_once = pick
    engine._back_off_after_failed_grasp = lambda: pytest.fail("Unsafe retreat or retry")
    assert engine._pick_accepted_source(intent) is result
    assert picks == [("apple", "arm")]


@pytest.mark.parametrize(
    ("mode", "expected", "attempts"),
    [
        ("unchanged", None, 2),
        ("moved", None, 2),
        ("empty", None, 2),
        ("missing", "HOLD_LOST", 1),
        ("miss_then_refresh", None, 2),
        ("third_scan_refresh", None, 2),
        ("budget", "HOLD_LOST", 3),
        ("uncertain", "HOLD_VERIFICATION_FAILED", 1),
        ("retired", "CANCELLED", 1),
        ("no_pose", "RETRY_BACKOFF_FAILED", 1),
        ("short_lift", None, 2),
        ("reposition", None, 2),
        ("blocked_reposition", None, 2),
        ("retraction_effect_failed", "EXECUTION_FAILED", 1),
        ("planning", None, 1),
        ("planning_exhausted", "PLANNING_FAILED", 0),
        ("planning_then_empty", None, 2),
        ("released_close", None, 2),
        ("recovered_lift", None, 2),
    ],
)
def test_lost_lift_redetects_the_source_after_empty_feedback(monkeypatch, mode, expected, attempts):
    from unittest.mock import Mock

    from openyam_coordinator_agentic import task_workflow
    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent, rigid_matrix
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.pick_and_place_module import GraspExecutionConfig

    engine, _, _ = preview_reproposal_fixture(None)
    destination = rigid_matrix(np.eye(4))
    intent = AcceptedIntent(
        "task", 1, "actor", "arm", "epoch", "apple", 7, 1, "map", "odom",
        destination, destination, (.07, .07, .07),
    )
    engine._accepted_intent = intent
    new_center = (.025, 0, 0) if mode == "moved" else (0, 0, 0)
    engine.config.max_pick_attempts = GraspExecutionConfig.model_fields["max_pick_attempts"].default
    engine.config.retry_frame_settle_s = .5
    engine.config.lift_distance_m = .10
    clock = SimpleNamespace(now=100.0)
    clock.time = lambda: clock.now
    clock.sleep = lambda _: pytest.fail("Retry must not sleep before requesting a frame")
    monkeypatch.setattr(task_workflow, "time", clock)
    engine._task_current = lambda: mode != "retired" or clock.now == 100
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._back_off_after_failed_grasp = Mock(side_effect=AssertionError("Unsafe reversal from lift"))
    engine._return_home = Mock()
    engine._return_home.return_value = None
    engine._release_failed_close_at_contact = Mock(return_value=None)
    engine._recover_unverified_lift = Mock(return_value=None)
    def detect(_id, revision, _catalog, after_ts, timeout_s):
        assert timeout_s == .5
        clock.now += .5
        if (
            mode == "missing" or (mode == "miss_then_refresh" and after_ts == 100.0)
            or (mode == "third_scan_refresh" and after_ts < 101.0)
        ):
            return None
        return {"revision": revision + 1, "center": new_center, "size": (.07,) * 3}

    engine._scene = SimpleNamespace(redetect_pickup_source=Mock(side_effect=detect))
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=Mock())
    failed = WorkflowOutcome.fail("HOLD_VERIFICATION_FAILED", "Lift hold failed")
    engine._held_context = None
    contact = PoseStamped(frame_id="world")
    engine._servo = Mock(return_value=None)
    lifted = PoseStamped(frame_id="world", position=[0, 0, .02 if mode == "short_lift" else .08])
    if mode in {
        "reposition", "blocked_reposition", "retraction_effect_failed", "missing", "miss_then_refresh", "third_scan_refresh",
    }:
        lifted = PoseStamped(frame_id="world", position=[.3, 0, .08])
    if mode == "blocked_reposition":
        engine._servo.return_value = WorkflowOutcome.fail("PLANNING_FAILED", "Retraction blocked")
    if mode == "retraction_effect_failed":
        engine._servo.return_value = WorkflowOutcome.fail("EXECUTION_FAILED", "Retraction failed")
    engine._fresh_group_pose = Mock(return_value=(
        None if mode == "no_pose" else contact if mode in {"empty", "released_close"} else lifted
    ))
    if mode in {"missing", "third_scan_refresh"}:
        engine._fresh_group_pose.side_effect = [
            lifted, lifted, PoseStamped(frame_id="world", position=[.25, 0, .08]),
        ]
    if mode == "empty":
        failed = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Empty close")
        failed.metadata["verified_empty_close"] = True
    elif mode == "released_close":
        failed = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Closure did not settle")
    elif mode in {"planning", "planning_then_empty", "planning_exhausted"}:
        failed = WorkflowOutcome.fail("PLANNING_FAILED", "No reachable loaded path")

    def pick(object_id, group):
        assert (object_id, group) == ("apple", "arm")
        engine._pickup_catalog_revision = 11
        if mode in {"budget", "uncertain", "planning_exhausted"} or engine._pick_once.call_count == 1:
            if mode not in {"planning", "planning_then_empty", "planning_exhausted"}:
                engine._last_grasp_leg = (contact, contact, group)
            if mode == "recovered_lift":
                engine._held_context = object()
            return failed
        if mode in {"reposition", "blocked_reposition", "retraction_effect_failed"} and engine._pick_once.call_count == 2:
            missed = WorkflowOutcome.fail("PLANNING_FAILED", "No reachable approach path")
            missed.metadata.update(completed_pick_legs=0, planning=[{"success": False}])
            return missed
        if mode == "planning_then_empty" and engine._pick_once.call_count == 2:
            engine._last_grasp_leg = (contact, contact, group)
            empty = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Empty close")
            empty.metadata["verified_empty_close"] = True
            return empty
        return WorkflowOutcome.ok("Lift verified")

    engine._pick_once = Mock(side_effect=pick)
    engine._clear_payload_if_jaws_fully_closed = Mock(
        return_value=mode not in {"uncertain", "recovered_lift"},
    )

    result = engine._pick_accepted_source(intent)

    assert result.error_code == expected
    assert result.metadata["grasp_attempts"] == attempts
    extra_planning_calls = (
        3 if mode == "planning_exhausted" else
        mode in {"reposition", "blocked_reposition", "retraction_effect_failed", "planning", "planning_then_empty"}
    )
    assert engine._pick_once.call_count == attempts + extra_planning_calls
    engine._back_off_after_failed_grasp.assert_not_called()
    engine._return_home.assert_not_called()
    if mode in {"uncertain", "no_pose"}:
        engine._scene.redetect_pickup_source.assert_not_called()
    elif mode in {"reposition", "blocked_reposition"}:
        assert engine._scene.redetect_pickup_source.call_args_list == [
            (("apple", 7, 11, 100.0, .5), {}), (("apple", 8, None, 100.5, .5), {}),
        ]
    elif mode in {"missing", "third_scan_refresh"}:
        assert engine._scene.redetect_pickup_source.call_args_list == [
            (("apple", 7, 11, 100.0, .5), {}), (("apple", 7, 11, 100.5, .5), {}),
            (("apple", 7, 11, 101.0, .5), {}),
        ]
    elif mode in {"miss_then_refresh", "planning_then_empty", "planning_exhausted"}:
        assert engine._scene.redetect_pickup_source.call_args_list == (
            [(("apple", 7, None, 100.0, .5), {}), (("apple", 8, None, 100.5, .5), {})]
            if mode in {"planning_then_empty", "planning_exhausted"} else
            [(("apple", 7, 11, 100.0, .5), {}), (("apple", 7, 11, 100.5, .5), {})]
        )
    elif mode == "budget":
        assert engine._scene.redetect_pickup_source.call_args_list == [
            (("apple", 7, 11, 100.0, .5), {}), (("apple", 8, 11, 100.5, .5), {}),
        ]
    else:
        engine._scene.redetect_pickup_source.assert_called_once_with(
            "apple", 7, None if mode in {"empty", "planning", "released_close"} else 11, 100.0, .5,
        )
    assert engine._scene_presentation.ar_publish_observed_scene.call_count == (
        2 if mode in {"reposition", "blocked_reposition", "planning_then_empty", "budget", "planning_exhausted"} else
        1 if attempts == 2 or mode in {"planning", "retraction_effect_failed"} else 0
    )
    if mode in {"empty", "short_lift", "released_close", "planning_then_empty"}:
        engine._servo.assert_called_once()
        start, end, group = engine._servo.call_args.args
        assert start is (lifted if mode in {"short_lift", "planning_then_empty"} else contact)
        assert group == "arm"
        assert end.position.z == pytest.approx(.16 if mode == "planning_then_empty" else .08)
    elif mode in {"missing", "third_scan_refresh"}:
        assert engine._servo.call_count == 2
        for call, start_x, goal_x in zip(engine._servo.call_args_list, (.3, .25), (.25, .20)):
            start, end, group = call.args
            assert group == "arm"
            assert start.position.to_list() == pytest.approx([start_x, 0, .08])
            assert end.position.to_list() == pytest.approx([goal_x, 0, .08])
    elif mode in {"reposition", "blocked_reposition", "retraction_effect_failed", "miss_then_refresh"}:
        engine._servo.assert_called_once()
        start, end, group = engine._servo.call_args.args
        assert start is lifted and group == "arm"
        assert end.position.to_list() == pytest.approx([.25, 0, .08])
    else:
        engine._servo.assert_not_called()
    if engine._scene_presentation.ar_publish_observed_scene.call_count:
        assert engine._accepted_intent.observation_revision == (
            8 + (mode in {"reposition", "blocked_reposition", "planning_then_empty", "budget", "planning_exhausted"})
        )
        assert tuple(row[3] for row in engine._accepted_intent.frozen_box_pose[:3]) == new_center
        assert engine._accepted_intent.native_destination == destination


@pytest.mark.parametrize(
    ("reason", "warning"),
    [
        ("scene_insertion_collision", "Grasp blocked. Reposition and detect again."),
        ("support_plane_collision", "Grasp blocked. Reposition and detect again."),
        ("object_does_not_fit", "Grasp did not fit. Turn the object."),
        ("insufficient_opposing_contacts", "Grip not secure. Reposition the object."),
        (None, "Grip not secure. Reposition the object."),
    ],
)
def test_attained_contact_failure_has_a_short_actionable_warning(reason, warning):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._task_current = lambda: False
    engine._held_context = None
    engine._holding_object = False
    failure = WorkflowOutcome.fail("CONTACT_NOT_SUPPORTED", "Original detailed contact failure")
    if reason is not None:
        failure.metadata["contact_quality"] = {"rejected": {reason: 1}}

    result, held = engine._task_failure(failure)

    assert held is None
    assert result.error_code == "CONTACT_NOT_SUPPORTED"
    assert result.message == warning
    assert result.metadata["contact_reason"] == "Original detailed contact failure"
    if reason is not None:
        assert result.metadata["contact_quality"]["rejected"] == {reason: 1}


@pytest.mark.parametrize("mode", ["reopened", "reopen_failed", "jaw_feedback_missing"])
def test_empty_close_is_confirmed_only_after_verified_reopen(mode):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig, GripperSettle
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.pick_and_place_module import (
        OpenYamPickAndPlaceModule,
        confirmed_empty_close,
    )

    config = GraspVerificationConfig()
    events = []
    reopen_failure = WorkflowOutcome.fail("GRIPPER_OPEN_FAILED", "Jaw did not reopen")
    position = None if mode == "jaw_feedback_missing" else config.closed_position
    engine = SimpleNamespace(
        config=SimpleNamespace(grasp_verification=config),
        _gripper_position=lambda _: pytest.fail("Closure logging must reuse settled jaw feedback"),
        _pose_record=lambda _: {},
        _command_and_settle=lambda *_: GripperSettle(True, position, True, .4),
        _open_gripper=lambda *_: (
            events.append("reopen") or (reopen_failure if mode == "reopen_failed" else None)
        ),
    )

    result = OpenYamPickAndPlaceModule._close_stationary_and_verify(
        engine, "arm", PoseStamped(frame_id="world"),
    )
    assert result is not None
    assert confirmed_empty_close(result) is (mode == "reopened")
    assert events == ([] if mode == "jaw_feedback_missing" else ["reopen"])
    if mode == "reopen_failed":
        assert result is reopen_failure


def test_pickup_retracts_without_closing_when_detection_changes_during_insertion():
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine._pickup_geometry = lambda object_id: engine._observed_geometry(object_id, 1)
    engine._scene.get_objects = lambda: [{"object_id": "apple"}]
    engine._clear_selection = lambda: None
    engine._observation_failure = lambda cloud: None
    engine._gripper_group = lambda group: group
    engine._open_gripper = lambda *_: None
    engine._failed_grasps = []
    engine._task_current = lambda: True
    engine._move_checked_pregrasp = lambda *_: None
    engine.config.transit_position_tolerance_m = .015
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False,
        show_grasp_proposals=lambda _: None,
        check_grasp_path=lambda *_: WorkflowOutcome.ok("Transit ready", plan_id="planned"),
    )
    changed = WorkflowOutcome.fail("STALE_OBSERVATION", "Object detection changed")
    source_current = True
    retreats = []
    engine._before_pick_effect = lambda _: None if source_current else changed

    def approach(_pregrasp, grasp, *_args, **_kwargs):
        nonlocal source_current
        source_current = False
        return grasp, None

    engine._approach_supported_contact = approach
    engine._servo = lambda start, end, *_args, **_kwargs: retreats.append((start.z, end.z))
    engine._close_stationary_and_verify = lambda *_: pytest.fail("Retired source was closed on")

    assert engine._pick_once("apple", "arm") is changed
    assert retreats == [(0.0, .06)]


@pytest.mark.parametrize("case", ["retry", "retired", "exhausted"])
def test_execute_checks_loaded_destination_before_dispatch(case):
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.placement_preview import PreviewCandidatesExhausted

    engine, proposals, _ = preview_reproposal_fixture(None)
    destination = np.eye(4)
    destination[0, 3] = .05
    engine._accepted_intent = SimpleNamespace(
        object_id="apple", box_size=(.08, .08, .06), frozen_box_pose=np.eye(4),
        native_destination=destination, attempt_id=None, target_revision=1, group_id="arm",
        observation_revision=1, task_id="execute-test",
    )
    engine._scene.get_objects = lambda: [{"object_id": "apple"}]
    engine._pickup_geometry = lambda _: engine._observed_geometry("apple", 1)
    engine._clear_selection = lambda: None
    retired = False
    stopped = WorkflowOutcome.fail("CANCELLED", "Task retired")
    engine._task_current = lambda: not retired
    engine._observation_failure = lambda _: stopped if retired else None
    engine._gripper_group = lambda group: group
    engine._open_gripper = lambda *_: None
    engine._failed_grasps = []
    checked, planned, dispatched = [], [], []

    def check(_planner, path):
        nonlocal retired
        assert path.place.x == pytest.approx(path.grasp.x + .05)
        checked.append((path.grasp.x, path.lift.z))
        if case == "retired":
            retired = True
            return stopped
        if path.grasp.x == .30:
            raise PreviewCandidatesExhausted("IK failed: loaded lift", 2)
        if case == "exhausted":
            raise PreviewCandidatesExhausted("IK failed: pregrasp", 0)
        return WorkflowOutcome.ok("Transit ready", plan_id=path.grasp.x)

    engine._placement_preview = SimpleNamespace()

    def plan(_pregrasp, grasp, _group):
        planned.append(grasp.x)
        return WorkflowOutcome.ok("Transit ready", plan_id=grasp.x)

    engine._manipulation = SimpleNamespace(
        effect_uncertain=False,
        show_grasp_proposals=lambda _: None,
        check_grasp_path=plan,
        prepare_pick_transit=check,
    )
    engine._move_checked_pregrasp = lambda _, _group, plan_id: dispatched.append(plan_id) or stopped
    result = engine._pick_once("apple", "arm")
    if case == "exhausted":
        engine._held_context = None
        engine._holding_object = False
        engine._task_current = lambda: True
        engine._return_home = Mock(return_value=None)
        result, _ = engine._task_failure(result)
        assert "reset_completed" not in result.metadata
        engine._return_home.assert_not_called()
        assert result.message == "No reachable loaded lift path"
        assert result.metadata["planner_reason"] == "IK failed: loaded lift"
        assert not planned and not dispatched
        return
    assert result is stopped
    if case == "retired":
        assert checked == [(.30, .045)]
        assert not planned and not dispatched
        return
    assert len(proposals) == 2
    assert checked == [(.30, .045), (.30, .070), (.32, .045)]
    assert not planned
    assert dispatched == [.32]


@pytest.mark.parametrize("position, advancing, clears", [
    (0.002, True, True), (0.132, True, False), (0.002, False, False),
])
def test_lost_payload_requires_confirmed_closed_jaws(position, advancing, clears):
    from time import time
    from unittest.mock import Mock

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.grasp_verification = SimpleNamespace(closed_position=0.0, settle_tolerance=.005)
    engine.config.max_joint_state_age_s = .5
    engine._held_context = object()
    engine._holding_object = True
    engine._accepted_intent = SimpleNamespace(task_id="task")
    engine._task_presentation = Mock()
    cached = time()
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False,
        current=lambda: True,
        command=Mock(),
        read=lambda _: (time() if advancing else cached, position),
    )
    assert engine._clear_payload_if_jaws_fully_closed() is clears
    assert engine._holding_object is not clears
    if clears:
        engine._manipulation.command.assert_called_once_with("set_payload", payload=None)
        engine._task_presentation.ar_record_held_object.assert_called_once_with("task", None)
    else:
        engine._manipulation.command.assert_not_called()


@pytest.mark.parametrize("height_error", [0.0, 0.015])
def test_stalled_close_opens_only_at_original_support(height_error):
    from unittest.mock import Mock

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.contact_position_tolerance_m = .025
    engine.config.contact_orientation_tolerance_deg = 8
    contact = PoseStamped(frame_id="world", position=[.3, 0, .04])
    reached = PoseStamped(frame_id="world", position=[.3, 0, .04 + height_error])
    engine._last_grasp_leg = (contact, contact, "arm")
    engine._held_context = SimpleNamespace(state="uncertain")
    engine._holding_object = True
    engine._accepted_intent = SimpleNamespace(task_id="task")
    engine._task_presentation = Mock()
    engine._fresh_group_pose = Mock(return_value=reached)
    engine._open_gripper = Mock(return_value=None)

    failure = engine._release_failed_close_at_contact("arm")

    if height_error:
        assert failure.error_code == "GRASP_RECOVERY_FAILED"
        engine._open_gripper.assert_not_called()
        assert engine._held_context is not None
    else:
        assert failure is None and engine._held_context is None
        engine._open_gripper.assert_called_once_with("arm", "at the original supported contact")
        engine._task_presentation.ar_record_held_object.assert_called_once_with("task", None)


@pytest.mark.parametrize("lowering_blocked", [False, True])
def test_unverified_lift_only_opens_after_checked_lowering(lowering_blocked):
    from unittest.mock import Mock

    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.contact_position_tolerance_m = .025
    engine.config.contact_orientation_tolerance_deg = 8
    engine.config.max_joint_state_age_s = .5
    engine.config.grasp_verification = SimpleNamespace(held_low=.1, held_high=.95)
    pregrasp = PoseStamped(frame_id="world", position=[.3, 0, .13])
    contact = PoseStamped(frame_id="world", position=[.3, 0, .04])
    lifted = PoseStamped(frame_id="world", position=[.3, 0, .14])
    engine._last_grasp_leg = (pregrasp, contact, "arm")
    engine._held_context = SimpleNamespace(
        object_id="apple", state="lifting", box_size=(.07, .07, .07),
        tcp_from_object=np.eye(4),
    )
    engine._holding_object = True
    engine._accepted_intent = SimpleNamespace(task_id="task")
    engine._hold_feedback = Mock(return_value=(time.time(), .469))
    engine.config.lift_distance_m = .10
    engine._fresh_group_pose = Mock(side_effect=[lifted, contact, pregrasp])
    motion_failure = WorkflowOutcome.fail("PLANNING_FAILED", "Obstruction") if lowering_blocked else None
    engine._servo = Mock(return_value=motion_failure)
    engine._release_at_placement = Mock(return_value=None)
    engine._manipulation = Mock()
    engine._manipulation.command.return_value = {"status": "completed", "obstacle": "placed:apple"}
    engine._placement_preview = SimpleNamespace(
        ar_check_release_exit=lambda _context, _obstacle, target, _release, **_options: target,
    )
    engine._task_presentation = Mock()
    engine._retreat_after_release = Mock(return_value=None)
    engine._return_home = Mock(return_value=None)

    failure = engine._recover_unverified_lift("arm")

    engine._servo.assert_called_once_with(lifted, contact, "arm")
    assert failure is motion_failure
    if lowering_blocked:
        engine._release_at_placement.assert_not_called()
        engine._manipulation.command.assert_not_called()
        assert engine._held_context is not None
    else:
        engine._release_at_placement.assert_called_once_with("arm")
        engine._retreat_after_release.assert_called_once_with(contact, pregrasp, "arm", "placed:apple")
        engine._return_home.assert_not_called()
        assert engine._held_context is None


@pytest.mark.parametrize("interrupted", [False, True])
def test_placement_and_release_each_get_two_retries(interrupted):
    from unittest.mock import Mock

    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.planning_frame = "world"
    engine.config.pregrasp_offset = .06
    engine._held_context = SimpleNamespace(label="block", placement_tcp=lambda _: np.eye(4))
    engine._task_current = lambda: True
    engine._manipulation = SimpleNamespace(effect_uncertain=interrupted)
    pose = PoseStamped(frame_id="world")
    planning_failure = WorkflowOutcome.fail("PLANNING_FAILED", "Approach unavailable")
    placement_failure = WorkflowOutcome.fail("EXECUTION_FAILED", "Missed release height")
    opening_failure = WorkflowOutcome.fail("GRIPPER_OPEN_FAILED", "Jaw did not reach open")
    engine._move = Mock(side_effect=[planning_failure, planning_failure, None])
    engine._servo = Mock(side_effect=[planning_failure, None, None])
    engine._fresh_group_pose = Mock(return_value=pose)
    engine._place_observed_payload = lambda target, _observation, _group, **_kwargs: (target, None)
    engine._measure_release_pose = Mock(side_effect=[
        (None, None, placement_failure), (pose, np.eye(4), None),
    ])
    engine._open_for_reset = Mock(side_effect=[opening_failure, opening_failure, None])
    intent = SimpleNamespace(group_id="arm", task_id="task")

    _, reached, _, failure = engine._position_payload_for_release(intent)

    if interrupted:
        assert failure is planning_failure
        assert engine._move.call_count == 1
        assert engine._release_at_placement("arm") is opening_failure
        assert engine._open_for_reset.call_count == 1
    else:
        assert failure is None and reached is pose
        assert engine._move.call_count == 3
        assert engine._servo.call_count == 3
        assert engine._servo.call_args.args[0] is pose
        assert engine._measure_release_pose.call_count == 2
        assert engine._release_at_placement("arm") is None
        assert engine._open_for_reset.call_count == 3
