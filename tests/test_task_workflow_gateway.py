"""Materialized workflow legs dispatch an exact plan before presenting it."""

from collections import OrderedDict
from dataclasses import replace
from threading import Lock
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from dimos.ar.manipulation.task import TaskContext
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.task_workflow import WorkflowGateway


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


@pytest.mark.parametrize("start_changes", [False, True])
def test_prechecked_transit_presents_exact_plan_and_replans_once_on_start_change(start_changes):
    from openyam_coordinator_agentic.placement_preview import PlacementPath

    port, runtime, presentation = gateway()
    pose = PoseStamped(frame_id="world")
    path = PlacementPath(pose, pose, pose, None, None, "apple", (.05,) * 3, np.eye(4))
    prepared = {"plan_id": "checked", "trajectory": [{"time": 0, "positions": [0]}]}
    planner = SimpleNamespace(ar_prepare_pick_transit=Mock(return_value=prepared))
    native_command = runtime.ar_task_command

    def command(context, action, body):
        if start_changes and action == "execute_retained_plan" and body["plan_id"] == "checked":
            return {"status": "rejected", "code": "pregrasp_start_changed"}
        return native_command(context, action, body)

    runtime.ar_task_command = command
    result = port.prepare_pick_transit(planner, path)
    planner.ar_prepare_pick_transit.assert_called_once_with(runtime.context, path)
    assert port.execute_grasp_transit(result.metadata["plan_id"], "manipulator").success
    expected_id = "1" if start_changes else "checked"
    assert port.pickup_transit_prechecked is not start_changes
    assert runtime.effects == [("execute_retained_plan", {"plan_id": expected_id})]
    assert [plan["plan_id"] for _, _, plan in presentation.presented] == [expected_id]
    assert len(runtime.planning_actions) == int(start_changes)


def test_successful_pickup_keeps_the_lifted_payload_without_resetting():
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
    assert not runtime.effects


@pytest.mark.parametrize(
    ("reset_accepted", "height_error", "correction"),
    [(True, 0.0, False), (False, 0.0, False), (False, 0.015, False), (True, 0.011, True)],
)
def test_full_pose_placement_uses_frozen_object_transform_then_resets(
    reset_accepted, height_error, correction,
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
    read = runtime.ar_task_read

    def read_with_home(context, action, body):
        if action == "gripper_measurement":
            return time.time(), 0.4
        reply = read(context, action, body)
        if action == "get_state":
            reply.groups["manipulator"].joint_presets = {"home": home}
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
        assert [action for action, _ in runtime.effects] == ["release_payload", "execute_retained_plan"]
        assert records == [("task", None)]
        presentation.ar_present_retained_plan(task_id, operation_id, plan)

    engine._task_presentation = SimpleNamespace(
        ar_record_held_object=lambda task_id, value: records.append((task_id, value)),
        ar_present_retained_plan=present_reset,
        ar_record_retained_arrival=presentation.ar_record_retained_arrival,
    )
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=lambda: None)
    engine._scene = SimpleNamespace(retire_released_object=lambda _: None)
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
                assert np.allclose(pose_matrix(end) @ tcp_object, correction_target)
        reached.append(end)

    engine._servo = servo
    measured_object = target.copy()
    measured_object[0, 3] += 0.009 if correction else 0.020
    measured_object[2, 3] += height_error
    measured_tcp = matrix_pose(measured_object @ np.linalg.inv(tcp_object), "world")
    corrected_object = target.copy()
    corrected_object[0, 3] += 0.002
    corrected_tcp = matrix_pose(corrected_object @ np.linalg.inv(tcp_object), "world")
    engine._fresh_group_pose = (
        Mock(side_effect=[measured_tcp, corrected_tcp]) if correction else lambda _: measured_tcp
    )
    engine._open_gripper = lambda *args: None
    engine._await_home = Mock(return_value=None)
    result, remaining = engine.run_accepted_intent(intent, runtime.context, held)
    if height_error and not correction:
        assert not result.success
        assert not any(action == "release_payload" for action, _ in runtime.effects)
        assert remaining is not None
        return
    assert result.success is reset_accepted
    assert remaining is None
    # preplace, target, retract: complete target orientation is retained.
    assert np.allclose(pose_matrix(reached[1]) @ tcp_object, target)
    assert records == [("task", None)]
    assert runtime.effects[0][0] == "release_payload"
    assert np.allclose(
        pose_matrix(runtime.effects[0][1]["obstacle"].pose),
        corrected_object if correction else measured_object,
    )
    assert runtime.planning_actions == [("plan_to_joints", {"joints": {"arm/yam_joint1": 0}})]
    assert len(presentation.presented) == int(reset_accepted)
    if reset_accepted:
        assert result.message == "Object placed. Arm reset."
        engine._await_home.assert_called_once_with(home, "manipulator")
        assert [action for action, _ in runtime.effects] == [
            "release_payload", "execute_retained_plan", "clear_retreat_obstacle",
        ]
    else:
        assert result.message == "Object placed. Reset incomplete."
        assert result.metadata["placement_released"]
        assert [action for action, _ in runtime.effects] == ["release_payload"]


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
    error = PoseStamped(frame_id="world", position=[.11, -.3, .06])
    engine._fresh_group_pose = Mock(side_effect=[error, target])
    engine._hold_feedback = Mock(side_effect=AssertionError("Correction needs fresh pose only"))
    engine._servo = Mock(return_value=None)

    reached, released, failure = engine._measure_release_pose(target, "arm", held)

    assert failure is None and reached is target
    np.testing.assert_allclose(released, pose_matrix(target))
    engine._servo.assert_called_once()


@pytest.mark.parametrize(("offset", "corrects"), [
    ((.000, -.0057, .0036), True),
    ((.0015, -.0075, .0035), True),
    ((.0042, -.0129, .0196), True),
    ((.0042, -.0129, -.0196), False),
    ((.0042, -.0129, .0260), False),
])
def test_release_correction_replays_settled_tcp_errors(offset, corrects):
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

    if corrects:
        assert failure is None and reached is target
        np.testing.assert_allclose(released[:3, 3], [.1, -.3, .06])
        engine._servo.assert_called_once()
        start, goal, group = engine._servo.call_args.args
        assert start is initial and group == "arm"
        xy = np.array(offset[:2])
        expected = np.array([.1, -.3]) - xy * min(1, .010 / np.linalg.norm(xy))
        np.testing.assert_allclose(goal.position.to_list(), [*expected, .06])
        assert goal.orientation == target.orientation
    else:
        assert reached is released is None and failure.error_code == "EXECUTION_FAILED"
        engine._servo.assert_not_called()


@pytest.mark.parametrize("plan_rejected", [False, True])
def test_carried_apple_correction_uses_measured_payload_and_checked_servo(plan_rejected):
    from openyam_coordinator_agentic.manipulation_intent import HeldObject, rigid_matrix
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.07, .07, .07), 1,
                      label="apple", jaw_position=.4)
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    target = PoseStamped(frame_id="world", position=[.04, -.30, .04])
    observation_pose = PoseStamped(frame_id="world", position=[.04, -.30, .06])
    engine.config = SimpleNamespace(
        contact_position_tolerance_m=.025, contact_orientation_tolerance_deg=8.0,
    )
    engine._held_context = held
    engine._fresh_group_pose = Mock(return_value=observation_pose)
    engine._scene = SimpleNamespace(observe_carried_apple=Mock(return_value=(.04, -.336, .059)))
    engine._attach_payload = Mock()
    engine._servo = Mock(side_effect=[
        WorkflowOutcome.fail("PLANNING_FAILED", "Blocked") if plan_rejected else None,
        None,
    ])

    corrected, failure = engine._place_observed_apple(target, observation_pose, "arm")

    assert failure is None
    np.testing.assert_allclose(
        np.asarray(engine._held_context.tcp_from_object)[:3, 3], [0, -.036, 0],
    )
    engine._attach_payload.assert_called_once_with("arm", held=engine._held_context)
    start, checked, group = engine._servo.call_args_list[0].args
    assert start is observation_pose and group == "arm"
    np.testing.assert_allclose(checked.position.to_list(), [.04, -.28, .04])
    assert corrected is (target if plan_rejected else checked)
    if plan_rejected:
        assert engine._servo.call_args.args == (observation_pose, target, "arm")


@pytest.mark.parametrize(("clearance", "expected_legs", "failure_code"), [
    ([True], 1, None),
    ([False, True], 2, None),
    ([False, False], 2, "RESET_FAILED"),
])
def test_release_retreat_rechecks_full_scene_from_attained_pose(
    clearance, expected_legs, failure_code,
):
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(transit_position_tolerance_m=.025)
    engine._manipulation = SimpleNamespace(read=Mock(side_effect=clearance))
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
    engine._scene = SimpleNamespace(confirm_pickup_source=lambda object_id, revision: True)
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


def test_preview_reuses_paired_apple_geometry_and_skips_grasp_that_cannot_close(monkeypatch):
    from openyam_coordinator_agentic import task_workflow

    engine, _, attempted = preview_reproposal_fixture(None, chosen=0)
    frozen = engine._observed_geometry("apple", 1)
    engine._observed_geometry = Mock(return_value=frozen)
    engine._scene.get_live_pickup_snapshot = Mock(side_effect=AssertionError("Preview reran live scan"))
    engine._checked_geometry = lambda cloud, scene: (cloud, scene)
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    monkeypatch.setattr(task_workflow, "fit_apple_shell", lambda *_: shell)

    def batches(cloud, scene, **_):
        assert scene is frozen[1]
        candidates, quality = engine._prepare_candidates(*frozen)
        yield candidates, quality, engine._planning_options(candidates, cloud, scene, quality)

    def bite(pose, measured_shell):
        assert measured_shell is shell
        return pose[0, 3] > .31, .04, .001

    engine._proposal_batches = batches
    engine._grasp_quality = SimpleNamespace(apple_bite=bite)
    engine.prepare_pickup_preview_geometry("apple", 1)
    result = engine.preview_staged_placement(
        "apple", 1, "arm", np.eye(4), None, (.06, .06, .06), label="apple",
    )
    assert result["plan_id"] == "plan-from-second-batch"
    assert attempted == [[.32]]
    engine._scene.get_live_pickup_snapshot.assert_not_called()
    engine._observed_geometry.assert_called_once_with("apple", 1)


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
        warm = pool.submit(engine._apple_preview_geometry, "apple", 1)
        assert entered.wait(2)
        explicit = pool.submit(engine._apple_preview_geometry, "apple", 1)
        release.set()
        assert warm.result(timeout=2) is explicit.result(timeout=2)
    engine._observed_geometry.assert_called_once_with("apple", 1)
    engine._scene.confirm_pickup_source = lambda *_: False
    with pytest.raises(ValueError, match="observation changed"):
        engine._apple_preview_geometry("apple", 1)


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
    assert attempted == [[0.30], [0.32]]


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
        native_destination=np.eye(4), attempt_id=None, task_id="task",
    )
    check = Mock(side_effect=TimeoutError if timed_out else None)
    engine._placement_preview = SimpleNamespace(ar_check_pick_from_contact=check)
    nominal = PoseStamped(frame_id="world")
    measured = PoseStamped(frame_id="world", position=[drift, 0, 0])
    result = engine._check_attained_pick_path(nominal, measured, "arm")
    if drift < .003 and prechecked:
        check.assert_not_called()
    else:
        check.assert_called_once()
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
    engine.config.pregrasp_fallback_offset_m = .06
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    monkeypatch.setattr(pick_and_place_module, "fit_apple_shell", lambda *_: shell)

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

    engine._grasp_quality = SimpleNamespace(apple_candidates=Mock(side_effect=fitted))
    result = engine._pick_once("apple", "arm")

    assert engine._pickup_geometry.call_count == (1 if mode == "replaced" else 2)
    assert engine._grasp_quality.apple_candidates.call_count == (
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
    assert steps == (
        [("approach", .30), ("retreat", .30), ("approach", .32), ("retreat", .32)]
        if retreat_clear else [("approach", .30), ("retreat", .30)]
    )
    assert len(proposals) == (2 if retreat_clear else 1)
    assert checked == ([(.30, .06), (.32, .06)] if retreat_clear else [(.30, .06)])


@pytest.mark.parametrize("mode", [
    "drift", "usable_drift", "settle_failed", "retired", "empty", "padded_fit", "loaded_lift",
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
        assert mode in {"usable_drift", "empty", "padded_fit", "loaded_lift"}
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
        monkeypatch.setattr(pick_and_place_module, "fit_apple_shell", lambda *_: shell)
        engine.config.pregrasp_fallback_offset_m = .06
        engine._grasp_quality.apple_bite = lambda pose, _: (pose[0, 3] == .30, .043, .01432)
        engine._correct_apple_contact = Mock(
            side_effect=lambda _obj, attained, *_args, **kwargs: (
                attained, kwargs["original_failure"]
            ),
        )

        def prepare_apple(cloud, scene, **kwargs):
            candidates, report = engine._prepare_candidates(cloud, scene, **kwargs)
            report["rejected"] = {}
            report["retained"][0]["checked_standoff"] = .06
            return candidates, report

        engine._grasp_quality.apple_candidates = prepare_apple
    if mode == "retired":
        engine._command_and_settle = lambda *_: pytest.fail("Retired task dispatched closure")
    else:
        engine._close_stationary_and_verify = close
    result = engine._pick_once("apple", "arm")
    if mode == "padded_fit":
        engine._correct_apple_contact.assert_called_once()
    assert not engine._holding_object
    if mode == "drift":
        assert result.error_code == "CONTACT_NOT_SUPPORTED"
        assert settled == [.30, .32]
        assert checks == [.306, .326]
        assert retreats == [.306, .326]
        assert len(proposals) == 2
    elif mode == "loaded_lift":
        assert result.error_code == "CANCELLED"
        assert engine._check_attained_pick_path.call_count == 2
        assert settled == [.30, .32]
        assert closed == [.326]
        assert retreats == [.306]
        engine._return_home.assert_called_once_with("arm", settle_for_scan=True)
    elif mode in {"usable_drift", "empty", "padded_fit"}:
        assert result.error_code == (
            "GRASP_VERIFICATION_FAILED" if mode == "empty" else "CANCELLED"
        )
        assert settled == [.30]
        assert checks == [.306]
        assert closed == [.306]
        assert not retreats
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
        ("revision_changed", "PERCEPTION_FAILED", 2),
        ("cached_depth", "STALE_OBSERVATION", 2),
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
        assert target.position.to_list() == pytest.approx([.3, 0, .04])
        events.append("retreat")
        if mode == "blocked_retreat":
            return WorkflowOutcome.fail("PLANNING_FAILED", "Retreat blocked")

    def wait(duration):
        events.append("wait")
        clock.now += duration

    clock.time = lambda: clock.now
    clock.sleep = wait
    monkeypatch.setattr(pick_and_place_module, "time", clock)
    monkeypatch.setattr(task_workflow, "time", clock)
    engine._task_current = lambda: mode != "retired" or clock.now == 100.
    engine._scene.get_live_pickup_snapshot = read_snapshot
    engine._pick_once = pick
    engine._servo = retreat
    engine._fresh_group_pose = lambda _: grasp
    def detect(object_id, revision, catalog_revision, after_ts):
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
            *first_pick, "retreat", "wait", ("detect", 4),
            ("depth", "apple", 5), ("pick", "apple", "arm"), "retreat", "wait", ("detect", 5),
            ("depth", "apple", 6), ("pick", "apple", "arm"),
        ]
    else:
        assert events[:4] == [*first_pick, "retreat", "wait"]
        assert events[4:] == {
            "unchanged": [("detect", 4), ("depth", "apple", 5), ("pick", "apple", "arm")],
            "revision_changed": [("detect", 4), ("depth", "apple", 5)],
            "cached_depth": [("detect", 4), ("depth", "apple", 5)],
            "retired": [],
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
        ("budget", "HOLD_LOST", 2),
        ("uncertain", "HOLD_VERIFICATION_FAILED", 1),
        ("retired", "CANCELLED", 1),
        ("no_pose", "RETRY_BACKOFF_FAILED", 1),
        ("short_lift", None, 2),
        ("planning", None, 2),
        ("released_close", None, 2),
        ("recovered_lift", None, 2),
    ],
)
def test_lost_lift_redetects_the_source_after_empty_feedback(monkeypatch, mode, expected, attempts):
    from unittest.mock import Mock

    from openyam_coordinator_agentic import task_workflow
    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent, rigid_matrix
    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    destination = rigid_matrix(np.eye(4))
    intent = AcceptedIntent(
        "task", 1, "actor", "arm", "epoch", "apple", 7, 1, "map", "odom",
        destination, destination, (.07, .07, .07),
    )
    engine._accepted_intent = intent
    new_center = (.025, 0, 0) if mode == "moved" else (0, 0, 0)
    engine.config.max_pick_attempts = 2
    engine.config.retry_frame_settle_s = .5
    engine.config.lift_distance_m = .10
    clock = SimpleNamespace(now=100.0)
    clock.time = lambda: clock.now
    clock.sleep = lambda duration: setattr(clock, "now", clock.now + duration)
    monkeypatch.setattr(task_workflow, "time", clock)
    engine._task_current = lambda: mode != "retired" or clock.now == 100
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    engine._back_off_after_failed_grasp = Mock(side_effect=AssertionError("Unsafe reversal from lift"))
    engine._return_home = Mock()
    engine._return_home.return_value = None
    engine._release_failed_close_at_contact = Mock(return_value=None)
    engine._recover_unverified_lift = Mock(return_value=None)
    engine._scene = SimpleNamespace(
        redetect_pickup_source=Mock(return_value=(
            None if mode == "missing" else {"revision": 8, "center": new_center, "size": (.07,) * 3}
        )),
    )
    engine._scene_presentation = SimpleNamespace(ar_publish_observed_scene=Mock())
    failed = WorkflowOutcome.fail("HOLD_VERIFICATION_FAILED", "Lift hold failed")
    engine._held_context = None
    contact = PoseStamped(frame_id="world")
    engine._servo = Mock(return_value=None)
    lifted = PoseStamped(frame_id="world", position=[0, 0, .02 if mode == "short_lift" else .08])
    engine._fresh_group_pose = Mock(return_value=(
        None if mode == "no_pose" else contact if mode in {"empty", "released_close"} else lifted
    ))
    if mode == "empty":
        failed = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Empty close")
        failed.metadata["verified_empty_close"] = True
    elif mode == "released_close":
        failed = WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", "Closure did not settle")
    elif mode == "planning":
        failed = WorkflowOutcome.fail("PLANNING_FAILED", "No reachable loaded path")

    def pick(object_id, group):
        assert (object_id, group) == ("apple", "arm")
        engine._pickup_catalog_revision = 11
        if mode in {"budget", "uncertain"} or engine._pick_once.call_count == 1:
            engine._last_grasp_leg = (contact, contact, group)
            if mode == "recovered_lift":
                engine._held_context = object()
            return failed
        return WorkflowOutcome.ok("Lift verified")

    engine._pick_once = Mock(side_effect=pick)
    engine._clear_payload_if_jaws_fully_closed = Mock(
        return_value=mode not in {"uncertain", "recovered_lift"},
    )

    result = engine._pick_accepted_source(intent)

    assert result.error_code == expected
    assert result.metadata["grasp_attempts"] == attempts
    assert engine._pick_once.call_count == attempts
    engine._back_off_after_failed_grasp.assert_not_called()
    if mode == "planning":
        engine._return_home.assert_called_once_with("arm", settle_for_scan=True)
    else:
        engine._return_home.assert_not_called()
    if mode in {"retired", "uncertain", "no_pose"}:
        engine._scene.redetect_pickup_source.assert_not_called()
    else:
        engine._scene.redetect_pickup_source.assert_called_once_with(
            "apple", 7, None if mode in {"empty", "planning", "released_close"} else 11, 100.0,
        )
    assert engine._scene_presentation.ar_publish_observed_scene.call_count == (
        1 if attempts == 2 else 0
    )
    if mode in {"empty", "short_lift", "released_close"}:
        engine._servo.assert_called_once()
        start, end, group = engine._servo.call_args.args
        assert start is (lifted if mode == "short_lift" else contact) and group == "arm"
        assert end.position.z == pytest.approx(.04)
    else:
        engine._servo.assert_not_called()
    if attempts == 2:
        assert engine._accepted_intent.observation_revision == 8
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
    engine._observation_failure = lambda _: stopped if retired else None
    engine._gripper_group = lambda group: group
    engine._open_gripper = lambda *_: None
    engine._failed_grasps = []
    checked, planned, dispatched = [], [], []

    def check(_planner, path):
        nonlocal retired
        assert path.lift.z == pytest.approx(.1)
        assert path.place.x == pytest.approx(path.grasp.x + .05)
        checked.append(path.grasp.x)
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
        assert result.metadata["reset_completed"]
        engine._return_home.assert_called_once_with("arm", settle_for_scan=True)
        assert result.message == "No reachable loaded lift path"
        assert result.metadata["planner_reason"] == "IK failed: loaded lift"
        assert not planned and not dispatched
        return
    assert result is stopped
    if case == "retired":
        assert checked == [.30]
        assert not planned and not dispatched
        return
    assert len(proposals) == 2
    assert checked == [.30, .32]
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


def test_failed_place_reconciles_attachment_after_checked_reset():
    from time import time
    from unittest.mock import Mock

    from openyam_coordinator_agentic.outcomes import WorkflowOutcome

    engine, _, _ = preview_reproposal_fixture(None)
    engine.config.grasp_verification = SimpleNamespace(closed_position=0.0, settle_tolerance=.005)
    engine.config.max_joint_state_age_s = .5
    engine._held_context = SimpleNamespace(state="held")
    engine._holding_object = True
    engine._accepted_intent = SimpleNamespace(task_id="task", group_id="arm")
    engine._task_presentation = Mock()
    engine._task_current = lambda: True
    engine._return_home = Mock(return_value=None)
    engine._manipulation = SimpleNamespace(
        effect_uncertain=False,
        current=lambda: True,
        command=Mock(),
        read=lambda _: (time(), .002),
    )

    result, held = engine._task_failure(WorkflowOutcome.fail("EXECUTION_FAILED", "Release pose"))

    engine._return_home.assert_called_once_with("arm", settle_for_scan=True)
    engine._manipulation.command.assert_called_once_with("set_payload", payload=None)
    engine._task_presentation.ar_record_held_object.assert_called_once_with("task", None)
    assert held is None and result.metadata["payload_lost_during_recovery"]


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
    pregrasp = PoseStamped(frame_id="world", position=[.3, 0, .10])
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
    engine._fresh_group_pose = Mock(side_effect=[lifted, contact])
    motion_failure = WorkflowOutcome.fail("PLANNING_FAILED", "Obstruction") if lowering_blocked else None
    engine._servo = Mock(return_value=motion_failure)
    engine._open_gripper = Mock(return_value=None)
    engine._manipulation = Mock()
    engine._task_presentation = Mock()
    engine._retreat_after_release = Mock(return_value=None)
    engine._return_home = Mock(return_value=None)

    failure = engine._recover_unverified_lift("arm")

    engine._servo.assert_called_once_with(lifted, contact, "arm")
    assert failure is motion_failure
    if lowering_blocked:
        engine._open_gripper.assert_not_called()
        engine._manipulation.command.assert_not_called()
        assert engine._held_context is not None
    else:
        engine._open_gripper.assert_called_once_with("arm", "at the original supported contact")
        engine._retreat_after_release.assert_called_once_with(contact, pregrasp, "arm", "placed:apple")
        engine._return_home.assert_called_once_with("arm", settle_for_scan=True)
        assert engine._held_context is None
