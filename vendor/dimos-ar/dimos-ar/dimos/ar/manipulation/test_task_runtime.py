"""Macro-task authority is retained across native legs and slow RPCs."""

from dataclasses import replace
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dimos.ar.manipulation.operation import (
    EndpointSamplesUnavailableError,
    NativeAdmission,
    OperationOutcome,
)
from dimos.ar.manipulation.task import TaskContext
from test_support.manipulation import command, runtime


def task_context():
    return TaskContext("task", 7, "a", "arm", "epoch", time.monotonic() + 10)


def task_runtime():
    value = runtime()
    value.adapter.module = SimpleNamespace(_control_coordinator=Mock())
    return value


def test_task_blocks_manual_commands_from_same_actor_between_legs():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    with pytest.raises(ValueError, match="trusted task"):
        command(value, "acquire")
    assert value.tasks.current == context
    value.retire_task(context)
    assert command(value, "acquire")["status"] == "acquired"


def test_task_context_refresh_uses_authoritative_heartbeat_deadline():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    stale = replace(context, deadline=time.monotonic() - 1)
    assert value.task_read(stale, "task_context", {}) == context
    value.retire_task(context)
    with pytest.raises(ValueError, match="retired"):
        value.task_read(stale, "task_context", {})


def test_completed_endpoint_window_matches_operation_task_and_group():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    sample = object()
    history = value.adapter.module.measured_group_samples = Mock(return_value=[(sample, object())])
    value.operation.outcome = OperationOutcome(
        "reset", "completed", "motion", endpoint_hold_wall_since=time.time() - .25,
        task_id=context.task_id, task_generation=context.task_generation, group=context.group_id,
    )
    assert value.task_read(context, "completed_endpoint_samples", {"operation_id": "other"}) == []
    assert value.task_read(context, "completed_endpoint_samples", {"operation_id": "reset"}) == [sample]
    assert history.call_args.args[0] == context.group_id
    value.operation.outcome = replace(value.operation.outcome, task_generation=0)
    assert value.task_read(context, "completed_endpoint_samples", {"operation_id": "reset"}) == []
    history.assert_called_once()


def test_jaw_history_requires_same_live_task_before_and_after_read():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    group = object()
    value.fresh = Mock()
    value.adapter.module._resolve_gripper_group = Mock(return_value=group)
    history = Mock(return_value=[(1.0, .61)])
    value.adapter.module._get_group_gripper_measurements_since = history
    assert value.task_read(context, "gripper_measurements_since", {"after_ts": .9}) == [
        (1.0, .61),
    ]
    history.assert_called_once_with(group, .9)
    value.adapter.module._resolve_gripper_group.assert_called_once_with("arm")

    def retire_during_read(*args):
        value.tasks.retire(context)
        return history.return_value

    history.side_effect = retire_during_read
    with pytest.raises(ValueError, match="retired"):
        value.task_read(context, "gripper_measurements_since", {"after_ts": .9})
    history.reset_mock()
    with pytest.raises(ValueError, match="retired"):
        value.task_read(context, "gripper_measurements_since", {"after_ts": .9})
    history.assert_not_called()
    value.adapter.module._control_coordinator.assert_not_called()


def test_endpoint_samples_require_same_live_task_before_and_after_native_read():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    value._control_epoch = context.control_epoch
    value._control_deadline = context.deadline
    value.operation.plan = {"task_id": context.task_id, "task_generation": context.task_generation}
    value.operation.begin("move", "executing")
    measured = Mock(return_value=[("joint-state", "pose")])
    value.adapter.module.measured_group_samples = measured
    generation = value.session.generation

    with pytest.raises(EndpointSamplesUnavailableError, match="task ownership unavailable"):
        value._owned_endpoint_samples(generation, "other", "arm", 0.0)
    with pytest.raises(EndpointSamplesUnavailableError, match="task ownership unavailable"):
        value._owned_endpoint_samples(generation, "move", "other", 0.0)
    measured.assert_not_called()
    assert value._owned_endpoint_samples(generation, "move", "arm", 0.0) == measured.return_value

    def retire_during_read(*args):
        value.tasks.retire(context)
        return measured.return_value

    measured.side_effect = retire_during_read
    with pytest.raises(EndpointSamplesUnavailableError, match="task retired during history read"):
        value._owned_endpoint_samples(generation, "move", "arm", 0.0)


@pytest.mark.parametrize(("position", "advancing", "expected"), [
    (0.002, True, True), (.132, True, False), (.002, False, False),
])
def test_resume_detaches_only_a_confirmed_empty_payload(position, advancing, expected):
    value = task_runtime()
    value.adapter.payload = SimpleNamespace(object_id="apple", revision=2)
    value.adapter.replace_payload = Mock()
    cached = time.time()
    value.fresh_gripper = Mock(side_effect=lambda _group: (
        time.time() if advancing else cached, position
    ))
    assert value.reconcile_empty_payload("arm", "apple", 2) is expected
    if expected:
        value.adapter.replace_payload.assert_called_once_with(None)
    else:
        value.adapter.replace_payload.assert_not_called()


@pytest.mark.parametrize("mode", ["resting", "stale", "away", "overlap", "moving_jaws"])
def test_resting_scene_after_reset_reconciles_partial_jaw_opening(mode):
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.sensor_msgs.JointState import JointState

    value = task_runtime()
    value.adapter.payload = SimpleNamespace(object_id="apple", revision=2)
    value.adapter.replace_payload = Mock()
    now = time.time()
    value._last_reset = ("arm", now - 1.0, {"joint": 0.0})
    value.fresh = Mock(return_value=SimpleNamespace(
        joints=JointState(name=["joint"], position=[0.5 if mode == "away" else 0.0]),
        end_effector_pose=PoseStamped(frame_id="base"),
    ))
    samples = iter([0.67, 0.4, 0.8] * 30 if mode == "moving_jaws" else [0.67] * 30)
    value.fresh_gripper = Mock(side_effect=lambda _group: (time.time(), next(samples)))
    resting = {
        "timestamp": now - 2.0 if mode == "stale" else now - 0.1,
        "position": (0.0 if mode == "overlap" else 0.22, 0.0, 0.0),
        "offset": (0.0, 0.0, 0.0),
        "observed_size": (0.07, 0.07, 0.07),
        "attached_size": (0.07, 0.07, 0.07),
    }

    assert value.reconcile_empty_payload("arm", "apple", 2, resting) is (mode == "resting")
    if mode == "resting":
        value.adapter.replace_payload.assert_called_once_with(None)
    else:
        value.adapter.replace_payload.assert_not_called()


def test_native_slot_stays_occupied_when_task_stopped_before_rpc_returns():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    pending = NativeAdmission("task_gripper", 9)
    value._pending_native = pending
    value.emergency_stop()
    assert value.tasks.current is None
    assert value._pending_native == pending
    value.adapter.module._control_coordinator.task_retire.assert_called_once_with()


@pytest.mark.parametrize("trigger", ["retire", "lease_expired"])
def test_uncertain_task_motion_uses_stop_fence_instead_of_terminal_completion(monkeypatch, trigger):
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    value.operation.plan = {"task_id": context.task_id, "duration": 1.0}
    value.operation.begin("move", "executing")
    value.adapter.get_state.return_value.execution_status.name = "UNCERTAIN"
    value.adapter.cancel.return_value.status.name = "UNCERTAIN"
    value.advance()
    assert value.operation.id == "move"
    assert value.operation.outcome is None
    value.adapter.cancel.assert_not_called()
    if trigger == "retire":
        value.retire_task(context)
    else:
        monkeypatch.setattr(time, "monotonic", lambda: context.deadline + 1)
        value.check_control_lease()
    assert value.operation.id is None
    assert value.tasks.current is None
    assert value.session.stopped
    assert not value.session.stop_confirmed
    value.adapter.set_estop.assert_called_once_with(True)


def test_changed_attachment_context_rejects_exact_plan_before_dispatch():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    value.adapter.scene_snapshot = Mock(return_value=b"unchanged scene")
    value.adapter.payload = SimpleNamespace(revision=1)
    value.operation.plan = {
        "plan_id": "p",
        "task_id": context.task_id,
        "task_generation": context.task_generation,
        **value.plan_context(),
    }
    value.adapter.payload = SimpleNamespace(revision=2)

    result = value.task_command(context, "execute_retained_plan", {"plan_id": "p"})

    assert result == {"status": "rejected", "message": "Task plan context changed"}
    assert value.operation.id is None
    value.adapter.execute.assert_not_called()


def test_runtime_retains_the_worker_transit_checked_for_insertion():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    checked = object()
    value.adapter._plan = Mock(return_value=checked)
    value.adapter.payload = None
    value.adapter.scene_snapshot = Mock(return_value=b"scene")
    value.plan_preview = Mock(return_value={"status": "planned", "plan_id": "checked"})
    pregrasp = {"position": [0.2, 0.1, 0.3], "orientation": [0, 0, 0, 1]}
    grasp = {**pregrasp, "position": [0.2, 0.1, 0.24]}

    result = value.task_command(context, "plan_grasp_transit", {"pregrasp": pregrasp, "grasp": grasp})

    action, target = value.adapter._plan.call_args.args
    assert action == "plan_grasp_transit"
    assert target.position.to_list() == pregrasp["position"]
    assert value.adapter._plan.call_args.kwargs["grasp"].position.to_list() == grasp["position"]
    value.plan_preview.assert_called_once_with(context.group_id, checked, None)
    assert value.operation.plan is result
    assert result["task_id"] == context.task_id
    assert result["task_generation"] == context.task_generation
    value.adapter.execute.assert_not_called()


@pytest.mark.parametrize("renewed", [True, False])
def test_slow_payload_plan_requires_the_current_reservation(monkeypatch, renewed):
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    value.adapter.payload = None
    value.adapter.scene_snapshot = Mock(return_value=b"scene")
    value.plan_preview = Mock(return_value={"status": "planned", "plan_id": "lift"})

    def plan(*_args, **_kwargs):
        if renewed:
            assert value.heartbeat_task(replace(context, deadline=context.deadline + 5))
        monkeypatch.setattr(time, "monotonic", lambda: context.deadline + 1)
        return object()

    value.adapter._plan = plan
    target = {"position": [0.2, 0.1, 0.3], "orientation": [0, 0, 0, 1]}
    if renewed:
        result = value.task_command(context, "plan_absolute_cartesian", target)
        assert result["plan_id"] == "lift"
    else:
        with pytest.raises(ValueError, match="retired"):
            value.task_command(context, "plan_absolute_cartesian", target)
        value.plan_preview.assert_not_called()
    value.adapter.execute.assert_not_called()


def test_release_keeps_strict_scene_and_scopes_finger_contact_to_exact_retreat(monkeypatch):
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    contacts = ("actual_left", "actual_right")
    monkeypatch.setattr(
        "dimos.ar.manipulation.runtime.split_finger_sweeps", lambda model: (model, contacts)
    )
    obstacle = Obstacle("placed:apple", ObstacleType.BOX, PoseStamped(),
                        dimensions=(0.06, 0.06, 0.06))
    monitor = value.adapter.module._world_monitor = Mock()
    value.adapter.payload = SimpleNamespace(object_id="apple")
    value.adapter.replace_payload = Mock()
    value.task_command(context, "release_payload", {
        "obstacle": obstacle, "scoped_finger_retreat": True,
    })
    registered = monitor.add_obstacle.call_args.args[0]
    assert registered.name == "placed:apple" and registered.touch_links == ()
    with pytest.raises(ValueError, match="contact permit"):
        value.task_command(context, "plan_retreat_after_release", {"obstacle": "placed:other"})

    value.adapter._plan = Mock(side_effect=ValueError("Obstacle blocks retreat"))
    target = {"obstacle": "placed:apple", "position": [0, 0, 0], "orientation": [0, 0, 0, 1]}
    with pytest.raises(ValueError, match="Obstacle blocks retreat"):
        value.task_command(context, "plan_retreat_after_release", target)

    assert value.adapter._plan.call_args.kwargs["retreat_contact"] == ("placed:apple", contacts)
    monitor.remove_obstacle.assert_not_called()
    with pytest.raises(ValueError, match="contact permit"):
        value.task_command(context, "plan_retreat_after_release", target)


@pytest.mark.parametrize("prefer_extended,direct_planned", [(False, False), (True, False), (True, True)])
def test_measured_retreat_has_one_extension_on_the_original_escape_line(
    monkeypatch, prefer_extended, direct_planned,
):
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    contacts = ("actual_left", "actual_right")
    monkeypatch.setattr(
        "dimos.ar.manipulation.runtime.split_finger_sweeps", lambda model: (model, contacts)
    )
    obstacle = Obstacle("placed:apple", ObstacleType.BOX, PoseStamped(),
                        dimensions=(0.06, 0.06, 0.06))
    value.adapter.module._world_monitor = Mock()
    value.adapter.payload = SimpleNamespace(object_id="apple")
    value.adapter.replace_payload = Mock()
    value.task_command(context, "release_payload", {
        "obstacle": obstacle, "scoped_finger_retreat": True,
    })

    value.adapter.scene_snapshot = Mock(return_value=b"unscoped-scene")
    plans = [SimpleNamespace(succeeded=True)]
    if prefer_extended and not direct_planned:
        plans.insert(0, SimpleNamespace(succeeded=False))
    value.adapter._plan = Mock(side_effect=[*plans, SimpleNamespace(succeeded=True)])
    value.plan_preview = Mock(return_value={"plan_id": "retreat"})
    target = {"obstacle": "placed:apple", "position": [0, 0, 0.10], "orientation": [0, 0, 0, 1]}
    result = value.task_command(context, "plan_retreat_after_release", {
        **target, "prefer_extended_retreat": prefer_extended,
    })
    assert result["plan_id"] == "retreat"
    assert result.get("used_retreat_extension", False) is direct_planned
    expected_z = [.125] if direct_planned else ([.125, .10] if prefer_extended else [.10])
    assert [call.args[1].z for call in value.adapter._plan.call_args_list] == pytest.approx(expected_z)
    worker = value.adapter._get_worker = Mock()
    worker.return_value.call.return_value = False
    assert not value.task_read(context, "full_scene_clear_at_feedback", {})
    worker.assert_called_once_with(advisory=False)
    assert worker.return_value.call.call_args.kwargs == {"scene": b"unscoped-scene"}
    assert worker.return_value.call.call_args.args[0] == "check_configuration"
    with pytest.raises(ValueError, match="contact permit"):
        value.task_command(context, "plan_retreat_after_release", target)

    continuation = {
        **target, "position": [5, 0, 0.1], "retreat_extension": True,
    }
    if direct_planned:
        with pytest.raises(ValueError, match="contact permit"):
            value.task_command(context, "plan_retreat_after_release", continuation)
        return
    value.task_command(context, "plan_retreat_after_release", continuation)
    assert value.adapter._plan.call_args.kwargs["retreat_contact"] == ("placed:apple", contacts)
    pose = value.adapter._plan.call_args.args[1]
    assert pose.position.to_list() == pytest.approx([0, 0, .125])
    with pytest.raises(ValueError, match="contact permit"):
        value.task_command(context, "plan_retreat_after_release", continuation)


def test_fresh_agent_mode_place_plans_without_manual_arm_control():
    from openyam_coordinator_agentic.task_workflow import WorkflowGateway

    from dimos.ar.replication.interaction import InteractionCoordinator
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    interaction = InteractionCoordinator()
    interaction.confirm_native_mode("agent")
    assert interaction.mode == "agent"
    assert value.started
    assert value.session.owner is None
    assert value.session.group_id is None
    assert value.session.token is None
    assert not value.session.stopped
    context = task_context()
    value.reserve_task(context)
    value.adapter.payload = None
    value.adapter.scene_snapshot = Mock(return_value=b"scene")
    value.adapter.plan_to_poses = Mock(
        return_value=SimpleNamespace(
            succeeded=True,
            plan=SimpleNamespace(
                plan_id="exact",
                trajectory=SimpleNamespace(
                    joint_names=["joint"],
                    duration=1.0,
                    points=[
                        SimpleNamespace(time_from_start=0.0, positions=[0.0]),
                        SimpleNamespace(time_from_start=1.0, positions=[0.2]),
                    ],
                ),
            ),
        )
    )
    endpoint = SimpleNamespace(ar_task_read=value.task_read, ar_task_command=value.task_command)
    gateway = WorkflowGateway(endpoint, context, Mock())
    result = gateway.plan_to_poses({"arm": PoseStamped()})
    assert result.succeeded, result.message
    assert value.adapter.plan_to_poses.call_args.kwargs["speed_scale"] == 1.0
    plan = gateway._plan
    assert plan["plan_id"] == "exact"
    assert plan["joint_names"] == ["joint"]
    assert plan["duration"] == 1.0
    assert plan["trajectory"] == [
        {"time": 0.0, "positions": [0.0]},
        {"time": 1.0, "positions": [0.2]},
    ]
    assert isinstance(plan["scene_revision"], int)
    assert 0 <= plan["scene_revision"] <= 2**53 - 1
    assert plan["attachment_revision"] == 0


def _priority_runtime():
    value = task_runtime()
    value.adapter.module.priority_reset = True
    value.adapter.ready = True
    value.adapter.feedback.ts = 0.0
    value.adapter.list_planning_groups = Mock(return_value=[SimpleNamespace(id="arm")])
    value.adapter.scene_snapshot = Mock(return_value=b"scene")
    value.fresh_gripper = Mock(side_effect=lambda group: (time.time(), .98))
    value.adapter.get_state().groups["arm"].joints.position = [0.2]
    value._wait_for_reset_stop = Mock()
    return value


def test_priority_reset_retires_task_and_survives_disconnect(monkeypatch):
    import threading

    value = _priority_runtime()
    context = task_context()
    value.reserve_task(context)
    value.operation.begin("old", "executing")
    old_generation = value.session.generation
    entered = threading.Event()
    release = threading.Event()
    base = value.adapter.module._control_coordinator
    finish = Mock(return_value={"status": "completed"})
    monkeypatch.setattr(value.zero, "run", finish)

    def prepare(actor, group, epoch, reset, *, speed_scale):
        assert group == "arm"
        assert speed_scale == .5
        assert value.tasks.current is None
        assert actor.startswith("reset:")
        base.task_retire.assert_called_once_with()
        value.adapter.cancel.assert_called_once()
        entered.set()
        assert release.wait(2)
        return reset()

    value.adapter.module.prepare_routine_zero = Mock(side_effect=AssertionError("routine set-down on commanded Reset"))
    value.adapter.module.prepare_commanded_zero = prepare
    accepted = command(value, "reset_joints")
    assert accepted["status"] == "accepted"
    worker = value._return_thread
    assert entered.wait(1)
    value.disconnect("a")
    value._control_deadline = time.monotonic() - 1
    value.check_control_lease()
    value.adapter.set_estop.assert_not_called()
    repeated = command(value, "reset_joints", client="reconnected")
    assert repeated["operation_id"] == accepted["operation_id"]
    assert repeated["reset_operation"]["stage"] == "recover"
    with pytest.raises(ValueError, match="retired"):
        value.task_command(context, "set_gripper_position", {"value": 1})
    delayed = Mock()
    with pytest.raises(ValueError, match="retired"):
        value.dispatch_motion(old_generation, delayed)
    delayed.assert_not_called()
    release.set()
    worker.join(2)
    assert value.snapshot()["reset_operation"] == {
        "id": accepted["operation_id"], "stage": "completed",
        "group_id": "arm", "reason": None,
    }


def test_priority_reset_waits_for_inflight_dispatch_before_controlled_stop():
    import threading

    value = _priority_runtime()
    value.reserve_task(task_context())
    generation = value.session.generation
    entered = threading.Event()
    dispatched = threading.Event()
    retiring = threading.Event()
    events = []
    value.adapter.module._control_coordinator.task_retire.side_effect = lambda *_: retiring.set()
    value.adapter.cancel.side_effect = lambda: (
        events.append("controlled stop") or SimpleNamespace(status=SimpleNamespace(name="ABORTED"))
    )
    value.adapter.module.prepare_routine_zero = Mock(return_value={"status": "completed"})

    def in_flight():
        entered.set()
        if dispatched.wait(2):
            events.append("first effect returned")

    effect = threading.Thread(target=lambda: value.dispatch_motion(generation, in_flight))
    effect.start()
    try:
        assert entered.wait(1)
        accepted = command(value, "reset_joints")
        assert accepted["status"] == "accepted"
        worker = value._return_thread
        assert not retiring.is_set()
        value.adapter.cancel.assert_not_called()
        assert value.tasks.current is None
    finally:
        dispatched.set()
        effect.join(2)
    worker.join(2)
    assert retiring.is_set()
    assert events == ["first effect returned", "controlled stop"]
    assert value.snapshot()["reset_operation"]["stage"] == "completed"
    delayed = Mock()
    with pytest.raises(ValueError, match="retired"):
        value.dispatch_motion(generation, delayed)
    delayed.assert_not_called()


def test_priority_reset_fences_jaw_command_after_admission_before_native_dispatch():
    import threading

    value = _priority_runtime()
    context = task_context()
    value.reserve_task(context)
    recovering = threading.Event()
    release = threading.Event()

    def prepare(*args, **kwargs):
        recovering.set()
        assert release.wait(2)
        return {"status": "completed"}

    def resolve_group(group):
        assert command(value, "reset_joints")["status"] == "accepted"
        assert recovering.wait(1)
        return group

    value.adapter.module.prepare_routine_zero = prepare
    value.adapter.module._resolve_gripper_group = resolve_group
    value.adapter.module._group_gripper_task = Mock(return_value="gripper")
    try:
        result = value.task_command(context, "set_gripper_position", {"value": 1.0})
        worker = value._return_thread
        assert result["status"] == "rejected"
        assert result["code"] == "retired"
        value.adapter.module._control_coordinator.task_gripper.assert_not_called()
    finally:
        release.set()
    worker.join(2)
    assert value.snapshot()["reset_operation"]["stage"] == "completed"


@pytest.mark.parametrize("change", ["scene", "start"])
def test_prepared_release_rejects_jaw_dispatch_after_evidence_changes(monkeypatch, change):
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    joints = value.adapter.get_state().groups["arm"].joints
    joints.name, joints.position = ["joint"], [.2]
    value.adapter.payload = SimpleNamespace(object_id="held", revision=3)
    value.adapter.scene_snapshot = Mock(return_value=b"checked")
    monkeypatch.setattr(
        "dimos.ar.manipulation.runtime.split_finger_sweeps",
        lambda model: (model, ("fingers",)),
    )
    obstacle = Obstacle("placed:held", ObstacleType.BOX, PoseStamped(),
                        dimensions=(.06, .06, .06))
    value.task_command(context, "prepare_payload_release", {"obstacle": obstacle})
    def resolve_group(group):
        if change == "scene":
            value.adapter.scene_snapshot.return_value = b"changed"
        else:
            joints.position = [.3]
        return group

    value.adapter.module._resolve_gripper_group = resolve_group
    value.adapter.module._group_gripper_task = Mock(return_value="gripper")
    result = value.task_command(context, "set_gripper_position", {"value": 1.0})

    assert result["status"] == "rejected"
    assert result["code"] == f"release_{change}_changed"
    value.adapter.module._control_coordinator.task_gripper.assert_not_called()
    assert value.adapter.payload.object_id == "held"


def test_priority_reset_preserves_release_contact_after_retirement(monkeypatch):
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = _priority_runtime()
    context = task_context()
    value.reserve_task(context)
    joints = value.adapter.get_state().groups["arm"].joints
    joints.name, joints.position = ["joint"], [.2]
    value.adapter.payload = SimpleNamespace(object_id="held", revision=3)
    value.adapter.module._world_monitor = Mock()
    value.adapter.replace_payload = Mock(
        side_effect=lambda payload: setattr(value.adapter, "payload", payload)
    )
    monkeypatch.setattr(
        "dimos.ar.manipulation.runtime.split_finger_sweeps",
        lambda model: (model, ("fingers",)),
    )
    obstacle = Obstacle("placed:held", ObstacleType.BOX, PoseStamped(),
                        dimensions=(.06, .06, .06))
    value.task_command(context, "prepare_payload_release", {"obstacle": obstacle})
    assert value.adapter.payload is not None
    assert value.task_command(context, "confirm_pending_release", {}) == {"status": "absent"}
    value.adapter.module._world_monitor.add_obstacle.assert_not_called()
    value.adapter.module._resolve_gripper_group = Mock(return_value="arm")
    value.adapter.module._group_gripper_task = Mock(return_value="gripper")
    command_gripper = value.adapter.module._control_coordinator.task_gripper
    command_gripper.side_effect = [False, True]
    assert value.task_command(context, "set_gripper_position", {"value": 1.0}) == {"status": "rejected"}
    assert value.task_command(context, "confirm_pending_release", {}) == {"status": "absent"}
    assert value.task_command(context, "set_gripper_position", {"value": 1.0}) == {"status": "completed"}

    def prepare(actor, group, epoch, reset, *, speed_scale):
        recovery = TaskContext("priority-reset", 0, actor, group, "runtime", time.monotonic() + 10)
        value.reserve_task(recovery)
        try:
            assert value.task_command(recovery, "confirm_pending_release", {}) == {
                "status": "completed", "obstacle": obstacle.name,
            }
            assert value.task_read(recovery, "released_contact", {}) == obstacle.name
            assert value.adapter.payload is None
        finally:
            value.retire_task(recovery)
        return {"status": "completed"}

    value.adapter.module.prepare_routine_zero = prepare
    accepted = command(value, "reset_joints")
    worker = value._return_thread
    worker.join(2)
    assert value.snapshot()["reset_operation"]["stage"] == "completed"
    assert accepted["status"] == "accepted"
    registered = value.adapter.module._world_monitor.add_obstacle.call_args.args[0]
    assert registered.name == obstacle.name
    assert registered.touch_links == ()
    assert value._retreat_contact is not None
    other = replace(context, task_id="other")
    value.reserve_task(other)
    assert value.task_read(other, "released_contact", {}) is None


def test_repeated_priority_reset_retries_unchanged_evidence():
    value = _priority_runtime()
    value.adapter.module.prepare_commanded_zero = Mock(side_effect=[
        ValueError("Gripper did not settle"),
        {"status": "completed"},
    ])
    first = command(value, "reset_joints")
    worker = value._return_thread
    worker.join(2)
    assert value.snapshot()["reset_operation"]["stage"] == "blocked"
    second = command(value, "reset_joints")
    assert second["operation_id"] == first["operation_id"]
    assert second["status"] == "accepted"
    worker = value._return_thread
    if worker is not None:
        worker.join(2)
    assert value.snapshot()["reset_operation"]["stage"] == "completed"
    assert value.adapter.module.prepare_commanded_zero.call_count == 2


@pytest.mark.parametrize("stop", ["operator", "disconnect", "unconfirmed", "protection", "cooling"])
def test_blocked_return_allows_manual_recovery_only_after_confirmed_operator_stop(monkeypatch, stop):
    value = _priority_runtime()
    value.adapter.module.prepare_commanded_zero = (
        lambda actor, group, epoch, reset, *, speed_scale: reset()
    )
    monkeypatch.setattr(value.zero, "run", Mock(side_effect=ValueError("Path collision")))
    first = command(value, "reset_joints")
    worker = value._return_thread
    worker.join(2)
    assert value.snapshot()["reset_operation"]["stage"] == "blocked"
    if stop == "unconfirmed":
        value.adapter.cancel.return_value.status.name = "UNCERTAIN"
    if stop == "protection":
        value.adapter.protection = {"state": "paused", "reason": "Motor temperature"}
    if stop == "cooling":
        value._cooling = True

    if stop == "disconnect":
        value.cancel(None)
    else:
        command(value, "cancel")

    assert value.session.stopped
    if stop != "operator":
        assert value.snapshot()["reset_operation"]["id"] == first["operation_id"]
        return
    assert "reset_operation" not in value.snapshot()
    with pytest.raises(ValueError, match="stopped"):
        command(value, "acquire")
    assert command(value, "resume")["status"] == "resumed"
    assert command(value, "acquire")["status"] == "acquired"


def test_operator_stop_of_inflight_reset_keeps_pending_operation(monkeypatch):
    import threading

    value = _priority_runtime()
    value.adapter.module.prepare_commanded_zero = (
        lambda actor, group, epoch, reset, *, speed_scale: reset()
    )
    executing = threading.Event()
    stopped = threading.Event()

    def zero(*args):
        executing.set()
        assert stopped.wait(2)
        return {"status": "completed"}

    monkeypatch.setattr(value.zero, "run", zero)
    first = command(value, "reset_joints")
    worker = value._return_thread
    try:
        assert executing.wait(1)
        command(value, "cancel")
    finally:
        stopped.set()
        worker.join(2)
    assert value.session.stopped
    assert value.snapshot()["reset_operation"] == {
        "id": first["operation_id"], "stage": "blocked", "group_id": "arm",
        "reason": "Reset waiting for explicit Resume",
    }


def test_priority_reset_waits_for_explicit_resume_and_reuses_operation():
    value = _priority_runtime()
    value.session.latch_stop(confirmed=True)
    value.adapter.module.prepare_routine_zero = Mock(return_value={"status": "completed"})
    first = command(value, "reset_joints")
    value._return_thread.join(2)
    blocked = command(value, "reset_joints")
    assert blocked["operation_id"] == first["operation_id"]
    assert blocked["reset_operation"]["stage"] == "blocked"
    assert blocked["code"] == "stopped"
    value.advance()
    value.adapter.module.prepare_routine_zero.assert_not_called()
    assert command(value, "resume")["status"] == "resumed"
    value.advance()
    worker = value._return_thread
    if worker is not None:
        worker.join(2)
    assert value.snapshot()["reset_operation"]["id"] == first["operation_id"]
    assert value.snapshot()["reset_operation"]["stage"] == "completed"


@pytest.mark.parametrize("stopped", [False, True])
def test_priority_reset_retains_exact_protection_blocker_until_protection_clears(stopped):
    from dimos.ar.manipulation.runtime import PriorityReset

    value = _priority_runtime()
    request = PriorityReset("reset", "arm", .5)
    value._priority_reset = request
    reason = "OpenYAM feedback failed: send buffer full after retries"
    value.adapter.protection = {"state": "fault", "reason": reason, "resumable": False}
    if stopped:
        value.session.latch_stop(confirmed=True)
    value._run_priority_reset(request)
    assert request.stage == "blocked"
    assert request.code == "protection"
    assert request.reason == reason
    value.adapter.cancel.assert_not_called()

    value._start_priority_reset = Mock()
    value.adapter.scene_snapshot.return_value = b"changed"
    value._advance_priority_reset()
    value._start_priority_reset.assert_not_called()

    value.adapter.protection = {"state": "normal"}
    value._advance_priority_reset()
    if stopped:
        value._start_priority_reset.assert_not_called()
        assert command(value, "resume")["status"] == "resumed"
        value._advance_priority_reset()
    value._start_priority_reset.assert_called_once_with(request)


@pytest.mark.parametrize("moving", [False, True])
def test_priority_reset_checks_new_stationary_feedback_after_cancel(monkeypatch, moving):
    import dimos.ar.manipulation.runtime as native
    from dimos.msgs.sensor_msgs.JointState import JointState

    value = task_runtime()
    request = native.PriorityReset("reset", "arm", 0.5)
    value._priority_reset = request
    tick = 0.0
    wall = time.time()

    def advance(delay):
        nonlocal tick
        tick += delay

    def snapshot():
        return SimpleNamespace(
            groups={"arm": SimpleNamespace(joints=JointState(
                ts=wall + tick, name=["joint"], position=[0.1 * tick if moving else 0.2],
                velocity=[0.1 if moving else 0.0],
            ))},
            execution_status=SimpleNamespace(name="ABORTED"),
        )

    monkeypatch.setattr(native, "time", SimpleNamespace(
        monotonic=lambda: tick, time=lambda: wall + tick, sleep=advance,
    ))
    value.adapter.get_state = snapshot
    if moving:
        with pytest.raises(ValueError, match="stationary feedback"):
            value._wait_for_reset_stop(request, wall)
    else:
        value._wait_for_reset_stop(request, wall)
        assert 0.2 < tick < 0.5


def test_retained_withdrawal_start_rejection_keeps_the_same_contact_for_fresh_planning(monkeypatch):
    from dimos.ar.manipulation.protocol import ExecutionNotStartedError
    from dimos.ar.manipulation.runtime import ReleasedContact
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    obstacle = Obstacle("placed:cup", ObstacleType.BOX, PoseStamped(),
                        dimensions=(0.06, 0.06, 0.06))
    value._retreat_contact = ReleasedContact(context, obstacle, ("finger",))
    monkeypatch.setattr(value, "plan_context", dict)
    value.adapter._plan = Mock(return_value=SimpleNamespace(succeeded=True))
    value.plan_preview = Mock(side_effect=[
        {"plan_id": plan, "task_id": context.task_id, "task_generation": context.task_generation}
        for plan in ("checked", "measured")
    ])
    execute = Mock(side_effect=ExecutionNotStartedError("pregrasp_start_changed", "Arm moved"))
    monkeypatch.setattr(value, "execute", execute)
    target = {"obstacle": obstacle.name, "position": [0, 0, 0.06], "orientation": [0, 0, 0, 1]}
    evidence = Mock()

    value.task_command(context, "plan_retreat_after_release", target, checked_transit=evidence)
    assert value.adapter._plan.call_args.kwargs["checked_transit"] is evidence
    reply = value.task_command(context, "execute_retained_plan", {"plan_id": "checked"})
    assert reply["status"] == "rejected" and reply["code"] == "pregrasp_start_changed"
    assert value._retreat_contact.previous_goal is None

    measured = value.task_command(context, "plan_retreat_after_release", target)

    assert measured["plan_id"] == "measured"
    assert "checked_transit" not in value.adapter._plan.call_args.kwargs
    execute.assert_called_once()


def test_pickup_scope_applies_to_one_observed_object_and_only_without_attachment(monkeypatch):
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    links = ("left-sweep", "right-sweep")
    monkeypatch.setattr(
        "dimos.ar.manipulation.runtime.split_finger_sweeps", lambda model: (model, links)
    )
    source = Obstacle("observed:cup", ObstacleType.BOX, PoseStamped(),
                      dimensions=(0.06, 0.06, 0.06))
    value.adapter.payload = None
    value.adapter._plan = Mock(return_value=SimpleNamespace(succeeded=True))
    value.plan_preview = Mock(return_value={"plan_id": "pickup"})
    pose = {"position": [0.2, 0, 0.06], "orientation": [0, 0, 0, 1]}
    value.task_command(context, "plan_grasp_transit", {"pregrasp": pose, "grasp": pose},
                       pickup_geometry=source)

    assert value.adapter._plan.call_args.kwargs["retreat_contact"] == (source.name, links)
    assert value.adapter._plan.call_args.kwargs["retreat_geometry"] is source

    value.adapter.payload = SimpleNamespace(object_id="cup")
    with pytest.raises(ValueError, match="unladen selected observation"):
        value.task_command(context, "plan_absolute_cartesian", pose, pickup_geometry=source)
    value.adapter._plan.assert_called_once()
