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
from dimos.ar.manipulation.protocol import ManipulationError
from dimos.ar.manipulation.task import TaskContext, TaskTermination
from dimos.msgs.sensor_msgs.JointState import JointState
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


def _execute_task_motion(value, context):
    value.adapter.scene_snapshot = Mock(return_value=b"unchanged scene")
    value.adapter.payload = None
    value.operation.plan = {
        "plan_id": "p", "group_id": context.group_id,
        "task_id": context.task_id, "task_generation": context.task_generation,
        "joint_names": ["joint"], "trajectory": [{"positions": [.2]}],
        **value.plan_context(),
    }
    return value.task_command(context, "execute_retained_plan", {"plan_id": "p"})


@pytest.mark.parametrize("position", [.2, 0.0])
def test_terminal_motion_failure_queues_return_only_away_from_reset(position):
    value = task_runtime()
    value._clock = lambda: 10.0
    value.adapter.module.idle_return_group = "arm"
    observed = value.adapter.get_state.return_value.groups["arm"]
    observed.joints = JointState(ts=time.time(), name=["joint"], position=[position], velocity=[0.0])
    value.zero.target = Mock(return_value=JointState(name=["joint"], position=[0.0]))
    value.adapter.gripper_measurements = {"arm": (time.time(), 1.0)}
    context = task_context()
    value.reserve_task(context)
    assert _execute_task_motion(value, context)["status"] == "accepted"
    value.operation.clear()

    value.retire_task(context, TaskTermination.FAILED)

    assert value.tasks.current is None
    assert value._rest_deadline == (10.0 if position else None)
    assert not value.session.stopped
    value.adapter.cancel.assert_not_called()
    value.adapter.set_estop.assert_not_called()


def test_no_effect_failure_restores_the_original_holding_deadline():
    value = task_runtime()
    value._clock = lambda: 10.0
    value.adapter.module.idle_return_group = "arm"
    value._rest_phase, value._rest_deadline = "holding", 30.0
    context = task_context()
    value.reserve_task(context)
    value.adapter.execute.return_value.status.name = "REJECTED"
    assert _execute_task_motion(value, context)["status"] == "rejected"

    value.retire_task(context, TaskTermination.FAILED)

    assert value.tasks.current is None
    assert (value._rest_phase, value._rest_deadline) == ("holding", 30.0)
    assert not value.session.stopped
    value.adapter.cancel.assert_not_called()


@pytest.mark.parametrize("operator_stop", [False, True])
def test_interrupted_task_recovery_respects_a_confirmed_operator_stop(operator_stop):
    value = task_runtime()
    value._clock = lambda: 10.0
    value.adapter.module.idle_return_group = "arm"
    context = task_context()
    value.reserve_task(context)
    assert _execute_task_motion(value, context)["status"] == "accepted"
    if operator_stop:
        value.cancel(context.actor_session)

    value.retire_task(context, TaskTermination.INTERRUPTED)

    assert value.tasks.current is None
    assert value._rest_deadline == (40.0 if operator_stop else 10.0)
    assert not value.session.stopped
    value.adapter.cancel.assert_called_once()
    value.adapter.set_estop.assert_not_called()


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
    value.adapter.module._control_coordinator.task_retire.assert_called_once_with(context, retire_all=True)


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
    # No execution was dispatched: the same scoped contact may be used for
    # another fully checked route after a planning failure.
    with pytest.raises(ValueError, match="Obstacle blocks retreat"):
        value.task_command(context, "plan_retreat_after_release", target)
    assert value.adapter._plan.call_count == 2
    value.adapter.execute.assert_not_called()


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
        base.task_retire.assert_called_once_with(context, retire_all=True)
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
    value.adapter.module._control_coordinator.task_retire.side_effect = lambda *_, **_kw: retiring.set()
    value.adapter.cancel.side_effect = lambda: (
        events.append("controlled stop") or SimpleNamespace(status=SimpleNamespace(name="ABORTED"))
    )
    value.adapter.module.prepare_commanded_zero = Mock(return_value={"status": "completed"})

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


def test_last_disconnect_stop_confirms_after_inflight_manual_effect(monkeypatch):
    import threading

    value = _priority_runtime()
    value.adapter.module.idle_return_group = "arm"
    generation = value.session.generation
    in_flight = threading.Event()
    stop_started = threading.Event()
    release = threading.Event()
    responses = []
    begin_cancel = value.session.begin_cancel

    def started():
        stop_started.set()
        return begin_cancel()

    monkeypatch.setattr(value.session, "begin_cancel", started)

    def manual_effect():
        in_flight.set()
        assert release.wait(3)

    dispatch = threading.Thread(target=lambda: value.dispatch_motion(generation, manual_effect))
    stop = threading.Thread(target=lambda: responses.append(value.cancel(None, preserve_idle=True)))
    dispatch.start()
    try:
        assert in_flight.wait(1)
        stop.start()
        assert stop_started.wait(1)
        value.adapter.cancel.assert_not_called()
        assert value._rest_deadline is None
    finally:
        release.set()
        dispatch.join(3)
        stop.join(3)
    assert responses[0]["status"] == "aborted"
    assert value._rest_deadline is not None
    value.adapter.cancel.assert_called_once()


def test_new_emergency_stop_owns_native_hold_after_inflight_resume(monkeypatch):
    import threading

    value = _priority_runtime()
    value.session.stopped = True
    in_flight = threading.Event()
    stop_started = threading.Event()
    release = threading.Event()
    responses = []
    hardware_writes = []
    latch_stop = value.session.latch_stop

    def started(**kwargs):
        latch_stop(**kwargs)
        stop_started.set()

    monkeypatch.setattr(value.session, "latch_stop", started)

    def set_estop(stopped):
        if not stopped:
            in_flight.set()
            assert release.wait(3)
        hardware_writes.append(stopped)
        return True

    value.adapter.set_estop.side_effect = set_estop
    resume = threading.Thread(target=lambda: responses.append(value.dispatch(
        "a", {"action": "resume", "group_id": "arm"},
    )))
    stop = threading.Thread(target=value.emergency_stop)
    resume.start()
    try:
        assert in_flight.wait(1)
        stop.start()
        assert stop_started.wait(1)
        assert value.session.stopped
        assert not hardware_writes
    finally:
        release.set()
        resume.join(3)
        stop.join(3)
    assert hardware_writes[0] is False and all(hardware_writes[1:])
    assert value.session.stopped and value.session.stop_confirmed
    assert responses[0]["code"] == "retired"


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

    value.adapter.module.prepare_commanded_zero = prepare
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
    value.task_command(context, "prepare_payload_release", {
        "obstacle": obstacle,
    })
    def resolve_group(group):
        if change == "scene":
            value.adapter.scene_snapshot.return_value = b"changed"
        elif change == "start":
            joints.position = [.3]
        return group

    value.adapter.module._resolve_gripper_group = resolve_group
    value.adapter.module._group_gripper_task = Mock(return_value="gripper")
    result = value.task_command(context, "set_gripper_position", {"value": 1.0})

    assert result["status"] == "rejected"
    assert result["code"] == f"release_{change}_changed"
    value.adapter.module._control_coordinator.task_gripper.assert_not_called()
    assert value.adapter.payload.object_id == "held"


def test_payload_refinement_compares_current_scene_geometry():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    held = SimpleNamespace(object_id="held", revision=3, xyz=(0., 0., 0.))
    changed = SimpleNamespace(object_id="held", revision=3, xyz=(.01, 0., 0.))
    value.adapter.payload = held
    value.adapter.replace_payload = lambda payload: setattr(value.adapter, "payload", payload)
    before = b"scene-with-held-geometry"
    value.adapter.scene_snapshot = Mock(return_value=b"changed-scene")

    rejected = value.task_command(context, "set_payload", {
        "payload": changed, "expected_scene": before,
    })
    assert rejected["code"] == "payload_context_changed"
    assert value.adapter.payload is held

    value.adapter.scene_snapshot.return_value = before
    assert value.task_command(context, "set_payload", {
        "payload": changed, "expected_scene": before,
    }) == {"status": "completed"}
    assert value.adapter.payload is changed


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
    dispatched_at = time.time()
    command_gripper.side_effect = [
        {"accepted": False, "dispatched_at": dispatched_at},
        {"accepted": True, "dispatched_at": dispatched_at},
    ]
    assert value.task_command(context, "set_gripper_position", {"value": 1.0}) == {"status": "rejected"}
    assert value.task_command(context, "confirm_pending_release", {}) == {"status": "absent"}
    assert value.task_command(context, "set_gripper_position", {"value": 1.0}) == {
        "status": "completed", "dispatched_at": dispatched_at,
    }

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

    value.adapter.module.prepare_commanded_zero = prepare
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


@pytest.mark.parametrize(
    "stop", ["operator", "disconnect", "unconfirmed", "protection", "protection_at_stop", "cooling"],
)
@pytest.mark.parametrize("phase", ["withdraw", "return"])
def test_blocked_return_allows_manual_recovery_only_after_confirmed_operator_stop(
    monkeypatch, stop, phase,
):
    value = _priority_runtime()
    if phase == "withdraw":
        value.adapter.module.prepare_commanded_zero = Mock(
            side_effect=ManipulationError("release_exit_blocked", "Withdrawal path collision"),
        )
    else:
        value.adapter.module.prepare_commanded_zero = (
            lambda actor, group, epoch, reset, *, speed_scale: reset()
        )
        monkeypatch.setattr(value.zero, "run", Mock(side_effect=ValueError("Home path collision")))
    first = command(value, "reset_joints")
    worker = value._return_thread
    if worker is not None:
        worker.join(2)
    assert value.snapshot()["reset_operation"]["stage"] == "blocked"
    if stop == "unconfirmed":
        value.adapter.cancel.return_value.status.name = "UNCERTAIN"
    if stop == "protection":
        value.adapter.protection = {"state": "paused", "reason": "Motor temperature"}
    if stop == "protection_at_stop":
        def stop_with_protection():
            value.adapter.protection = {"state": "paused", "reason": "Motor temperature"}
            return value.adapter.cancel.return_value
        value.adapter.cancel.side_effect = stop_with_protection
    if stop == "cooling":
        value._cooling = True

    if stop == "disconnect":
        value.cancel(None)
    else:
        command(value, "cancel")

    if stop != "operator":
        assert value.session.stopped
        assert value.snapshot()["reset_operation"]["id"] == first["operation_id"]
        return
    assert not value.session.stopped
    assert "reset_operation" not in value.snapshot()
    assert command(value, "acquire")["status"] == "acquired"


@pytest.mark.parametrize("blocker", ["gripper_open_failed", "payload", "jaw_feedback"])
def test_confirmed_stop_retires_blocked_reset_even_if_release_unconfirmed(blocker):
    value = _priority_runtime()
    code = blocker if blocker == "gripper_open_failed" else "release_exit_blocked"
    value.adapter.module.prepare_commanded_zero = Mock(
        side_effect=ManipulationError(code, "Recovery blocked"),
    )
    first = command(value, "reset_joints")
    worker = value._return_thread
    if worker is not None:
        worker.join(2)
    if blocker == "payload":
        value.adapter.payload = object()
    elif blocker == "jaw_feedback":
        value.fresh_gripper.return_value = None
        value.fresh_gripper.side_effect = None

    assert command(value, "cancel")["status"] == "aborted"
    assert not value.session.stopped
    assert "reset_operation" not in value.snapshot()


def test_operator_stop_retires_inflight_reset_without_resume(monkeypatch):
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
    assert not value.session.stopped
    assert "reset_operation" not in value.snapshot()
    assert value._rest_deadline == pytest.approx(value._clock() + 30.0, abs=.2)
    assert command(value, "acquire")["status"] == "acquired"


def test_priority_reset_waits_for_explicit_resume_and_reuses_operation():
    value = _priority_runtime()
    value.session.latch_stop(confirmed=True)
    value.adapter.module.prepare_commanded_zero = Mock(return_value={"status": "completed"})
    first = command(value, "reset_joints")
    value._return_thread.join(2)
    blocked = command(value, "reset_joints")
    assert blocked["operation_id"] == first["operation_id"]
    assert blocked["reset_operation"]["stage"] == "blocked"
    assert blocked["code"] == "stopped"
    value.advance()
    value.adapter.module.prepare_commanded_zero.assert_not_called()
    assert command(value, "resume")["status"] == "resumed"
    value.advance()
    worker = value._return_thread
    if worker is not None:
        worker.join(2)
    assert value.snapshot()["reset_operation"]["id"] == first["operation_id"]
    assert value.snapshot()["reset_operation"]["stage"] == "completed"


def test_ordinary_stop_does_not_clear_a_preexisting_estop_or_pending_reset():
    value = _priority_runtime()
    value.session.latch_stop(confirmed=True)
    first = command(value, "reset_joints")
    value._return_thread.join(2)
    command(value, "cancel")
    assert value.session.stopped
    assert value.snapshot()["reset_operation"]["id"] == first["operation_id"]
    value.adapter.set_estop.assert_not_called()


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


def test_priority_reset_retries_stationary_wait_when_same_position_has_new_feedback():
    from dimos.ar.manipulation.runtime import PriorityReset

    value = _priority_runtime()
    request = PriorityReset("reset", "arm", .5, stage="blocked", code="stale_feedback")
    value._priority_reset = request
    joints = value.adapter.get_state().groups["arm"].joints
    joints.ts = time.time() - .02
    request.evidence = value._reset_evidence("arm", request.code)
    value._start_priority_reset = Mock()
    value._advance_priority_reset()
    value._start_priority_reset.assert_not_called()

    joints.ts = time.time()
    value._advance_priority_reset()
    value._start_priority_reset.assert_called_once_with(request)


@pytest.mark.parametrize("mode", ["still", "idle_wrist", "moving", "excursion", "stale", "gaps"])
def test_priority_reset_checks_new_stationary_feedback_after_cancel(monkeypatch, mode):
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
        sample = round(tick / .02)
        position = {
            "moving": .1 * tick,
            "excursion": (0., .003, -.003)[sample % 3],
            "idle_wrist": (.008583, .010872)[sample % 2],
        }.get(mode, .2)
        ts = wall if mode == "stale" else wall + (int(tick * 5) / 5 if mode == "gaps" else tick)
        return SimpleNamespace(
            groups={"arm": SimpleNamespace(joints=JointState(
                ts=ts, name=["joint"], position=[position],
                velocity=[(-.18315, .227106)[sample % 2] if mode == "idle_wrist" else 0.],
            ))},
            execution_status=SimpleNamespace(name="ABORTED"),
        )

    monkeypatch.setattr(native, "time", SimpleNamespace(
        monotonic=lambda: tick, time=lambda: wall + tick, sleep=advance,
    ))
    value.adapter.get_state = snapshot
    if mode in {"moving", "excursion", "stale", "gaps"}:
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


def test_failed_retreat_plan_does_not_restore_retired_contact():
    from dimos.ar.manipulation.runtime import ReleasedContact
    from dimos.manipulation.planning.spec.enums import ObstacleType
    from dimos.manipulation.planning.spec.models import Obstacle
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    obstacle = Obstacle("placed:cup", ObstacleType.BOX, PoseStamped(), dimensions=(.06, .06, .06))
    value._retreat_contact = ReleasedContact(context, obstacle, ("finger",))

    def retired(*_args, **_kwargs):
        value._retreat_contact = None
        raise ValueError("retired during planning")

    value.adapter._plan = Mock(side_effect=retired)
    with pytest.raises(ValueError, match="retired during planning"):
        value.task_command(context, "plan_retreat_after_release", {
            "obstacle": obstacle.name, "position": [0, 0, .06], "orientation": [0, 0, 0, 1],
        })
    assert value._retreat_contact is None
    value.adapter.execute.assert_not_called()


def test_lost_reservation_reply_expires_at_coordinator_and_allows_new_task(monkeypatch):
    from dimos.ar.manipulation.task import TaskContext, TaskFence

    tick = [time.monotonic()]
    monkeypatch.setattr("dimos.ar.manipulation.task.time.monotonic", lambda: tick[0])
    value = task_runtime()
    remote = TaskFence()
    old = TaskContext("old", 0, "client", "arm", "epoch", tick[0] + 30)
    new = TaskContext("new", 0, "client", "arm", "epoch", tick[0] + 90)
    def applied_but_lost(context):
        remote.reserve(context)
        raise TimeoutError("reply lost")
    coordinator = value.adapter.module._control_coordinator
    coordinator.task_reserve.side_effect = applied_but_lost
    with pytest.raises(TimeoutError, match="reply lost"):
        value.reserve_task(old)
    assert value.tasks.current is None
    assert remote.current.identity == old.identity
    with pytest.raises(ValueError, match="task busy"):
        remote.reserve(new)
    tick[0] += 31
    remote.reserve(new)
    assert remote.current.identity == new.identity
    assert not remote.renew(replace(old, deadline=tick[0] + 30))
    with pytest.raises(ValueError, match="task retired"):
        remote.reserve(replace(old, deadline=tick[0] + 30))


@pytest.mark.parametrize("stop_mode", ["estop", "priority_reset"])
def test_stop_fences_reservation_rpc_that_arrives_after_stop(stop_mode):
    import threading

    from dimos.ar.manipulation.task import TaskFence

    value = _priority_runtime() if stop_mode == "priority_reset" else task_runtime()
    context = task_context()
    remote = TaskFence()
    entered, release = threading.Event(), threading.Event()
    errors = []
    coordinator = value.adapter.module._control_coordinator
    def delayed_reserve(task):
        entered.set()
        assert release.wait(2)
        remote.reserve(task)
    def retire(task=None, *, retire_all=False):
        with remote.lock:
            remote.retire(task)
            if retire_all and task is not None:
                remote.retire()
    coordinator.task_reserve.side_effect = delayed_reserve
    coordinator.task_retire.side_effect = retire
    def reserve():
        try:
            value.reserve_task(context)
        except Exception as exc:
            errors.append(exc)
    worker = threading.Thread(target=reserve)
    worker.start()
    try:
        assert entered.wait(1)
        if stop_mode == "priority_reset":
            value.adapter.module.prepare_commanded_zero = Mock(return_value={"status": "completed"})
            assert command(value, "reset_joints")["status"] == "accepted"
            reset_worker = value._return_thread
            reset_worker.join(timeout=2)
            assert not reset_worker.is_alive()
        else:
            value.emergency_stop()
        release.set()
        worker.join(timeout=2)
        assert not worker.is_alive()
        assert len(errors) == 1 and "task retired" in str(errors[0])
        assert remote.current is None
        assert context.identity in remote.retired
    finally:
        release.set()
        worker.join(timeout=2)


def test_coordinator_retires_pending_identity_and_any_current_task_atomically():
    from dimos.ar.manipulation.task import TaskFence
    from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator

    coordinator = object.__new__(TaskOpenYamCoordinator)
    coordinator._task_fence = TaskFence()
    pending = task_context()
    existing = replace(pending, task_id="other")
    coordinator._task_fence.reserve(existing)
    assert coordinator.task_retire(pending, retire_all=True)
    assert coordinator._task_fence.current is None
    assert {pending.identity, existing.identity} <= coordinator._task_fence.retired
    with pytest.raises(ValueError, match="task retired"):
        coordinator._task_fence.reserve(pending)


def test_failed_reserve_tombstones_delayed_rpc_without_retiring_new_task():
    import threading

    from dimos.ar.manipulation.task import TaskFence

    value = task_runtime()
    remote = TaskFence()
    old = task_context()
    new = replace(old, task_id="new")
    release_late, cleanup_done = threading.Event(), threading.Event()
    late_errors = []
    coordinator = value.adapter.module._control_coordinator
    def late_delivery():
        assert release_late.wait(2)
        try:
            remote.reserve(old)
        except Exception as exc:
            late_errors.append(exc)
    late = threading.Thread(target=late_delivery)
    late.start()
    def timeout(_context):
        raise TimeoutError("reserve response timed out")
    def retire(context):
        remote.retire(context)
        cleanup_done.set()
    coordinator.task_reserve.side_effect = timeout
    coordinator.task_retire.side_effect = retire
    try:
        with pytest.raises(TimeoutError):
            value.reserve_task(old)
        assert cleanup_done.wait(1)
        remote.reserve(new)
        release_late.set()
        late.join(2)
        assert len(late_errors) == 1 and "task retired" in str(late_errors[0])
        assert remote.current.identity == new.identity
    finally:
        release_late.set()
        late.join(2)


def test_estop_asserted_before_retirement_even_if_retirement_fails():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    order = []
    value.adapter.set_estop.side_effect = lambda _: (order.append("estop") or True)
    def fail_retirement(*_args, **_kwargs):
        order.append("retire")
        raise TimeoutError("coordinator retirement unavailable")
    value.adapter.module._control_coordinator.task_retire.side_effect = fail_retirement
    value.emergency_stop()
    assert order == ["estop", "retire"]
    value.adapter.set_estop.assert_called_once_with(True)


def test_coordinator_latches_estop_before_waiting_for_task_fence(monkeypatch):
    import threading

    from dimos.ar.manipulation.following import ARManipulationCoordinator
    from dimos.ar.manipulation.task import TaskFence
    from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator

    coordinator = object.__new__(TaskOpenYamCoordinator)
    coordinator._task_fence = TaskFence()
    coordinator._task_estop_lock = threading.Lock()
    coordinator._task_stop_requested = threading.Event()
    context = task_context()
    coordinator._task_fence.reserve(context)
    latched, released, cleared = threading.Event(), threading.Event(), threading.Event()
    def native_stop(_owner, value):
        if value:
            latched.set()
        else:
            cleared.set()
        return True
    monkeypatch.setattr(ARManipulationCoordinator, "set_estop", native_stop)
    def hold_fence():
        with coordinator._task_fence.lock:
            released.wait(2)
    holder = threading.Thread(target=hold_fence)
    stop = threading.Thread(target=lambda: coordinator.set_estop(True))
    resume = threading.Thread(target=lambda: coordinator.set_estop(False))
    holder.start()
    try:
        # Synchronize with the holder before starting Stop.
        for _ in range(100):
            if not coordinator._task_fence.lock.acquire(blocking=False):
                break
            coordinator._task_fence.lock.release()
            time.sleep(.001)
        else:
            pytest.fail("task fence was not acquired")
        stop.start()
        assert latched.wait(1), "native stop waited for the stalled task fence"
        resume.start()
        assert not cleared.wait(.05), "resume overtook task retirement"
    finally:
        released.set()
        holder.join(2)
        stop.join(2)
        if resume.ident is not None:
            resume.join(2)
    assert cleared.is_set()
    assert context.identity in coordinator._task_fence.retired


def test_coordinator_rejects_task_effects_while_estop_is_pending(monkeypatch):
    import threading

    from dimos.ar.manipulation.following import ARManipulationCoordinator
    from dimos.ar.manipulation.task import TaskFence
    from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator

    coordinator = object.__new__(TaskOpenYamCoordinator)
    coordinator._task_fence = TaskFence()
    coordinator._task_estop_lock = threading.Lock()
    coordinator._task_stop_requested = threading.Event()
    context = task_context()
    coordinator._task_fence.reserve(context)
    coordinator._task_stop_requested.set()
    invoke = Mock()
    monkeypatch.setattr(ARManipulationCoordinator, "task_invoke", invoke)
    result = coordinator.task_trajectory(context, "move", {})
    assert result.status.name == "START_STATE_UNAVAILABLE"
    with pytest.raises(ValueError, match="Emergency stop"):
        coordinator.task_gripper(context, "gripper", .5)
    invoke.assert_not_called()
