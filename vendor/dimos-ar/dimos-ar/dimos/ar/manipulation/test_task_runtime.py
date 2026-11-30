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
