"""Macro-task authority is retained across native legs and slow RPCs."""

from dataclasses import replace
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dimos.ar.manipulation.operation import NativeAdmission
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


def test_changed_attachment_context_rejects_exact_plan_before_dispatch():
    value = task_runtime()
    context = task_context()
    value.reserve_task(context)
    value.plan_context = Mock(return_value={"attachment_revision": 2})
    value.operation.plan = {
        "plan_id": "p",
        "task_id": "task",
        "task_generation": 7,
        "attachment_revision": 1,
    }
    with pytest.raises(ValueError, match="plan context changed"):
        value.task_command(context, "execute_retained_plan", {"plan_id": "p"})
    value.adapter.execute.assert_not_called()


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
