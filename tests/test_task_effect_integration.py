"""Trusted task commands reach only the live coordinator's fenced effect boundary."""

from dataclasses import replace
import threading
import time

import pytest

from dimos.ar.manipulation.task import TaskContext, TaskFence
from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator
from dimos.robot.manipulators.openyam.coordinator import OpenYamCoordinator


def _coordinator(monkeypatch):
    # No connection, control loop or hardware is constructed. Exercise the real
    # task RPC boundary with only its final native dispatch replaced.
    coordinator = object.__new__(TaskOpenYamCoordinator)
    coordinator._task_fence = TaskFence()
    effects = []

    def dispatch(self, task_name, action, body):
        effects.append((task_name, action, body))
        return True

    monkeypatch.setattr(OpenYamCoordinator, "task_invoke", dispatch)
    context = TaskContext("task-a", 1, "xr-a", "manipulator", "epoch", time.monotonic() + 5)
    return coordinator, context, effects


def test_delayed_gripper_rpc_cannot_act_after_retirement_or_replace_successor(monkeypatch):
    coordinator, retired, effects = _coordinator(monkeypatch)
    coordinator.task_reserve(retired)
    coordinator.task_retire(retired)
    successor = replace(retired, task_id="task-b", task_generation=2)
    coordinator.task_reserve(successor)

    with pytest.raises(ValueError, match="retired"):
        coordinator.task_gripper(retired, "arm_gripper", 0.0)
    assert effects == []
    assert coordinator._task_fence.current == successor
    coordinator.task_gripper(successor, "arm_gripper", 1.0)
    assert effects == [("arm_gripper", "set_normalized", {"values": [1.0]})]
    # An old retirement delivery cannot retire the replacement reservation.
    coordinator.task_retire(retired)
    assert coordinator._task_fence.current == successor


def test_retirement_serializes_with_actual_native_gripper_dispatch(monkeypatch):
    coordinator, context, effects = _coordinator(monkeypatch)
    coordinator.task_reserve(context)
    entered, release, retired = threading.Event(), threading.Event(), threading.Event()

    def dispatch(self, task_name, action, body):
        entered.set()
        assert release.wait(2)
        effects.append((task_name, action, body))
        return True

    monkeypatch.setattr(OpenYamCoordinator, "task_invoke", dispatch)
    motion = threading.Thread(target=coordinator.task_gripper, args=(context, "arm_gripper", 0.0))
    motion.start()
    assert entered.wait(2)

    def retire():
        coordinator.task_retire(context)
        retired.set()

    stopping = threading.Thread(target=retire)
    stopping.start()
    # Dispatch holds the effect boundary until the native target update returns.
    assert not retired.is_set()
    release.set()
    motion.join(2)
    stopping.join(2)
    assert not motion.is_alive() and not stopping.is_alive()
    assert retired.is_set() and len(effects) == 1
    with pytest.raises(ValueError, match="retired"):
        coordinator.task_gripper(context, "arm_gripper", 0.0)
    assert len(effects) == 1


def test_package_gateway_fences_delayed_native_rpc_after_successor_admission(monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from types import SimpleNamespace

    from dimos.ar.manipulation.runtime import ManipulationRuntime
    from openyam_coordinator_agentic.manipulation_intent import TaskManipulationGateway

    coordinator, context, effects = _coordinator(monkeypatch)
    module = SimpleNamespace(
        _control_coordinator=coordinator,
        _resolve_gripper_group=lambda group: group,
        _group_gripper_task=lambda group: "arm_gripper",
    )
    adapter = SimpleNamespace(
        config=SimpleNamespace(following_tasks={}, feedback_max_age_s=0.5),
        module=module,
        protection={"state": "normal"},
        get_state=lambda: SimpleNamespace(
            groups={"manipulator": SimpleNamespace(joints=SimpleNamespace(ts=time.time()))}
        ),
    )
    runtime = ManipulationRuntime(adapter)
    # Use the actual module's thin RPC forwarding contract.
    port = SimpleNamespace(
        ar_task_reserve=runtime.reserve_task,
        ar_task_retire=runtime.retire_task,
        ar_task_heartbeat=runtime.heartbeat_task,
        ar_task_command=runtime.task_command,
    )
    gateway = TaskManipulationGateway(port, context)
    gateway.reserve()
    entered, release = threading.Event(), threading.Event()
    real_dispatch = coordinator.task_gripper

    def delayed_rpc(*args):
        entered.set()
        assert release.wait(2)
        return real_dispatch(*args)

    coordinator.task_gripper = delayed_rpc
    with ThreadPoolExecutor(max_workers=1) as pool:
        delayed = pool.submit(gateway.command, "set_gripper_position", value=0.0)
        assert entered.wait(2)
        gateway.retire()
        # A pending old native slot must block the successor until actual reply.
        successor = replace(context, task_id="task-b", task_generation=2)
        replacement = TaskManipulationGateway(port, successor)
        with pytest.raises(Exception, match="pending"):
            replacement.reserve()
        release.set()
        with pytest.raises(ValueError, match="retired"):
            delayed.result(timeout=2)
    assert effects == []
    replacement.reserve()
    coordinator.task_gripper = real_dispatch
    replacement.command("set_gripper_position", value=1.0)
    assert effects == [("arm_gripper", "set_normalized", {"values": [1.0]})]
    assert runtime.tasks.current == successor


def test_retired_trajectory_cannot_pass_the_final_coordinator_fence(monkeypatch):
    from dimos.ar.manipulation.task import trajectory_task_context
    from dimos.ar.manipulation.task_coordinator import FencedExecutionPort

    coordinator, context, effects = _coordinator(monkeypatch)
    coordinator.task_reserve(context)
    port = FencedExecutionPort(coordinator)
    token = trajectory_task_context.set(context)
    try:
        coordinator.task_retire(context)
        response = port.task_invoke("joint_trajectory", "execute", {"trajectory": object()})
        assert response.message == "Task retired before dispatch"
        assert effects == []
        assert not coordinator.task_renew(replace(context, deadline=time.monotonic() + 5))
    finally:
        trajectory_task_context.reset(token)
