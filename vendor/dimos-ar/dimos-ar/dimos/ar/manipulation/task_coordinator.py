"""Task-generation fencing at the native coordinator's final effect dispatch."""

from __future__ import annotations

import math
from typing import Any

from dimos.ar.manipulation.following import ARManipulationCoordinator
from dimos.ar.manipulation.task import TaskContext, TaskFence, trajectory_task_context
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.core.core import rpc


class FencedExecutionPort:
    """Keep the trusted task context through the execution manager's final RPC."""

    def __init__(self, coordinator: Any) -> None:
        self._coordinator = coordinator

    def __getattr__(self, name: str) -> Any:
        return getattr(self._coordinator, name)

    def task_invoke(self, task_name: str, action: str, body: dict[str, Any]) -> Any:
        context = trajectory_task_context.get()
        if action == "execute" and context is not None:
            return self._coordinator.task_trajectory(context, task_name, body)
        return self._coordinator.task_invoke(task_name, action, body)


class TaskOpenYamCoordinator(ARManipulationCoordinator):  # type: ignore[misc]
    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._task_fence = TaskFence()

    @rpc  # type: ignore[untyped-decorator]
    def task_reserve(self, context: TaskContext) -> bool:
        self._task_fence.reserve(context)
        return True

    @rpc  # type: ignore[untyped-decorator]
    def task_renew(self, context: TaskContext) -> bool:
        return self._task_fence.renew(context)

    @rpc  # type: ignore[untyped-decorator]
    def task_trajectory(self, context: TaskContext, task_name: str, body: dict[str, Any]) -> Any:
        with self._task_fence.lock:
            try:
                self._task_fence.require(context)
            except ValueError:
                return TrajectoryExecutionResult(
                    TrajectoryExecutionStatus.START_STATE_UNAVAILABLE, "Task retired before dispatch"
                )
            return super().task_invoke(task_name, "execute", body)

    @rpc  # type: ignore[untyped-decorator]
    def task_retire(self, context: TaskContext | None = None) -> bool:
        self._task_fence.retire(context)
        return True

    @rpc  # type: ignore[untyped-decorator]
    def task_gripper(self, context: TaskContext, task_name: str, value: float) -> Any:
        if not math.isfinite(value) or not 0 <= value <= 1:
            raise ValueError("gripper opening must be in [0, 1]")
        return self._task_fence.effect(
            context,
            lambda: super(TaskOpenYamCoordinator, self).task_invoke(
                task_name, "set_normalized", {"values": [value]}
            ),
        )

    @rpc  # type: ignore[untyped-decorator]
    def set_estop(self, estopped: bool) -> bool:
        with self._task_fence.lock:
            if estopped:
                self._task_fence.retire()
            return bool(super().set_estop(estopped))
