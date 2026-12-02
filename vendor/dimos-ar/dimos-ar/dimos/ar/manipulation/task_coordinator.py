"""Task-generation fencing at the native coordinator's final effect dispatch."""

from __future__ import annotations

import math
import threading
import time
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
        self._task_estop_lock = threading.Lock()
        self._task_stop_requested = threading.Event()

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
                if self._task_stop_requested.is_set():
                    raise ValueError("Emergency stop requested")
                self._task_fence.require(context)
            except ValueError:
                return TrajectoryExecutionResult(
                    TrajectoryExecutionStatus.START_STATE_UNAVAILABLE, "Task retired before dispatch"
                )
            return super().task_invoke(task_name, "execute", body)

    @rpc  # type: ignore[untyped-decorator]
    def task_retire(self, context: TaskContext | None = None, *, retire_all: bool = False) -> bool:
        with self._task_fence.lock:
            self._task_fence.retire(context)
            if retire_all and context is not None:
                self._task_fence.retire()
        return True

    @rpc  # type: ignore[untyped-decorator]
    def task_gripper(
        self, context: TaskContext, task_name: str, value: float
    ) -> dict[str, bool | float]:
        if not math.isfinite(value) or not 0 <= value <= 1:
            raise ValueError("gripper opening must be in [0, 1]")
        with self._task_fence.lock:
            if self._task_stop_requested.is_set():
                raise ValueError("Emergency stop requested")
            self._task_fence.require(context)
            dispatched_at = time.time()
            accepted = super().task_invoke(task_name, "set_normalized", {"values": [value]})
            return {"accepted": bool(accepted), "dispatched_at": dispatched_at}

    @rpc  # type: ignore[untyped-decorator]
    def set_estop(self, estopped: bool) -> bool:
        # A task dispatch may be holding the fence while blocked inside the
        # native task. Ask the coordinator to stop its command publisher first;
        # it latches the hardware stop before waiting for its task lock. Keep
        # Resume serialized until that stop and fence retirement both finish.
        with self._task_estop_lock:
            if estopped:
                self._task_stop_requested.set()
                try:
                    return bool(super().set_estop(True))
                finally:
                    self._task_fence.retire()
            cleared = bool(super().set_estop(False))
            if cleared:
                self._task_stop_requested.clear()
            return cleared
