"""Task-generation fencing at the native coordinator's final gripper dispatch."""

from __future__ import annotations

import math
from typing import Any

from dimos.ar.manipulation.task import TaskContext, TaskFence
from dimos.core.core import rpc
from dimos.robot.manipulators.openyam.coordinator import OpenYamCoordinator


class TaskOpenYamCoordinator(OpenYamCoordinator):  # type: ignore[misc]
    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._task_fence = TaskFence()

    @rpc  # type: ignore[untyped-decorator]
    def task_reserve(self, context: TaskContext) -> bool:
        self._task_fence.reserve(context)
        return True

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
