"""Trusted macro-task identity, independent of per-leg native generations."""

from __future__ import annotations

from collections.abc import Callable
from contextvars import ContextVar
from dataclasses import dataclass
from enum import Enum
import math
import threading
import time
from typing import Any


@dataclass(frozen=True)
class TaskContext:
    task_id: str
    task_generation: int
    actor_session: str
    group_id: str
    control_epoch: str
    deadline: float

    def __post_init__(self) -> None:
        if (
            not all((self.task_id, self.actor_session, self.group_id, self.control_epoch))
            or self.task_generation < 0
            or not math.isfinite(self.deadline)
        ):
            raise ValueError("invalid task context")

    @property
    def identity(self) -> tuple[str, int, str, str, str]:
        return (
            self.task_id,
            self.task_generation,
            self.actor_session,
            self.group_id,
            self.control_epoch,
        )


trajectory_task_context: ContextVar[TaskContext | None] = ContextVar("trajectory_task_context", default=None)


class TaskTermination(Enum):
    FAILED = "failed"
    INTERRUPTED = "interrupted"
    DISCONNECTED = "disconnected"


class TaskFence:
    """Final synchronous command boundary. Never hold this lock during waits."""

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.current: TaskContext | None = None
        self.retired: set[tuple[str, int, str, str, str]] = set()

    def reserve(self, context: TaskContext) -> None:
        with self.lock:
            now = time.monotonic()
            if context.identity in self.retired or context.deadline <= now:
                raise ValueError("task retired")
            if self.current is not None and self.current.deadline <= now:
                self.retired.add(self.current.identity)
                self.current = None
                if context.identity in self.retired:
                    raise ValueError("task retired")
            if self.current is not None and self.current.identity != context.identity:
                raise ValueError("task busy")
            self.current = context

    def renew(self, context: TaskContext) -> bool:
        with self.lock:
            current = self.current
            if current is None or current.identity != context.identity or time.monotonic() >= current.deadline:
                return False
            if context.deadline > current.deadline:
                self.current = context
            return True

    def require(self, context: TaskContext) -> None:
        with self.lock:
            if (
                self.current is None
                or self.current.identity != context.identity
                or time.monotonic() >= min(context.deadline, self.current.deadline)
            ):
                raise ValueError("task retired")

    def retire(self, context: TaskContext | None = None) -> None:
        with self.lock:
            if context is not None:
                self.retired.add(context.identity)
            if self.current is not None and (
                context is None or self.current.identity == context.identity
            ):
                self.retired.add(self.current.identity)
                self.current = None

    def effect(self, context: TaskContext, command: Callable[[], Any]) -> Any:
        with self.lock:
            self.require(context)
            return command()
