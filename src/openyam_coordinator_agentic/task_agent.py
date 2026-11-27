"""AR turn gate specialized for task-bound manipulation without navigation owners."""

from __future__ import annotations

import threading
from typing import Any, Protocol

from dimos.ar.robot.guarded_agent import ARGuardedAgent
from dimos.core.core import rpc
from dimos.spec.utils import Spec


class SpatialTaskControlSpec(Spec, Protocol):
    def ar_spatial_stop(self, reason: str, actor_session: str | None = None) -> None: ...
    def ar_spatial_quiescent(self) -> bool: ...


class TaskAgentReservationSpec(Spec, Protocol):
    def ar_agent_reserve_task(self, task_id: str) -> None: ...
    def ar_agent_release_task(self, task_id: str) -> None: ...


class ARTaskGuardedAgent(ARGuardedAgent):
    # This fixed-arm composition has no navigation or person-follow module.
    _navigation: Any = None
    _following: Any = None
    _spatial_tasks: SpatialTaskControlSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._task_slot_lock = threading.Lock()
        self._task_slot: str | None = None

    @rpc
    def ar_agent_reserve_task(self, task_id: str) -> None:
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("agent turn busy")
        try:
            with self._task_slot_lock:
                if self._ar_gate.manual or self._task_slot is not None:
                    raise RuntimeError("agent unavailable or task reserved")
                self._task_slot = task_id
        finally:
            self._lock.release()

    @rpc
    def ar_agent_release_task(self, task_id: str) -> None:
        with self._task_slot_lock:
            if self._task_slot == task_id:
                self._task_slot = None

    def _ar_motion_quiescent(self) -> bool:
        return self._spatial_tasks.ar_spatial_quiescent()

    def _ar_resume_native(self, generation: int) -> bool:
        if not self._ar_gate.same_generation(generation) or not self._ar_motion_quiescent():
            return False
        self._ar_discard_pending()
        self._history.clear()
        return True

    @rpc
    def ar_agent_takeover(self) -> bool:
        generation = self._ar_gate.retire()
        self._spatial_tasks.ar_spatial_stop("Agent control taken over")
        self._ar_discard_pending()
        return self._ar_gate.effects_quiescent and self._ar_gate.same_generation(generation)
