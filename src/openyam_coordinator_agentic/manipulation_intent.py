"""Immutable task admission, payload context and exact-plan presentation.

This layer owns intent, never hardware. Mutable editing stays in AR's existing
interaction coordinator; only a normally released staged revision can enter here.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import threading
import time
from typing import Any, Callable, Literal, Protocol
from uuid import uuid4

import numpy as np

Matrix = tuple[tuple[float, ...], ...]


def rigid_matrix(value: Any) -> Matrix:
    """Copy and validate a metric rigid transform, refusing scale and shear."""
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("pose must be a finite 4 by 4 transform")
    rotation = matrix[:3, :3]
    if not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-8):
        raise ValueError("invalid homogeneous transform")
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or not np.isclose(
        np.linalg.det(rotation), 1.0, atol=1e-6
    ):
        raise ValueError("object poses cannot contain scaling or reflection")
    return tuple(tuple(float(x) for x in row) for row in matrix)


@dataclass(frozen=True)
class StagedTarget:
    object_id: str
    observation_revision: int
    target_revision: int
    actor_session: str
    shared_frame_id: str
    odom_reference_id: str
    object_pose: Matrix
    observed_box_pose: Matrix
    box_size: tuple[float, float, float]
    attempt_id: str | None = None
    attachment_revision: int | None = None
    label: str = "Held object"

    def __post_init__(self) -> None:
        object.__setattr__(self, "object_pose", rigid_matrix(self.object_pose))
        object.__setattr__(self, "observed_box_pose", rigid_matrix(self.observed_box_pose))
        size = tuple(float(x) for x in self.box_size)
        if len(size) != 3 or not all(np.isfinite(x) and x > 0 for x in size):
            raise ValueError("observed box must have three positive finite dimensions")
        object.__setattr__(self, "box_size", size)
        if (
            not self.object_id or self.observation_revision < 1
            or (self.target_revision != 0 if self.attempt_id else self.target_revision < 1)
        ):
            raise ValueError("staging requires an object and positive revisions")


@dataclass(frozen=True)
class AcceptedIntent:
    task_id: str
    task_generation: int
    actor_session: str
    group_id: str
    control_epoch: str
    object_id: str
    observation_revision: int
    target_revision: int
    shared_frame_id: str
    odom_reference_id: str
    native_destination: Matrix
    frozen_box_pose: Matrix
    box_size: tuple[float, float, float]
    attempt_id: str | None = None
    attachment_revision: int | None = None
    label: str = "Held object"


@dataclass(frozen=True)
class AdmissionResult:
    status: Literal["accepted", "busy", "stale", "rejected"]
    task_id: str | None = None
    reason: str = ""


@dataclass(frozen=True)
class TaskProgress:
    task_id: str
    phase: str = "queued"
    outcome: str | None = None
    reason: str = ""
    uncertain: bool = False
    revision: int = 0


class PublicationNotStarted(RuntimeError):
    """Publisher proves no agent input or physical effect was delivered."""


class IntentLedger:
    """Serialize admission and retain consumed revisions beyond request caching."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._generation = 0
        self._accepted: dict[str, AcceptedIntent] = {}
        self._consumed: dict[tuple[str, str, int | str], AdmissionResult] = {}
        self._progress: dict[str, TaskProgress] = {}
        self._active: str | None = None
        self._invalid_frames: set[str] = set()

    def admit(
        self,
        staged: StagedTarget,
        *,
        actor_session: str,
        group_id: str,
        control_epoch: str,
        shared_frame_id: str,
        odom_reference_id: str,
        native_from_shared: Any,
        observation_revision: int,
        reserve: Callable[[AcceptedIntent], None],
        publish: Callable[[str], None],
        compensate: Callable[[AcceptedIntent], None] | None = None,
    ) -> AdmissionResult:
        """Consume one release and reserve a turn before publishing its task ID.

        The AR coordinator calls this while holding its existing editing lock,
        after checking the current staged target. No planning or execution runs
        in this transaction; reserve only claims the native macro-task slot.
        """
        frame = np.asarray(rigid_matrix(native_from_shared))
        key = (control_epoch, staged.object_id, staged.attempt_id or staged.target_revision)
        with self._lock:
            if actor_session != staged.actor_session:
                return AdmissionResult("rejected", reason="target belongs to another actor")
            if key in self._consumed:
                prior = self._accepted[self._consumed[key].task_id]
                if prior.actor_session != actor_session:
                    return AdmissionResult("rejected", reason="target belongs to another actor")
                return self._consumed[key]
            if (
                shared_frame_id != staged.shared_frame_id
                or odom_reference_id != staged.odom_reference_id
                or odom_reference_id in self._invalid_frames
                or observation_revision != staged.observation_revision
            ):
                return AdmissionResult("stale", reason="observation or frame reference changed")
            if self._active is not None:
                return AdmissionResult("busy", self._active, "a task owns the robot")
            if any(
                item.object_id == staged.object_id
                and (self._progress[task_id].outcome is None or self._progress[task_id].uncertain)
                for task_id, item in self._accepted.items()
            ):
                return AdmissionResult("busy", reason="previous object outcome remains uncertain")
            self._generation += 1
            intent = AcceptedIntent(
                task_id=uuid4().hex,
                task_generation=self._generation,
                actor_session=actor_session,
                group_id=group_id,
                control_epoch=control_epoch,
                object_id=staged.object_id,
                observation_revision=staged.observation_revision,
                target_revision=staged.target_revision,
                shared_frame_id=shared_frame_id,
                odom_reference_id=odom_reference_id,
                native_destination=rigid_matrix(frame @ np.asarray(staged.object_pose)),
                frozen_box_pose=rigid_matrix(frame @ np.asarray(staged.observed_box_pose)),
                box_size=staged.box_size,
                attempt_id=staged.attempt_id,
                attachment_revision=staged.attachment_revision,
                label=staged.label,
            )
            try:
                reserve(intent)
            except Exception as exc:
                return AdmissionResult("busy", reason=f"native reservation refused: {exc}")
            result = AdmissionResult("accepted", intent.task_id)
            self._accepted[intent.task_id] = intent
            self._progress[intent.task_id] = TaskProgress(intent.task_id)
            self._consumed[key] = result
            self._active = intent.task_id
        try:
            publish(intent.task_id)
        except PublicationNotStarted as exc:
            if compensate is None:
                self.finish(intent.task_id, "compensation_uncertain", str(exc), uncertain=True)
                return result
            try:
                compensate(intent)
            except Exception as compensation_error:
                self.finish(
                    intent.task_id,
                    "compensation_uncertain",
                    str(compensation_error),
                    uncertain=True,
                )
                return result
            self.finish(intent.task_id, "failed", str(exc), uncertain=False)
        except Exception as exc:
            # The publisher may have delivered before losing its acknowledgement.
            # Reconcile the same task ID; never publish an independent retry.
            self.finish(intent.task_id, "delivery_uncertain", str(exc), uncertain=True)
        return result

    def admission_status(
        self, epoch: str, object_id: str, target_revision: int, attempt_id: str | None = None
    ) -> TaskProgress | None:
        with self._lock:
            result = self._consumed.get((epoch, object_id, attempt_id or target_revision))
            return self._progress.get(result.task_id) if result and result.task_id else None

    def resolve(self, task_id: str) -> AcceptedIntent:
        with self._lock:
            return self._accepted[task_id]

    def progress(self, task_id: str, phase: str) -> TaskProgress | None:
        with self._lock:
            current = self._progress[task_id]
            if current.outcome is not None:
                raise RuntimeError("task is terminal")
            if current.phase == phase:
                return None
            current = replace(current, phase=phase, revision=current.revision + 1)
            self._progress[task_id] = current
            return current

    def finish(
        self, task_id: str, outcome: str, reason: str = "", *, uncertain: bool = False
    ) -> TaskProgress:
        with self._lock:
            previous = self._progress[task_id]
            if previous.outcome is not None:
                return previous
            current = replace(
                previous,
                revision=previous.revision + 1,
                phase="terminal",
                outcome=outcome,
                reason=reason,
                uncertain=uncertain,
            )
            self._progress[task_id] = current
            if self._active == task_id and not uncertain:
                self._active = None
            return current

    def record_late_hold(self, task_id: str) -> None:
        with self._lock:
            current = self._progress[task_id]
            if current.outcome is not None and not current.uncertain:
                self._progress[task_id] = replace(
                    current, uncertain=True, revision=current.revision + 1
                )

    def resolve_stopped_motion(self) -> bool:
        """Clear terminal motion uncertainty after native Resume confirms safety."""
        changed = False
        with self._lock:
            for task_id, progress in self._progress.items():
                if progress.outcome is not None and progress.uncertain:
                    self._progress[task_id] = replace(
                        progress, uncertain=False, revision=progress.revision + 1
                    )
                    if self._active == task_id:
                        self._active = None
                    changed = True
        return changed

    def invalidate_odometry(self, reference: str) -> str | None:
        """Invalidate spatial state; caller retires returned task before Stop."""
        with self._lock:
            self._invalid_frames.add(reference)
            active = self._active
            if active is not None and self._accepted[active].odom_reference_id == reference:
                return active
            return None

    def snapshot(self) -> tuple[TaskProgress, ...]:
        with self._lock:
            return tuple(self._progress.values())


@dataclass(frozen=True)
class HeldObject:
    object_id: str
    observation_revision: int
    tcp_from_object: Matrix
    box_size: tuple[float, float, float]
    attachment_revision: int
    state: Literal["held", "uncertain", "lifting"] = "held"
    label: str = "Held object"
    jaw_position: float | None = None

    @classmethod
    def after_closure(
        cls, intent: AcceptedIntent, measured_world_tcp: Any, attachment_revision: int
    ) -> HeldObject:
        return cls(
            intent.object_id,
            intent.observation_revision,
            rigid_matrix(
                np.linalg.inv(np.asarray(rigid_matrix(measured_world_tcp)))
                @ np.asarray(intent.frozen_box_pose)
            ),
            intent.box_size,
            attachment_revision,
            label=intent.label,
        )

    def placement_tcp(self, intent: AcceptedIntent) -> Matrix:
        if intent.object_id != self.object_id or self.state != "held":
            raise ValueError("placement requires that exact verified held object")
        return rigid_matrix(
            np.asarray(intent.native_destination) @ np.linalg.inv(np.asarray(self.tcp_from_object))
        )


@dataclass(frozen=True)
class PreviewIdentity:
    preview_id: str
    plan_id: str
    task_id: str
    task_generation: int
    target_revision: int
    scene_revision: int
    attachment_revision: int
    model_signature: str
    actor_session: str
    connection_id: str
    bulk_epoch: str


@dataclass
class _Presentation:
    identity: PreviewIdentity
    deadline: float
    event: threading.Event = field(default_factory=threading.Event)
    result: bool | None = None


class ExactPlanPreview:
    """Wait for active XR presentation evidence, never for user approval."""

    def __init__(self, *, duration_s: float = 0.4, timeout_s: float = 5.0) -> None:
        if not 0 < duration_s < timeout_s:
            raise ValueError("preview duration must fit within its presentation deadline")
        self.duration_s = duration_s
        self.timeout_s = timeout_s
        self._lock = threading.Lock()
        self._pending: dict[str, _Presentation] = {}

    def present(
        self,
        identity: PreviewIdentity,
        trajectory: Any,
        publish: Callable[[PreviewIdentity, Any, float], None],
        still_current: Callable[[], bool],
    ) -> bool:
        pending = _Presentation(identity, time.monotonic() + self.timeout_s)
        with self._lock:
            if identity.preview_id in self._pending:
                raise ValueError("preview IDs cannot be reused")
            self._pending[identity.preview_id] = pending
        try:
            publish(identity, trajectory, self.duration_s)
            while time.monotonic() < pending.deadline:
                if not still_current():
                    return False
                if pending.event.wait(min(0.025, max(0, pending.deadline - time.monotonic()))):
                    return pending.result is True and still_current()
            return False
        finally:
            with self._lock:
                self._pending.pop(identity.preview_id, None)

    def receipt(
        self,
        identity: PreviewIdentity,
        *,
        completed: bool,
        active_localized_xr: bool,
        complete_bulk: bool,
        frame_loop_running: bool,
    ) -> bool:
        with self._lock:
            pending = self._pending.get(identity.preview_id)
            if (
                pending is None
                or identity != pending.identity
                or time.monotonic() >= pending.deadline
                or not active_localized_xr
                or not frame_loop_running
                or not complete_bulk
                or pending.result is not None
            ):
                return False
            pending.result = completed
            pending.event.set()
            return True

    def cancel_task(self, task_id: str) -> None:
        with self._lock:
            for pending in self._pending.values():
                if pending.identity.task_id == task_id:
                    pending.result = False
                    pending.event.set()


class TaskRuntime(Protocol):
    def ar_task_reserve(self, context: Any) -> Any: ...
    def ar_task_heartbeat(self, context: Any) -> Any: ...
    def ar_task_retire(self, context: Any) -> Any: ...
    def ar_task_command(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...


class TaskManipulationGateway:
    """Only motion dependency of task tools; every effect carries its reservation."""

    def __init__(self, runtime: TaskRuntime, context: Any) -> None:
        self.runtime = runtime
        self.context = context
        self._retired = threading.Event()

    def reserve(self) -> Any:
        return self.runtime.ar_task_reserve(self.context)

    def heartbeat(self, context: Any) -> Any:
        if self._retired.is_set():
            raise RuntimeError("task retired")
        renewed = self.runtime.ar_task_heartbeat(context)
        if (
            renewed is True and not self._retired.is_set()
            and context.deadline > self.context.deadline
        ):
            self.context = context
        return renewed

    def current(self) -> bool:
        return not self._retired.is_set() and time.monotonic() < self.context.deadline

    def command(self, action: str, **body: Any) -> Any:
        if not self.current():
            raise RuntimeError("task retired or expired")
        # Runtime and coordinator repeat the check at adoption/final dispatch.
        return self.runtime.ar_task_command(self.context, action, body)

    def retire(self) -> Any:
        self._retired.set()
        return self.runtime.ar_task_retire(self.context)

    def cancel(self) -> Any:
        return self.retire()
