from __future__ import annotations

from collections.abc import Callable
from copy import copy
from dataclasses import dataclass, replace
import hashlib
import math
import threading
import time
from typing import Any, Literal, TypeVar, cast
from uuid import uuid4

from dimos.ar.manipulation.model import describe_model
from dimos.ar.manipulation.operation import (
    CachedEvaluation,
    EndpointSamplesUnavailableError,
    FollowingTail,
    FollowingTarget,
    JointZeroOperation,
    ManipulationOperation,
    ManipulationSession,
    NativeAdmission,
    PlanPreview,
    StationaryJointWindow,
    TargetRetirement,
)
from dimos.ar.manipulation.payload import extend_released_retreat, split_finger_sweeps
from dimos.ar.manipulation.ports import ManipulationBackend
from dimos.ar.manipulation.protocol import (
    ExecutionNotStartedError,
    ManipulationError,
    decode_request,
    rejection_result,
    spatial_error_code,
)
from dimos.ar.manipulation.task import (
    TaskContext,
    TaskFence,
    TaskTermination,
    trajectory_task_context,
)
from dimos.ar.numeric import measurement_is_fresh
from dimos.ar.replication.manipulation_authority import (
    ManipulationAdmission,
    ManipulationAuthorityFence,
)
from dimos.ar.websocket.protocol import ManipulationResetOperation, ManipulationRestPhase
from dimos.core.global_config import global_config
from dimos.manipulation.manipulation_spec import ManipulationSnapshot, PlanningGroupState
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import pose_to_matrix

logger = setup_logger()
EffectResult = TypeVar("EffectResult")


@dataclass
class PriorityReset:
    id: str
    group: str
    speed: float
    stage: Literal["interrupt", "recover", "return", "verify", "blocked", "completed"] = "interrupt"
    reason: str | None = None
    code: str | None = None
    interrupted: bool = False
    evidence: tuple[Any, ...] | None = None
    post_open_motion_failed: bool = False
    retired_task: TaskContext | None = None

    @property
    def actor(self) -> str:
        return f"reset:{self.id}"

    def receipt(self) -> ManipulationResetOperation:
        return {
            "id": self.id, "stage": self.stage, "group_id": self.group, "reason": self.reason,
        }


@dataclass(frozen=True)
class ReleasedContact:
    context: TaskContext
    geometry: Obstacle
    links: tuple[str, ...]
    previous_goal: PoseStamped | None = None
    can_plan: bool = True
    plan_id: str | None = None


RELEASE_START_TOLERANCE_RAD = .02


@dataclass(frozen=True)
class PendingRelease:
    context: TaskContext
    obstacle: Obstacle
    revision: int
    links: tuple[str, ...]
    scene: bytes
    joints: tuple[tuple[str, float], ...]
    opening_dispatched_at: float | None = None


@dataclass
class TaskActivity:
    context: TaskContext
    rest_phase: ManipulationRestPhase | None
    rest_deadline: float | None
    return_retry_at: float | None
    return_failure: str | None
    motion_generation: int | None = None


class ManipulationRuntime:
    def __init__(
        self, adapter: ManipulationBackend, *, clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.adapter = adapter
        self.config = adapter.config
        self.session = ManipulationSession()
        self.operation = ManipulationOperation()
        self.lock = threading.RLock()
        self.planning = threading.Lock()
        self.evaluation_planning = threading.Lock()
        self.zero = JointZeroOperation(self)
        self._last_reset: tuple[str, float, dict[str, float]] | None = None
        self.descriptor: dict[str, Any] | None = None
        self.started = False
        self.tasks = TaskFence()
        self._task_activity: TaskActivity | None = None
        self._task_command_lock = threading.Lock()
        self._effect_dispatch = threading.Lock()
        self._stop_dispatch = threading.Lock()
        self._retreat_contact: ReleasedContact | None = None
        self._pending_release: PendingRelease | None = None
        self._pending_native: NativeAdmission | None = None
        self._target_retirement: TargetRetirement | None = None
        self._authority = ManipulationAuthorityFence()
        self._following_target: FollowingTarget | None = None
        self.following_tail: FollowingTail | None = None
        self._following_failure: str | None = None
        self.evaluation: CachedEvaluation | None = None
        self._control_epoch: str | None = None
        self._control_deadline = 0.0
        self._control_revision = -1
        self._retired_control_epochs: set[str] = set()
        self._estop_admission: tuple[str, int] | None = None

        self._clock = clock
        self._rest_phase: ManipulationRestPhase | None = None
        self._rest_deadline: float | None = None
        self._return_group: str | None = None
        self._return_thread: threading.Thread | None = None
        self._return_cancelled = False
        self._priority_reset: PriorityReset | None = None
        self._return_failure: str | None = None
        self._return_retry_at: float | None = None
        self._cooling = False

    def _admit_rest_motion(self, *, phase: ManipulationRestPhase | None = None) -> None:
        """Check admission and retire the idle window while holding the native lock."""
        if self._return_thread is threading.current_thread():
            if self._return_cancelled:
                raise ManipulationError("retired", "Reset was interrupted")
            return
        if self._priority_reset_pending() or self._return_thread is not None or (
            self._rest_deadline is not None and self._clock() >= self._rest_deadline
        ):
            raise ManipulationError("busy", "Arm is returning to Reset")
        if self.tasks.current is not None:
            raise ManipulationError("busy", "trusted task owns manipulation")
        if self._cooling:
            raise ManipulationError("busy", "Arm is cooling at Reset")
        self._rest_deadline = None
        self._return_retry_at = None
        self._return_failure = None
        if self._return_group is not None:
            self._rest_phase = phase

    def _priority_reset_pending(self) -> bool:
        request = self._priority_reset
        return request is not None and request.stage != "completed"

    def _interrupt_rest(self) -> None:
        self._rest_deadline = None
        self._rest_phase = None
        self._return_cancelled = True
        request = self._priority_reset
        if request is not None and request.stage == "blocked":
            request.code = "stopped"
            request.reason = "Reset waiting for explicit Resume"
            request.evidence = None

    @property
    def priority_reset_enabled(self) -> bool:
        return getattr(getattr(self.adapter, "module", None), "priority_reset", False) is True

    def _request_priority_reset(
        self, client_id: str, group: str, speed: float, epoch: str | None, revision: int,
    ) -> dict[str, Any]:
        with self.lock:
            if self.session.shutdown or client_id in self.session.retired:
                raise ManipulationError("retired", "connection retired or manipulation shutting down")
            if group not in {definition.id for definition in self.adapter.list_planning_groups()}:
                raise ManipulationError("rejected", "unknown planning group")
            existing = self._priority_reset
            if existing is not None and self._priority_reset_pending():
                if existing.group == group and self._can_retry_priority_reset():
                    self._start_priority_reset(existing)
                return self._reset_result(existing)
            request = PriorityReset(uuid4().hex, group, speed, retired_task=self.tasks.current)
            self._priority_reset = request
            if epoch is not None:
                self.authority().stop(epoch, revision)
            self._last_reset = None
            self._rest_deadline = None
            self._return_retry_at = None
            self._return_failure = None
            self.tasks.retire()
            self._task_activity = None
            if self.session.cancelling:
                # The outstanding Stop already invalidated the old effects.
                # Preserve its generation and wait for its native outcome.
                request.stage = "blocked"
                request.code = "busy"
                request.reason = "Controlled stop in progress"
            else:
                self.retire()
                self._start_priority_reset(request)
            return self._reset_result(request)

    def _reset_result(self, request: PriorityReset) -> dict[str, Any]:
        result = {"operation_id": request.id, "reset_operation": request.receipt()}
        if request.stage == "completed":
            return {**result, "status": "completed", "message": "Arm settled at Reset"}
        if request.stage == "blocked":
            return {**result, "status": "rejected", "code": request.code,
                    "message": request.reason or "Reset interrupted"}
        return {**result, "status": "accepted"}

    def _start_priority_reset(self, request: PriorityReset) -> None:
        request.stage = "interrupt"
        request.reason = request.code = None
        request.post_open_motion_failed = False
        worker = threading.Thread(
            target=self._run_priority_reset, args=(request,), name="ar-priority-reset", daemon=True,
        )
        self._return_thread = worker
        self._return_cancelled = False
        self._rest_phase = "returning"
        worker.start()

    def _require_priority_reset(self, request: PriorityReset) -> None:
        if request is not self._priority_reset or self.session.shutdown:
            raise ManipulationError("retired", "Reset interrupted")
        protection = self.adapter.protection
        blocked = protection.get("state") in {"paused", "fault"}
        stopped = self.session.stopped or self.session.cancelling or self._return_cancelled
        if stopped and (not blocked or protection.get("resumable") is not False):
            raise ManipulationError("stopped", "Reset waiting for explicit Resume")
        if blocked:
            raise ManipulationError(
                "protection", str(protection.get("reason") or "Motor protection prevents Reset"),
            )

    def _priority_reset_snapshot(self) -> dict[str, Any]:
        if not self.priority_reset_enabled:
            return {}
        result: dict[str, Any] = {"priority_reset": True, "supported_reset_shutdown": True}
        request = self._priority_reset
        if request is not None:
            result["reset_operation"] = request.receipt()
            if request.stage not in {"blocked", "completed"}:
                result["operation"] = "resetting"
        return result

    def _reset_evidence(self, group: str, code: str | None) -> tuple[Any, ...]:
        scene_evidence = getattr(self.adapter.module, "reset_recovery_evidence", None)
        external = (
            scene_evidence() if code == "supported_release_blocked" and callable(scene_evidence)
            else None
        )
        state = self.adapter.get_state()
        try:
            joints = self.fresh(group, state=state).joints
            positions = tuple(round(value, 3) for value in joints.position) if joints else ()
            jaw = self.fresh_gripper(group)
            sample_ts = joints.ts if code == "stale_feedback" and joints else None
        except (ValueError, RuntimeError):
            positions, jaw, sample_ts = (), None, None
        with self.lock:
            return (
                self.session.stopped, self.session.cancelling, self._pending_native is not None,
                self.planning.locked(), self._task_command_lock.locked(),
                self.adapter.protection.get("state"), state.execution_status.name, positions,
                round(jaw[1], 2) if jaw is not None and jaw[1] is not None else None,
                self.adapter.scene_snapshot(), external, sample_ts,
            )

    def _advance_priority_reset(self) -> None:
        with self.lock:
            if not self._can_retry_priority_reset():
                return
            request = self._priority_reset
            assert request is not None
        try:
            evidence = self._reset_evidence(request.group, request.code)
        except (ValueError, RuntimeError, OSError):
            return
        with self.lock:
            if (
                request is self._priority_reset and self._can_retry_priority_reset()
                and request.evidence != evidence
            ):
                self._start_priority_reset(request)

    def _can_retry_priority_reset(self) -> bool:
        request = self._priority_reset
        return (
            request is not None and request.stage == "blocked"
            and self._return_thread is None and not self.session.stopped
            and not self.session.cancelling and not self.session.shutdown
            and self.adapter.protection.get("state") not in {"paused", "fault"}
        )

    def dispatch_motion(self, generation: int, effect: Callable[[], EffectResult]) -> EffectResult:
        """Serialize final native admission against a controlled stop."""
        if not self.priority_reset_enabled:
            return effect()
        with self._effect_dispatch:
            with self.lock:
                if generation != self.session.generation or self.session.stopped:
                    raise ExecutionNotStartedError("retired", "Native effect retired before dispatch")
            return effect()

    def _wait_for_reset_stop(self, request: PriorityReset, after: float) -> None:
        deadline = time.monotonic() + 3
        window = StationaryJointWindow()
        while time.monotonic() < deadline:
            with self.lock:
                self._require_priority_reset(request)
                planning_pending = self.planning.locked() or self._task_command_lock.locked()
                pending = (
                    self._pending_native is not None or planning_pending
                )
            if planning_pending:
                interrupt_planning = getattr(self.adapter, "interrupt_execution_planning", None)
                if callable(interrupt_planning):
                    interrupt_planning()
            state = self.adapter.get_state()
            try:
                joints = self.fresh(request.group, state=state).joints
            except ManipulationError:
                joints = None
            inactive = state.execution_status.name in {
                "IDLE", "NO_EXECUTION", "ABORTED", "CANCELLED", "COMPLETED", "SUCCEEDED", "REJECTED",
            }
            if joints is not None and joints.ts > after and not pending and inactive:
                if window.observe(joints):
                    return
            else:
                window = StationaryJointWindow()
            time.sleep(0.02)
        if pending:
            raise ManipulationError("busy", "Previous arm command is still retiring")
        if not inactive:
            raise ManipulationError("busy", "Native motion has not stopped")
        raise ManipulationError("stale_feedback", "Fresh stationary feedback after controlled stop unavailable")

    def _run_priority_reset(self, request: PriorityReset) -> None:
        try:
            with self.lock:
                self._require_priority_reset(request)
            if not request.interrupted:
                coordinator = self.adapter.module._control_coordinator
                if not self._effect_dispatch.acquire(timeout=3):
                    self.emergency_stop()
                    raise ManipulationError("stopped", "Previous motion dispatch could not be retired")
                try:
                    if request.retired_task is not None:
                        coordinator.task_retire(request.retired_task, retire_all=True)
                    else:
                        coordinator.task_retire()
                    self.clear_following()
                    stopped = self.adapter.cancel()
                    self.adapter.clear_planned_path()
                finally:
                    self._effect_dispatch.release()
                if stopped.status.name in {"UNCERTAIN", "FAULT"}:
                    self.emergency_stop()
                    raise ManipulationError("stopped", "Controlled stop could not be confirmed")
                request.interrupted = True
            with self.lock:
                self._require_priority_reset(request)
                request.stage = "recover"

            def return_to_reset() -> dict[str, Any]:
                with self.lock:
                    self._require_priority_reset(request)
                    request.stage = "return"
                result = self.zero.run(request.actor, request.group, request.speed, False)
                with self.lock:
                    self._require_priority_reset(request)
                    request.stage = "verify"
                return result

            result = self.adapter.module.prepare_commanded_zero(
                request.actor, request.group, None, return_to_reset, speed_scale=request.speed,
            )
            if result.get("status") != "completed":
                raise ManipulationError("supported_release_blocked", result.get("message", "Reset blocked"))
            with self.lock:
                self._require_priority_reset(request)
                request.stage = "completed"
                self._rest_phase = "resting"
        except Exception as exc:  # noqa: BLE001 — recovery failures remain observable
            code = exc.code if isinstance(exc, ManipulationError) else "reset_blocked"
            try:
                evidence = self._reset_evidence(request.group, code)
            except (ValueError, RuntimeError, OSError):
                evidence = None
            with self.lock:
                request.post_open_motion_failed = (
                    request.stage == "return"
                    or (request.stage == "recover" and code == "release_exit_blocked")
                )
                request.stage = "blocked"
                request.code = code
                request.reason = str(exc)
                request.evidence = evidence
            logger.info("Priority Reset blocked", group=request.group, reason=str(exc))
        finally:
            with self.lock:
                if self._return_thread is threading.current_thread():
                    self._return_thread = None
                if self._rest_phase == "returning":
                    self._rest_phase = None

    def _checked_return(
        self, client_id: str, group: str, speed: float, shutdown: bool, *, automatic: bool,
    ) -> dict[str, Any]:
        try:
            worker = threading.current_thread()
            def return_if_current() -> dict[str, Any]:
                with self.lock:
                    if self._return_thread is not worker or self._return_cancelled:
                        raise ManipulationError("retired", "Reset was superseded")
                return self.zero.run(client_id, group, speed, shutdown)

            with self.lock:
                if self._return_cancelled:
                    raise ManipulationError("retired", "Reset was interrupted")
                epoch = self._control_epoch
            prepare = self.adapter.module.prepare_routine_zero
            if not automatic and not shutdown:
                prepare = getattr(self.adapter.module, "prepare_commanded_zero", prepare)
            result = prepare(
                client_id, group, epoch,
                return_if_current,
                speed_scale=min(speed, 0.2) if shutdown else speed,
            )
            with self.lock:
                if self._return_thread is worker and not self._return_cancelled:
                    if result.get("status") == "completed":
                        self._rest_phase = "resting"
                        self._return_retry_at = None
                        self._return_failure = None
                    elif automatic:
                        self._return_failure = result.get("message") or "Automatic return to Reset failed"
                        self._return_retry_at = self._clock() + 5.0
            return cast("dict[str, Any]", result)
        except Exception as exc:
            if not automatic:
                raise
            with self.lock:
                if self._return_thread is worker and not self._return_cancelled:
                    self._return_failure = str(exc)
                    self._return_retry_at = self._clock() + 5.0
            logger.exception("Automatic return to Reset blocked", group=group)
            return {"status": "rejected", "message": str(exc)}
        finally:
            with self.lock:
                if self._return_thread is threading.current_thread():
                    if self._rest_phase == "returning":
                        self._rest_phase = None
                    self._return_thread = None

    def _fresh_motor_temperature(self, protection: dict[str, Any]) -> float | None:
        measured_at = protection.get("observed_at")
        if not isinstance(measured_at, (int, float)) or not (
            0 <= self._clock() - measured_at <= self.config.feedback_max_age_s
        ):
            return None
        temperatures: list[float] = []
        for motor in protection.get("motors", []):
            for key in ("temperature_mos", "temperature_rotor"):
                value = motor.get(key)
                if not isinstance(value, (int, float)) or not math.isfinite(value):
                    return None
                temperatures.append(value)
        return max(temperatures, default=None)

    def _temperatures_cool(self, protection: dict[str, Any]) -> bool:
        temperature = self._fresh_motor_temperature(protection)
        return temperature is not None and temperature <= 55

    def _observe_rest(self, protection: dict[str, Any]) -> None:
        group = getattr(getattr(self.adapter, "module", None), "idle_return_group", None)
        if group is None:
            return
        temperature = self._fresh_motor_temperature(protection)
        hot = (
            protection.get("state") in {"derated", "paused"}
            and protection.get("reason") == "Motor temperature"
        ) or (temperature is not None and temperature >= 62)
        with self.lock:
            self._return_group = group
            active_following = self.session.token is not None or self.following_tail is not None
            following_generation = (
                self.session.generation if hot and active_following and not self.session.stopped else None
            )
            if hot:
                self._cooling = True
            if (
                self._cooling and self._rest_phase == "resting"
                and protection.get("state") == "normal"
                and temperature is not None and temperature <= 55
            ):
                self._cooling = False
        if following_generation is not None:
            self.retire_following(following_generation)
        with self.lock:
            now = self._clock()
            expired = self._rest_deadline is not None and now >= self._rest_deadline
            # A failed return keeps a retry pending without extending the
            # exclusive admission window of the initial idle deadline.
            retry_due = self._return_retry_at is not None and now >= self._return_retry_at
            needs_cooling_return = (
                self._cooling and self._rest_phase != "resting" and self._return_retry_at is None
            )
            if (
                not self.started or not (expired or retry_due or needs_cooling_return)
                or self._priority_reset_pending() or self._return_thread is not None
                or self.session.stopped or self.session.cancelling or self.session.shutdown
                or self.tasks.current is not None or self.operation.id is not None
                or self._pending_native is not None or self.session.owner is not None
                or self.following_tail is not None or self.planning.locked()
                or protection.get("state") in {"paused", "fault"}
            ):
                return
            worker = threading.Thread(
                target=self._checked_return,
                args=("idle-return", group, getattr(self.config, "default_speed_scale", 1.0), False),
                kwargs={"automatic": True}, name="ar-idle-return", daemon=True,
            )
            self._rest_deadline = None
            self._return_retry_at = None
            self._rest_phase = "returning"
            self._return_thread = worker
            self._return_cancelled = False
            worker.start()

    def reserve_task(self, context: TaskContext) -> None:
        with self.lock:
            self.require_owner(context.actor_session, context.group_id)
            if self.operation.id is not None or self._pending_native is not None:
                raise ManipulationError("busy", "native operation pending")
            activity = TaskActivity(
                context, self._rest_phase, self._rest_deadline,
                self._return_retry_at, self._return_failure,
            )
            self._admit_rest_motion()
            self.tasks.reserve(context)
            self._task_activity = activity
            if (
                self._return_thread is threading.current_thread()
                and self._retreat_contact is not None
                and context.group_id == self._retreat_contact.context.group_id
            ):
                self._retreat_contact = replace(
                    self._retreat_contact, context=context, previous_goal=None, can_plan=True,
                    plan_id=None,
                )
            self._last_reset = None
        try:
            self.adapter.module._control_coordinator.task_reserve(context)
        except BaseException:
            with self.lock:
                current = self.tasks.current
                if current is not None and current.identity == context.identity:
                    self.tasks.retire(context)
                    self._task_activity = None
                    self._restore_task_rest(activity)

            # A timed-out reserve may still arrive at the coordinator. Retire
            # this exact identity there, even if its reserve has not yet been
            # delivered; TaskFence remembers retired identities. The finite
            # lease remains the fallback if this cleanup cannot be delivered.
            def retire_uncertain_reservation() -> None:
                try:
                    self.adapter.module._control_coordinator.task_retire(context)
                except Exception:
                    logger.warning("Could not retire uncertain task reservation", exc_info=True)

            threading.Thread(
                target=retire_uncertain_reservation,
                name="dimos-retire-uncertain-task", daemon=True,
            ).start()
            raise

    def heartbeat_task(self, context: TaskContext) -> bool:
        with self.tasks.lock:
            current = self.tasks.current
            if current is None or current.identity != context.identity or time.monotonic() >= current.deadline:
                return False
        if not self.adapter.module._control_coordinator.task_renew(context):
            return False
        return self.tasks.renew(context)

    def _restore_task_rest(self, activity: TaskActivity) -> None:
        if self._rest_deadline is None and self._return_retry_at is None:
            self._rest_phase = activity.rest_phase
            self._rest_deadline = activity.rest_deadline
            self._return_retry_at = activity.return_retry_at
            self._return_failure = activity.return_failure

    def _at_open_reset(self, group: str) -> bool:
        try:
            if not self._reset_jaws_clear(group):
                return False
            actual = self.fresh(group).joints
            target = self.zero.target(group)
            if actual is None or not target.name:
                return False
            stationary = (
                len(actual.velocity) == len(actual.name)
                and all(abs(velocity) < .04 for velocity in actual.velocity)
            )
            joints = dict(zip(actual.name, actual.position, strict=True))
            tolerance = self.config.joint_arrival_tolerance_rad
            return stationary and all(
                abs(joints.get(name, math.inf) - angle) <= tolerance
                for name, angle in zip(target.name, target.position, strict=True)
            )
        except (ValueError, RuntimeError, OSError, StopIteration):
            return False

    def _arm_task_recovery(self, context: TaskContext, termination: TaskTermination) -> None:
        self._return_group = context.group_id
        if termination is TaskTermination.DISCONNECTED and self._return_retry_at is not None:
            return
        delay = 30.0 if termination is TaskTermination.DISCONNECTED else 0.0
        deadline = self._clock() + delay
        if self._rest_deadline is None or self._rest_deadline > deadline:
            self._rest_deadline = deadline
        self._return_retry_at = None
        self._return_failure = None
        logger.info(
            "Automatic return to Reset scheduled after spatial task",
            task_id=context.task_id, task_generation=context.task_generation,
            termination=termination.value,
        )

    def retire_task(
        self, context: TaskContext, termination: TaskTermination | None = None,
    ) -> None:
        with self.lock:
            current = self.tasks.current
            owns_task = current is not None and current.identity == context.identity
            active_trajectory = owns_task and self.operation.id is not None
            activity = self._task_activity
            recover = (
                termination is not None and owns_task and activity is not None
                and activity.context.identity == context.identity
                and getattr(self.adapter.module, "idle_return_group", None) == context.group_id
                and not (self.session.stopped or self.session.cancelling or self.session.shutdown)
                and not self._priority_reset_pending() and self._return_thread is None
            )
            stop_for_recovery = recover and (
                active_trajectory or self._pending_native is not None
                or termination is TaskTermination.DISCONNECTED
            )
            if recover and not stop_for_recovery:
                assert activity is not None and termination is not None
                if activity.motion_generation is not None and not self._at_open_reset(context.group_id):
                    self._arm_task_recovery(context, termination)
                else:
                    self._restore_task_rest(activity)
            if not stop_for_recovery:
                self.tasks.retire(context)
                if owns_task:
                    self._task_activity = None
            generation = self.session.generation
        if stop_for_recovery:
            assert termination is not None
            self.cancel(None, recover_task=(context, termination))
        elif active_trajectory:
            self.emergency_stop(expected_generation=generation)
        else:
            self.adapter.module._control_coordinator.task_retire(context)

    def plan_context(self) -> dict[str, Any]:
        payload = self.adapter.payload
        return {
            "scene_revision": int(
                hashlib.sha256(self.adapter.scene_snapshot()).hexdigest()[:13], 16
            ),
            "attachment_revision": payload.revision if payload is not None else 0,
            "model_signature": hashlib.sha256(
                self.config.model.model.load().xml.encode()
            ).hexdigest(),
        }

    def task_read(self, context: TaskContext, action: str, body: dict[str, Any]) -> Any:
        if action == "task_context":
            with self.tasks.lock:
                current = self.tasks.current
                if current is None or current.identity != context.identity:
                    raise ManipulationError("retired", "task retired")
                self.tasks.require(current)
                return current
        self.tasks.require(context)
        if action == "plan_context":
            return self.plan_context()
        if action == "payload_refinement_scene":
            return self.adapter.scene_snapshot()
        if action == "operation_status":
            return self.snapshot()
        if action == "completed_endpoint_samples":
            with self.lock:
                outcome = self.operation.outcome
                generation = self.session.generation
                if (
                    outcome is None or outcome.id != body.get("operation_id")
                    or outcome.status != "completed" or outcome.phase != "motion"
                    or (outcome.task_id, outcome.task_generation, outcome.group) != (
                        context.task_id, context.task_generation, context.group_id,
                    )
                    or outcome.endpoint_hold_wall_since is None or self.session.stopped
                ):
                    return []
            now = time.time()
            after = max(outcome.endpoint_hold_wall_since, now - self.config.feedback_max_age_s)
            measured = getattr(self.adapter.module, "measured_group_joints", None)
            samples = measured(context.group_id, after) if callable(measured) else [
                joints for joints, _ in self.adapter.module.measured_group_samples(context.group_id, after)
            ]
            with self.lock:
                self.tasks.require(context)
                if (
                    self.operation.outcome is not outcome or generation != self.session.generation
                    or self.session.stopped
                ):
                    return []
            return samples
        if action == "get_state":
            return self.adapter.get_state()
        if action == "gripper_measurement":
            return self.fresh_gripper(context.group_id)
        if action == "payload_identity":
            with self.lock:
                self.tasks.require(context)
                payload = self.adapter.payload
                return None if payload is None else [payload.object_id, payload.revision]
        if action == "gripper_measurements_since":
            history = getattr(self.adapter.module, "_get_group_gripper_measurements_since", None)
            if not callable(history):
                return []
            self.fresh(context.group_id)
            group = self.adapter.module._resolve_gripper_group(context.group_id)
            samples = history(group, body["after_ts"])
            self.tasks.require(context)
            return samples
        if action == "released_contact":
            with self.lock:
                self.tasks.require(context)
                permit = self._retreat_contact
                return permit.geometry.name if permit is not None and permit.context.identity == context.identity else None
        if action == "full_scene_clear_at_feedback":
            feedback = self.fresh(context.group_id).joints
            scene = self.adapter.scene_snapshot()
            collision_free = self.adapter._get_worker(advisory=False).call(
                "check_configuration", feedback, scene=scene,
            )
            context = self.task_read(context, "task_context", {})
            with self.lock:
                if scene != self.adapter.scene_snapshot():
                    raise ManipulationError("retired", "Scene changed during retreat verification")
                self.tasks.require(context)
                permit = self._retreat_contact
                if collision_free and permit is not None and permit.context.identity == context.identity:
                    self._retreat_contact = None
            return bool(collision_free)
        if action == "list_planning_groups":
            return self.adapter.list_planning_groups()
        if action == "measured_group_samples":
            return self.adapter.module.measured_group_samples(
                context.group_id, body.get("after_ts", 0.0)
            )
        if action == "show_grasp_proposals":
            return self.adapter.module.show_grasp_proposals(body["candidates"])
        if action == "report_tracking_failure":
            return self.adapter.module.report_tracking_failure(body["reason"])
        if action == "check_grasp_path":
            result = self.adapter._get_worker(advisory=True).call(
                "evaluate_grasp_contact",
                self.adapter.feedback,
                body["pregrasp"],
                body["grasp"],
                context.group_id,
                scene=self.adapter.scene_snapshot(),
            )
            self.tasks.require(context)
            return result
        raise ValueError("unsupported task observation")

    def _release_contact_links(self, obstacle: Obstacle) -> tuple[str, ...]:
        payload = self.adapter.payload
        if payload is None or obstacle.name != f"placed:{payload.object_id}":
            raise ValueError("Released object does not match the attached payload")
        split, contacts = split_finger_sweeps(self.config.model)
        if split is not self.config.model or not contacts:
            raise ValueError("Released object requires separate finger sweep links")
        return contacts

    def _record_released_obstacle(
        self, context: TaskContext, obstacle: Obstacle, links: tuple[str, ...],
    ) -> None:
        geometry = replace(obstacle, touch_links=())
        if not self.adapter.module._world_monitor.add_obstacle(geometry):
            raise ValueError("Could not register placed object for retreat")
        self._retreat_contact = ReleasedContact(context, geometry, links) if links else None

    def _require_current_release_evidence(self, context: TaskContext) -> None:
        release = self._pending_release
        if release is None or release.context.identity != context.identity:
            return
        if release.scene != self.adapter.scene_snapshot():
            raise ExecutionNotStartedError(
                "release_scene_changed", "Planning scene changed since release was checked",
            )
        try:
            sample = self.fresh(context.group_id).joints
        except ManipulationError as error:
            raise ExecutionNotStartedError("release_start_changed", str(error)) from error
        expected = dict(release.joints)
        actual = dict(zip(sample.name, sample.position, strict=True))
        if actual.keys() != expected.keys() or any(
            not math.isclose(actual[name], target, rel_tol=0, abs_tol=RELEASE_START_TOLERANCE_RAD)
            for name, target in expected.items()
        ):
            raise ExecutionNotStartedError("release_start_changed", "Arm moved since release was checked")

    def _payload_effect(
        self, context: TaskContext, action: str, body: dict[str, Any],
    ) -> dict[str, str]:
        if action == "prepare_payload_release":
            obstacle = body["obstacle"]
            links = self._release_contact_links(obstacle)
            release_start = body.get("release_start")
            if release_start is None:
                sample = self.fresh(context.group_id).joints
                release_start = dict(zip(sample.name, sample.position, strict=True))
            self._pending_release = PendingRelease(
                context, obstacle, self.adapter.payload.revision, links,
                self.adapter.scene_snapshot(), tuple(release_start.items()),
            )
            return {"status": "completed"}
        if action == "confirm_pending_release":
            pending = self._pending_release
            payload = self.adapter.payload
            if (
                pending is None or payload is None or pending.context.group_id != context.group_id
                or pending.opening_dispatched_at is None or pending.revision != payload.revision
                or pending.obstacle.name != f"placed:{payload.object_id}"
            ):
                return {"status": "absent"}
            feedback = self.fresh_gripper(context.group_id)
            if (
                feedback is None or feedback[0] <= pending.opening_dispatched_at
                or feedback[1] is None or not 0.95 <= feedback[1] <= 1
            ):
                raise ManipulationError("supported_release_blocked", "Fresh open jaw feedback unavailable")
            self._record_released_obstacle(context, pending.obstacle, pending.links)
            self.adapter.replace_payload(None)
            self._pending_release = None
            return {"status": "completed", "obstacle": pending.obstacle.name}
        if action == "release_payload":
            obstacle = body["obstacle"]
            contacts = self._release_contact_links(obstacle) if body.get("scoped_finger_retreat") else ()
            self._record_released_obstacle(context, obstacle, contacts)
        expected = body.get("expected_scene")
        if action == "set_payload" and expected is not None and expected != self.adapter.scene_snapshot():
            return {
                "status": "rejected", "code": "payload_context_changed",
                "message": "Native attachment or scene changed during observation",
            }
        self.adapter.replace_payload(body.get("payload"))
        self._pending_release = None
        return {"status": "completed"}

    def task_command(
        self, context: TaskContext, action: str, body: dict[str, Any], *,
        checked_transit: Any = None,
        pickup_geometry: Obstacle | None = None,
    ) -> Any:
        result: Any
        self.tasks.require(context)
        if action == "get_state":
            return self.adapter.get_state()
        if not self._task_command_lock.acquire(blocking=False):
            raise ManipulationError("busy", "task command still pending")
        try:
            self.tasks.require(context)
            if action == "arm_idle_return":
                phase = body.get("phase")
                if phase not in {"ready", "holding"}:
                    raise ValueError("Expected Ready or holding after pickup")
                with self.lock:
                    self.tasks.require(context)
                    if self.operation.id is not None or self._pending_native is not None:
                        raise ManipulationError("busy", "Native operation pending")
                    if phase == "ready":
                        self.adapter.module.require_reset_release(context.group_id)
                    elif self.adapter.payload is None:
                        raise ValueError("Verified pickup attachment is unavailable")
                    if self._rest_deadline is None:
                        self._return_group = context.group_id
                        self._rest_phase = phase
                        self._rest_deadline = self._clock() + 30.0
                    elif self._rest_phase != phase:
                        raise ValueError("This task already armed idle return")
                result = {"status": "completed"}
            elif action in {
                "set_payload", "prepare_payload_release", "release_payload", "confirm_pending_release",
            }:
                with self.tasks.lock:
                    self.tasks.require(context)
                    result = self._payload_effect(context, action, body)
            elif action == "clear_retreat_obstacle":
                name = body["name"]
                if not isinstance(name, str) or not name.startswith("placed:"):
                    raise ValueError("Invalid retreat obstacle")
                self.tasks.effect(
                    context, lambda: self.adapter.module._world_monitor.remove_obstacle(name)
                )
                if self._retreat_contact is not None and self._retreat_contact.geometry.name == name:
                    self._retreat_contact = None
                result = {"status": "completed"}
            elif action == "plan_to_poses":
                result = self.plan_or_evaluate(
                    context.actor_session,
                    context.group_id,
                    "plan",
                    {"speed_scale": getattr(self.config, "default_speed_scale", 1.0), **body},
                    {},
                    None,
                )
                context = self.task_read(context, "task_context", {})
            elif action in {
                "plan_to_joints", "plan_grasp_transit", "plan_absolute_cartesian",
                "plan_retreat_after_release",
            }:
                options: dict[str, Any] = {}
                continuation = None
                prefer_extended = False
                used_extension = False
                if pickup_geometry is not None:
                    if (
                        action not in {"plan_grasp_transit", "plan_absolute_cartesian"}
                        or not pickup_geometry.name.startswith("observed:")
                        or self.adapter.payload is not None
                    ):
                        raise ValueError("Pickup contact requires an unladen selected observation")
                    model, links = split_finger_sweeps(self.config.model)
                    if model is not self.config.model or not links:
                        raise ValueError("Pickup contact requires separate finger sweep links")
                    options["retreat_contact"] = (pickup_geometry.name, links)
                    options["retreat_geometry"] = pickup_geometry
                if action == "plan_retreat_after_release":
                    permit = self._retreat_contact
                    if (
                        permit is None or not permit.can_plan
                        or (permit.context.identity, permit.geometry.name) != (
                            context.identity, body.get("obstacle"),
                        )
                    ):
                        raise ValueError("No released object contact permit for this task")
                    previous_goal = permit.previous_goal
                    if (previous_goal is not None) != (body.get("retreat_extension") is True):
                        raise ValueError("No released object contact permit for this retreat stage")
                    if previous_goal is None:
                        retreat_target = self.pose(body)
                        continuation = replace(permit, previous_goal=retreat_target)
                        prefer_extended = body.get("prefer_extended_retreat") is True
                    else:
                        retreat_target = extend_released_retreat(previous_goal)
                    options["retreat_contact"] = (permit.geometry.name, permit.links)
                    options["retreat_geometry"] = permit.geometry
                self.fresh(context.group_id)
                with self.lock:
                    self.require_owner(context.actor_session, context.group_id)
                    if self.operation.id is not None or self._pending_native is not None:
                        raise ManipulationError("busy", "native operation pending")
                    if action == "plan_retreat_after_release" and self._retreat_contact is not permit:
                        raise ManipulationError("retired", "Released object contact permit changed")
                    if not self.planning.acquire(blocking=False):
                        raise ManipulationError("busy", "planning pending")
                    if action == "plan_retreat_after_release":
                        assert permit is not None
                        reserved_permit = replace(permit, can_plan=False)
                        self._retreat_contact = reserved_permit
                    self.session.generation += 1
                    generation = self.session.generation
                    self.operation.clear()
                plan_accepted = False
                try:
                    if action == "plan_to_joints":
                        targets = {
                            context.group_id: JointState(
                                name=list(body["joints"]),
                                position=list(body["joints"].values()),
                            )
                        }
                        speed = body.get(
                            "speed_scale", getattr(self.config, "default_speed_scale", 1.0)
                        )
                        if checked_transit is None:
                            result_plan = self.adapter.plan_to_joints(targets, speed_scale=speed)
                        else:
                            result_plan = self.adapter._plan(
                                "plan_to_joints", targets, speed_scale=speed,
                                checked_transit=checked_transit,
                            )
                    elif action == "plan_grasp_transit":
                        if checked_transit is not None:
                            options["checked_transit"] = checked_transit
                        result_plan = self.adapter._plan(
                            action,
                            self.pose(body["pregrasp"]),
                            grasp=self.pose(body["grasp"]),
                            planning_group=context.group_id,
                            speed_scale=getattr(self.config, "default_speed_scale", 1.0),
                            **options,
                        )
                    else:
                        if action == "plan_retreat_after_release" and checked_transit is not None and not prefer_extended:
                            options["checked_transit"] = checked_transit
                        target = retreat_target if action == "plan_retreat_after_release" else self.pose(body)
                        retreat_scene = self.adapter.scene_snapshot() if prefer_extended else None
                        result_plan = self.adapter._plan(
                            "plan_absolute_cartesian",
                            extend_released_retreat(target) if prefer_extended else target,
                            planning_group=context.group_id,
                            **options,
                        )
                        if prefer_extended:
                            used_extension = result_plan.succeeded
                            if not used_extension:
                                context = self.task_read(context, "task_context", {})
                                self.fresh(context.group_id)
                                with self.lock:
                                    if (
                                        generation != self.session.generation
                                        or retreat_scene != self.adapter.scene_snapshot()
                                    ):
                                        raise ManipulationError("retired", "Task planning retired")
                                    self.require_owner(context.actor_session, context.group_id)
                                result_plan = self.adapter._plan(
                                    "plan_absolute_cartesian", target,
                                    planning_group=context.group_id, **options,
                                )
                    # Planning is side-effect-free and may take longer than one
                    # lease interval when loading a new payload model. Revalidate
                    # the same reservation against its latest heartbeat.
                    context = self.task_read(context, "task_context", {})
                    result = self.plan_preview(context.group_id, result_plan, None)
                    if used_extension:
                        result["used_retreat_extension"] = True
                    with self.lock:
                        self.tasks.require(context)
                        if generation != self.session.generation:
                            raise ManipulationError("retired", "task planning retired")
                        self.operation.plan = cast("PlanPreview", result)
                        plan_accepted = True
                        if continuation is not None and not used_extension and result_plan.succeeded:
                            self._retreat_contact = replace(continuation, plan_id=result["plan_id"])
                finally:
                    # Planning has no physical side effects. If it did not
                    # produce a retained plan, return this exact reservation
                    # so another checked route can be planned. A replacement
                    # permit or changed generation belongs to newer work.
                    if action == "plan_retreat_after_release":
                        with self.lock:
                            if (not plan_accepted and self._retreat_contact is reserved_permit
                                    and generation == self.session.generation):
                                self._retreat_contact = permit
                    self.planning.release()
            elif action == "execute_retained_plan":
                plan = self.operation.plan
                if (
                    plan is None
                    or plan.get("task_id") != context.task_id
                    or plan.get("task_generation") != context.task_generation
                    or any(plan.get(k) != v for k, v in self.plan_context().items())
                ):
                    return {"status": "rejected", "message": "Task plan context changed"}
                token = trajectory_task_context.set(context)
                try:
                    result = self.execute(context.actor_session, context.group_id, body, None)
                except ExecutionNotStartedError as exc:
                    if exc.code == "pregrasp_start_changed":
                        with self.lock:
                            self.tasks.require(context)
                            permit = self._retreat_contact
                            if (
                                permit is not None and permit.context.identity == context.identity
                                and permit.plan_id == plan["plan_id"] == body.get("plan_id")
                            ):
                                self._retreat_contact = replace(
                                    permit, previous_goal=None, plan_id=None,
                                )
                    return {"status": "rejected", "code": exc.code, "message": str(exc)}
                finally:
                    trajectory_task_context.reset(token)
            elif action == "set_gripper_position":
                self.fresh(context.group_id)
                with self.lock:
                    self.require_owner(context.actor_session, context.group_id)
                    if self._pending_native is not None or self.operation.id is not None:
                        raise ManipulationError("busy", "native command pending")
                    self.session.generation += 1
                    pending = NativeAdmission("task_gripper", self.session.generation)
                    self._pending_native = pending
                try:
                    group = self.adapter.module._resolve_gripper_group(context.group_id)
                    task = self.adapter.module._group_gripper_task(group)
                    if task is None:
                        raise ValueError("no unique native gripper task")
                    def dispatch_gripper() -> dict[str, Any]:
                        self._require_current_release_evidence(context)
                        release = self._pending_release
                        opening_release = (
                            release is not None and release.context.identity == context.identity
                            and body["value"] >= .95
                        )
                        if opening_release and release is not None:
                            # A lost reply leaves a possible effect that Reset can reconcile.
                            self._pending_release = replace(release, opening_dispatched_at=time.time())
                        receipt = self.adapter.module._control_coordinator.task_gripper(
                            context, task, body["value"],
                        )
                        if not receipt["accepted"]:
                            self._pending_release = release
                            return {"status": "rejected"}
                        dispatched_at = receipt["dispatched_at"]
                        if opening_release and release is not None:
                            self._pending_release = replace(release, opening_dispatched_at=dispatched_at)
                        return {"status": "completed", "dispatched_at": dispatched_at}

                    result = self.dispatch_motion(pending.generation, dispatch_gripper)
                except ExecutionNotStartedError as exc:
                    return {"status": "rejected", "code": exc.code, "message": str(exc)}
                finally:
                    with self.lock:
                        if self._pending_native == pending:
                            self._pending_native = None
            else:
                raise ValueError("unsupported trusted task action")
            self.tasks.require(context)
            if isinstance(result, dict) and result.get("status") == "planned":
                result["task_id"] = context.task_id
                result["task_generation"] = context.task_generation
                result.update(self.plan_context())
            return result
        finally:
            self._task_command_lock.release()

    def start(self) -> None:
        with self.lock:
            self.started = True

    @property
    def quiesced(self) -> bool:
        with self.lock:
            return self.session.quiesced

    def authority(self) -> ManipulationAuthorityFence:
        return self._authority

    def heartbeat(self, epoch: str, revision: int, deadline: float) -> None:
        import math

        now = time.monotonic()
        if not epoch or not math.isfinite(deadline) or deadline > now + 1:
            raise ValueError("invalid control-plane heartbeat")
        if deadline <= now:
            return
        with self.lock:
            if epoch in self._retired_control_epochs:
                return
            prior = self._control_epoch
            changed = prior is not None and prior != epoch
        if changed and not self._priority_reset_pending():
            self.emergency_stop()
        with self.lock:
            prior = self._control_epoch
            if epoch in self._retired_control_epochs:
                return
            if prior is not None and prior != epoch:
                self._retired_control_epochs.add(prior)
                self._authority = ManipulationAuthorityFence()
            if prior == epoch and revision < self._control_revision:
                return
            self._control_epoch, self._control_revision = epoch, revision
            self._control_deadline = deadline

    def revoke_authority(
        self, epoch: str, lease: str, revision: int, reason: str = "released"
    ) -> None:
        retire_generation = None
        with self.lock:
            resetting = self._return_thread is not None or self.operation.kind in {"resetting", "parking"}
            if reason == "superseded":
                # An editing lease can retire pending drafts and following.
                # Reset and parking own native motion until completion or Stop.
                if self.authority().supersede(epoch, revision) and not resetting:
                    if self.session.token is not None or self.following_tail:
                        retire_generation = self.session.generation
                    else:
                        self.session.generation += 1
            else:
                was_current = self.authority().lease == lease
                if not self.authority().revoke(epoch, lease, revision):
                    return
                if reason == "target_changed":
                    previous = self._target_retirement
                    floor = (
                        previous.revision
                        if previous is not None and previous.epoch == epoch
                        else -1
                    )
                    self._target_retirement = TargetRetirement(epoch, max(floor, revision))
                if self.session.token is not None and was_current:
                    cached = self._following_target
                    feedback = self.adapter.feedback
                    fresh = feedback is not None and measurement_is_fresh(
                        feedback.ts, time.time(), self.config.feedback_max_age_s
                    )
                    if (
                        reason == "released"
                        and cached is not None
                        and not self.session.stopped
                        and fresh
                    ):
                        group, body, joints, target_revision = cached
                        self.session.retire()
                        self.following_tail = FollowingTail(
                            revision,
                            group,
                            target_revision,
                            epoch,
                            body,
                            joints,
                            time.monotonic(),
                            joint_tolerance=self.config.joint_arrival_tolerance_rad,
                            target_pose=self.pose(body),
                            continuous_joints=frozenset(
                                joint["name"]
                                for joint in (self.descriptor or {}).get("joints", [])
                                if joint.get("kind") == "continuous"
                            ),
                        )
                        self._following_target = None
                    else:
                        retire_generation = self.session.generation
                elif not resetting and reason not in {"released", "target_changed"}:
                    self.session.generation += 1
        if retire_generation is not None:
            self.retire_following(retire_generation)

    def _feedback_faulted(self) -> bool:
        protection = self.adapter.protection
        return protection.get("state") == "fault" and protection.get("resumable") is False

    def fresh(
        self, group: str, *, state: ManipulationSnapshot | None = None,
    ) -> PlanningGroupState:
        if state is None:
            state = self.adapter.get_state()
        observed = state.groups.get(group)
        if observed is None:
            raise ManipulationError("rejected", "unknown planning group")
        if self._feedback_faulted() or observed.joints is None or not measurement_is_fresh(
            observed.joints.ts, time.time(), self.config.feedback_max_age_s
        ):
            raise ManipulationError("stale_feedback", "joint feedback is stale or unavailable")
        return observed

    def fresh_gripper(self, group: str) -> tuple[float, float | None] | None:
        self.fresh(group)
        measurement = self.adapter.gripper_measurements.get(group)
        if measurement is None or not measurement_is_fresh(
            measurement[0], time.time(), self.config.feedback_max_age_s
        ):
            return None
        return measurement

    def reconcile_empty_payload(
        self, group: str, object_id: str, revision: int,
        resting: dict[str, Any] | None = None,
    ) -> bool:
        """Detach after empty jaws or a post-Reset observation of the object on its support."""
        previous = 0.0
        previous_position: float | None = None
        samples = 0
        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline:
            with self.lock, self.tasks.lock:
                payload = self.adapter.payload
                if (
                    self.tasks.current is not None or self.operation.id is not None
                    or self._pending_native is not None or self.session.stopped
                    or self.following_tail is not None
                ):
                    return False
                if payload is not None and (payload.object_id, payload.revision) != (object_id, revision):
                    return False
                try:
                    feedback = self.fresh_gripper(group)
                    if resting is not None and not self._resting_payload_at_reset(group, resting):
                        return False
                except ValueError:
                    return False
                if feedback is None:
                    return False
                ts, value = feedback
                if ts > previous:
                    previous = ts
                    if resting is None:
                        valid = value is not None and 0 <= value <= .005
                    else:
                        valid = value is not None and 0 <= value <= 1 and (
                            previous_position is None or abs(value - previous_position) <= .005
                        )
                    previous_position = value
                    samples = samples + 1 if valid else 0
                if samples == 3:
                    if payload is not None:
                        self.adapter.replace_payload(None)
                    break
            time.sleep(.05)
        else:
            return False
        return True

    def record_reset(self, generation: int, group: str, joints: dict[str, float]) -> None:
        with self.lock:
            self.require_zero_current(generation)
            self._last_reset = (group, time.time(), joints.copy())

    def _resting_payload_at_reset(self, group: str, evidence: dict[str, Any]) -> bool:
        if self._last_reset is None:
            return False
        reset_group, reset_at, expected = self._last_reset
        timestamp = evidence["timestamp"]
        if reset_group != group or not reset_at < timestamp or not -0.1 <= time.time() - timestamp <= 5.0:
            return False
        observed = self.fresh(group)
        tcp = observed.end_effector_pose
        if tcp is None or observed.joints is None:
            return False
        measured = dict(zip(observed.joints.name, observed.joints.position, strict=True))
        error = max(abs(measured.get(joint, math.inf) - goal) for joint, goal in expected.items())
        if not error <= self.config.joint_arrival_tolerance_rad:
            return False
        # The caller supplies points in the native planning frame.
        attached_center = (pose_to_matrix(tcp) @ [*evidence["offset"], 1.0])[:3]
        separation = (math.hypot(*evidence["attached_size"])
                      + math.hypot(*evidence["observed_size"])) / 2
        return math.dist(attached_center, evidence["position"]) > separation

    def target_retired(self, admission: ManipulationAdmission | None) -> bool:
        retirement = self._target_retirement
        return bool(
            admission is not None
            and retirement is not None
            and retirement.epoch == admission.epoch
            and admission.revision <= retirement.revision
        )

    def require_admission(
        self, admission: ManipulationAdmission | None, *, allow_released: bool = False
    ) -> None:
        if admission is None:
            return
        if (
            admission.epoch != self._control_epoch
            or time.monotonic() >= min(admission.deadline, self._control_deadline)
            or not self.authority().current(admission, planning=allow_released)
            or self.target_retired(admission)
        ):
            raise ExecutionNotStartedError("retired", "native command authority retired")

    def require_owner(self, client_id: str, group: str) -> None:
        task = self.tasks.current
        task_owner = task is not None and (task.actor_session, task.group_id) == (client_id, group)
        if (
            (self._priority_reset_pending() or self._return_thread is not None)
            and self._return_thread is not threading.current_thread() and not task_owner
        ):
            raise ManipulationError("busy", "Arm is returning to Reset")
        if task is not None and not task_owner:
            raise ManipulationError("busy", "trusted task owns manipulation")
        if (
            self.session.shutdown
            or client_id in self.session.retired
            or self.session.stopped
            or self.session.cancelling
        ):
            raise ManipulationError("retired", "connection retired or manipulation stopped")
        if self.session.owner not in (None, client_id) or self.session.group_id not in (
            None,
            group,
        ):
            raise ManipulationError(
                "ownership", "manipulation is owned by another connection or group"
            )

    def retire(self) -> None:
        # An in-flight native call retains its slot until its own finally block.

        self.evaluation = None
        self.following_tail = None
        self._following_failure = None
        self._following_target = None
        self.session.retire()
        self.operation.clear()

    def clear_following(self) -> None:
        failures: list[Exception] = []
        for task in self.config.following_tasks.values():
            try:
                self.adapter.task_invoke(task, "clear")
            except Exception as exc:
                logger.exception("Failed to clear manipulation following task", task=task)
                failures.append(exc)
        if failures:
            raise failures[0]

    def retire_following(self, expected_generation: int | None = None) -> bool:
        with self.lock:
            if expected_generation is not None and expected_generation != self.session.generation:
                return False
            self.retire()
            generation = self.session.generation
            pending = NativeAdmission("clear_following", generation)
            self._pending_native = pending
        try:
            with self._effect_dispatch:
                with self.lock:
                    if generation != self.session.generation:
                        return False
                self.clear_following()
        except Exception:
            logger.exception("Following release failed; stopping native manipulation")
            self.emergency_stop()
            raise
        finally:
            with self.lock:
                if self._pending_native == pending:
                    self._pending_native = None
        return True

    def skip_zero(self, shutdown: bool) -> dict[str, Any] | None:
        with self.lock:
            if not shutdown or not (self.session.stopped or self.session.cancelling):
                return None
            self.session.request_shutdown()
            generation = self.session.generation
            quiesce = self.session.stop_confirmed
        if quiesce:
            self.adapter.quiesce()
            with self.lock:
                if generation == self.session.generation:
                    self.session.confirm_quiesced(generation)
        return {
            "status": "skipped",
            "message": "Emergency stop active; automatic motion skipped",
            "quiescent": self.session.quiesced,
        }

    def begin_zero(self, client_id: str, group: str, shutdown: bool) -> int:
        self.fresh(group)
        with self.lock:
            require_release = getattr(getattr(self.adapter, "module", None), "require_reset_release", None)
            if callable(require_release):
                if self.tasks.current is not None or self._pending_native is not None:
                    raise ManipulationError("busy", "Another arm command is pending")
                if self._return_thread is threading.current_thread() and self._return_cancelled:
                    raise ManipulationError("retired", "Reset was interrupted")
                require_release(group)
            if not shutdown or self.priority_reset_enabled:
                self.require_owner(client_id, group)
                if self.operation.id is not None or (
                    shutdown and (self.session.token is not None or self.following_tail is not None)
                ):
                    raise ManipulationError("busy", "execution active or outcome uncertain")
            if not self.planning.acquire(blocking=False):
                raise ManipulationError("busy", "Planning is pending; retry reset")
            self._last_reset = None
            self.retire()
            self.session.claim(client_id, group)
            self.operation.begin(uuid4().hex, "parking" if shutdown else "resetting")
            return self.session.generation

    def require_zero_current(self, generation: int) -> None:
        with self.lock:
            if (
                self.session.generation != generation
                or self.session.stopped
                or self.session.cancelling
            ):
                raise ManipulationError(
                    "ownership", "Reset interrupted by stop or ownership change"
                )

    def confirm_zero_reset(self, generation: int, ready: Any) -> None:
        with self.lock:
            self.require_zero_current(generation)
            if not ready.succeeded:
                self.session.latch_stop()
                raise ValueError(ready.message)

    def quiesce_zero(self, generation: int) -> None:
        with self.lock:
            self.require_zero_current(generation)
            self.session.request_shutdown()
        self.adapter.quiesce()
        with self.lock:
            self.require_zero_current(generation)
            self.session.confirm_quiesced(generation)

    def fail_zero(self, generation: int) -> None:
        with self.lock:
            current = self.session.generation == generation and not self.session.stopped
        if not current:
            return
        try:
            ready = self.adapter.reset()
        except Exception:
            with self.lock:
                if self.session.generation == generation:
                    self.session.latch_stop()
            raise
        with self.lock:
            current = self.session.generation == generation
            if current and not ready.succeeded:
                self.session.latch_stop()

    def finish_zero(self, generation: int) -> None:
        with self.lock:
            if self.session.generation == generation:
                self.retire()
        self.planning.release()

    def retire_for_teardown(self) -> None:
        with self.lock:
            self.started = False
            self.session.stopped = True
            self._interrupt_rest()
            self.retire()

    def dispatch(self, client_id: str, request: dict[str, Any]) -> dict[str, Any]:
        try:
            return self.command(client_id, request)
        except ValueError as exc:
            result = rejection_result(request.get("action"), exc)
            if result["status"] == "infeasible" and request.get("action") == "update":
                self.clear_following()
            if request.get("action") == "prepare_shutdown":
                result["quiescent"] = self.session.quiesced
            return result

    def command(self, client_id: str, request: dict[str, Any]) -> dict[str, Any]:
        # Validate again at the domain boundary, including direct RPC callers.
        message = decode_request({**request, "request_id": "domain"})
        action, group, body = message.action, message.group_id, message.payload
        with self.lock:
            priority = action == "reset_joints" and self.priority_reset_enabled
            if "authority_epoch" in request and (
                request["authority_epoch"] != self._control_epoch
                or (not priority and time.monotonic() >= self._control_deadline)
            ):
                raise ManipulationError("retired", "control plane retired")
            if not priority and action not in {"cancel", "resume"} and (
                self._priority_reset_pending()
                or self._return_thread is not None
                or (
                    action in {"acquire", "update", "gripper", "execute", "reset_joints", "prepare_shutdown"}
                    and self._rest_deadline is not None and self._clock() >= self._rest_deadline
                )
            ):
                raise ManipulationError("busy", "Arm is returning to Reset")
            if not priority and self.tasks.current is not None and action != "cancel":
                raise ManipulationError("busy", "trusted task owns manipulation")
            if getattr(self.adapter, "payload", None) is not None and action in {"acquire", "update", "gripper"}:
                raise ManipulationError("rejected", "Use checked placement while holding an object")
            prior_lease = self.authority().lease
            admission = None if priority else self.authority().admit(request)
            handover = admission is not None and (
                self.following_tail is not None
                or (prior_lease != admission.lease and self.session.token is not None)
            )
            generation = self.session.generation
        if priority:
            return self._request_priority_reset(
                client_id, group, body["speed_scale"], request.get("authority_epoch"),
                request.get("authority_revision", -1),
            )
        if handover and not self.retire_following(generation):
            raise ManipulationError("retired", "handover retired")
        if action in {"reset_joints", "prepare_shutdown"}:
            shutdown = action == "prepare_shutdown"
            if shutdown and self.priority_reset_enabled:
                return self.zero.stop_at_supported_reset(client_id, group)
            prepare = getattr(getattr(self.adapter, "module", None), "prepare_routine_zero", None)
            if callable(prepare) and not (shutdown and (self.session.stopped or self.session.cancelling)):
                with self.lock:
                    self.require_owner(client_id, group)
                    if (
                        self._return_thread is not None or self.tasks.current is not None
                        or self.operation.id is not None or self._pending_native is not None
                    ):
                        raise ManipulationError("busy", "Another arm command is pending")
                    if self._rest_deadline is not None and self._clock() >= self._rest_deadline:
                        raise ManipulationError("busy", "Arm is returning to Reset")
                    self._rest_deadline = None
                    self._return_retry_at = None
                    self._rest_phase = "returning"
                    self._return_thread = threading.current_thread()
                    self._return_cancelled = False
                return self._checked_return(
                    client_id, group, body["speed_scale"], shutdown, automatic=False,
                )
            return self.zero.run(client_id, group, body["speed_scale"], shutdown)
        if action == "update":
            return self.update(client_id, group, body, admission=admission)
        if action == "cancel":
            return self.cancel(client_id)
        if action == "execute":
            return self.execute(client_id, group, body, admission)
        if action == "release":
            with self.lock:
                self.require_owner(client_id, group)
                if self.session.owner != client_id or self.session.token != body["token"]:
                    raise ManipulationError("retired", "following token retired")
                generation = self.session.generation
            if not self.retire_following(generation):
                raise ManipulationError("retired", "following token retired")
            return {"status": "released"}
        if action in {"acquire", "gripper", "resume"}:
            return self.native_command(client_id, group, action, body, admission)
        return self.plan_or_evaluate(client_id, group, action, body, request, admission)

    def cancel(
        self,
        client_id: str | None,
        *,
        epoch: str | None = None,
        revision: int | None = None,
        preserve_idle: bool = False,
        recover_task: tuple[TaskContext, TaskTermination] | None = None,
    ) -> dict[str, Any]:
        with self.lock:
            task = self.tasks.current
            if recover_task is not None and (
                task is None or task.identity != recover_task[0].identity
                or self.session.stopped or self.session.cancelling or self.session.shutdown
            ):
                return {"status": "aborted", "message": "Task recovery was superseded"}
            if (
                client_id is not None and self.session.owner not in (None, client_id)
                and self._return_thread is None
            ):
                raise ManipulationError("ownership", "cannot cancel another owner's operation")
            if epoch is not None and revision is not None:
                if epoch != self._control_epoch or revision < self.authority().revision:
                    raise ManipulationError("retired", "controlled stop authority retired")
                self.authority().stop(epoch, revision)
            if preserve_idle and self.session.shutdown and self.session.quiesced:
                return {"status": "aborted", "message": "Arm already quiescent for shutdown"}
            if (
                preserve_idle and (self._rest_deadline is not None or self._return_retry_at is not None)
                and self._return_thread is None and self.tasks.current is None
                and self.operation.id is None and self._pending_native is None
                and self.session.token is None and self.following_tail is None
            ):
                # Invalidate the editor's advisory work while preserving the robot's idle hold.
                self.retire()
                return {"status": "aborted", "message": "Arm already idle"}
            auto_return = preserve_idle and getattr(getattr(self.adapter, "module", None), "idle_return_group", None) is not None
            if auto_return and (self._return_thread is not None or self._priority_reset_pending()):
                return {"status": "aborted", "message": "Reset recovery remains active"}
            return_interrupted = self._return_thread is not None or self._priority_reset_pending()
            reset = self._priority_reset
            activity = self._task_activity
            self.tasks.retire()
            self._task_activity = None
            self._interrupt_rest()
            was_stopped = self.session.begin_cancel()
            self.retire()
            generation = self.session.generation
            if recover_task is not None and recover_task[1] is not TaskTermination.DISCONNECTED:
                # The scheduler will wait for a confirmed stop and native feedback.
                self._arm_task_recovery(*recover_task)
        try:
            with self._effect_dispatch:
                with self.lock:
                    if generation != self.session.generation:
                        raise ManipulationError("retired", "Controlled stop was superseded")
                if task is not None:
                    self.adapter.module._control_coordinator.task_retire(task)
                self.clear_following()
                result = self.adapter.cancel()
        finally:
            with self.lock:
                if generation == self.session.generation:
                    self.session.cancelling = False
        with self.lock:
            confirmed = result.status.name not in {"UNCERTAIN", "FAULT"}
            self.session.finish_cancel(
                generation,
                # A confirmed controlled cancel does not latch a new stop.
                # Preserve any pre-existing emergency/protection stop, and
                # retain the latch when native cancellation is unconfirmed.
                was_stopped=was_stopped or self._cooling or (
                    return_interrupted and (
                        client_id is None or self.adapter.protection.get("state") in {"paused", "fault"}
                    )
                ),
                confirmed=confirmed,
            )
            # A confirmed operator Stop retires the Reset it interrupted.
            # A new command may proceed after its worker exits; protection,
            # unconfirmed cancellation, and disconnect retain recovery.
            if (
                confirmed and client_id is not None and reset is not None and not self._cooling
                and not self.session.stopped
                and self._priority_reset is reset and self.session.generation == generation
                and self.adapter.protection.get("state") not in {"paused", "fault"}
            ):
                self._priority_reset = None
                self._return_group = reset.group
                self._rest_deadline = self._clock() + 30.0
            if (
                auto_return and confirmed and not self.session.stopped and not self.session.shutdown
                and self.session.generation == generation
            ):
                self._rest_deadline = self._clock() + 30.0
            if (
                client_id is not None and task is not None and confirmed
                and not self.session.stopped and not self.session.shutdown
                and self.session.generation == generation
                and getattr(self.adapter.module, "idle_return_group", None) is not None
            ):
                self._arm_task_recovery(task, TaskTermination.DISCONNECTED)
            if (
                recover_task is not None and recover_task[1] is TaskTermination.DISCONNECTED
                and confirmed and not self.session.stopped and not self.session.shutdown
                and self.session.generation == generation
            ):
                if activity is not None:
                    self._restore_task_rest(activity)
                self._arm_task_recovery(*recover_task)
        return {"status": result.status.name.lower(), "message": result.message}

    def _reset_jaws_clear(self, group: str) -> bool:
        if getattr(self.adapter, "payload", None) is not None:
            return False
        try:
            measurement = self.fresh_gripper(group)
        except (ValueError, RuntimeError, OSError):
            return False
        return (
            measurement is not None and measurement[1] is not None
            and .95 <= measurement[1] <= 1
        )

    def plan_or_evaluate(
        self,
        client_id: str,
        group: str,
        action: str,
        body: dict[str, Any],
        request: dict[str, Any],
        admission: ManipulationAdmission | None,
    ) -> dict[str, Any]:
        self.fresh(group)
        execution = self.adapter.get_state().execution_status.name
        with self.lock:
            self.require_owner(client_id, group)
            if self._pending_native is not None and action != "evaluate":
                raise ManipulationError("busy", "native command pending")
            if self.operation.id is not None:
                raise ManipulationError("stopped", "execution active or outcome uncertain")
            if self.session.token is not None and action != "evaluate":
                raise ManipulationError("rejected", "release following before another operation")
            if execution in {"ACCEPTED", "EXECUTING", "UNCERTAIN", "FAULT"}:
                raise ManipulationError("stopped", "execution active or outcome uncertain")
            # Reserve advisory work before changing ownership, plan, or generation.
            # A rejected concurrent request must not retire the request already running.
            planning_lock = self.evaluation_planning if action == "evaluate" else self.planning
            if not planning_lock.acquire(blocking=False):
                raise ManipulationError("busy", "evaluation or planning already pending")
            self._following_failure = None
            if action == "plan":
                self.operation.clear()
                self.session.generation += 1
            epoch = self.session.generation
        try:
            result_body = (
                self.evaluate_pose(group, body)
                if action == "evaluate"
                else self.plan_pose(group, body, admission)
            )
            with self.lock:
                target_retired = self.target_retired(admission)
                generation_changed = epoch != self.session.generation
                client_retired = client_id in self.session.retired
                authority_changed = (
                    admission is not None and self.authority().epoch != admission.epoch
                )
                plan_retired = action == "plan" and (
                    target_retired
                    or (
                        admission is not None
                        and not self.authority().current(admission, planning=True)
                    )
                )
                request_retired = (
                    generation_changed or client_retired or authority_changed or plan_retired
                )
                if not request_retired:
                    if (
                        action == "evaluate"
                        and result_body["status"] == "feasible"
                        and result_body["joints"] is not None
                        and admission is not None
                        and not target_retired
                        and request.get("advisory_current", True)
                        and self.authority().current(admission)
                    ):
                        self.evaluation = CachedEvaluation(
                            group,
                            admission.target_revision,
                            result_body["joints"],
                            result_body["pose"],
                        )
                    if action == "plan":
                        if "final_gripper" in body:
                            result_body["final_gripper"] = body["final_gripper"]
                        self.operation.plan = cast("PlanPreview", result_body)
            if request_retired:
                if action == "plan":
                    self.adapter.clear_planned_path()
                raise ManipulationError("retired", "request retired")
            return result_body
        finally:
            planning_lock.release()

    def evaluate_pose(self, group: str, body: dict[str, Any]) -> dict[str, Any]:
        if not self.adapter.ready:
            raise ManipulationError("rejected", "planning model unavailable")
        evaluation = self.adapter.evaluate(group, self.pose(body))
        return {
            "status": "feasible" if evaluation.success else "infeasible",
            "sample_pose": {"position": body["position"], "orientation": body["orientation"]},
            **(
                {"code": self.adapter.evaluation_code(evaluation)} if not evaluation.success else {}
            ),
            "message": evaluation.message,
            "joints": self.joints(evaluation.target_joints),
            "pose": self.pose_wire(evaluation.group_poses.get(group)),
        }

    def plan_pose(
        self, group: str, body: dict[str, Any], admission: ManipulationAdmission | None
    ) -> dict[str, Any]:
        planned = self.adapter.plan_to_poses(
            {group: self.pose(body)}, speed_scale=body["speed_scale"]
        )
        return self.plan_preview(group, planned, admission)

    def plan_preview(
        self, group: str, planned: Any, admission: ManipulationAdmission | None
    ) -> dict[str, Any]:
        if not planned.succeeded or planned.plan is None:
            raise ValueError(planned.message)
        plan = planned.plan
        trajectory = plan.trajectory
        if len(trajectory.points) > 8192:
            self.adapter.clear_planned_path()
            raise ManipulationError("rejected", "trajectory exceeds bounded preview size")
        return {
            "status": "planned",
            "group_id": group,
            **({"target_revision": admission.target_revision} if admission else {}),
            "plan_id": plan.plan_id,
            "joint_names": list(trajectory.joint_names),
            "trajectory": [
                {"time": p.time_from_start, "positions": list(p.positions)}
                for p in trajectory.points
            ],
            "duration": trajectory.duration,
            "pose": self.pose_wire(
                self.adapter.endpoint_pose(
                    group,
                    dict(
                        zip(
                            trajectory.joint_names,
                            trajectory.points[-1].positions,
                            strict=True,
                        )
                    ),
                )
            ),
        }

    def native_command(
        self,
        client_id: str,
        group: str,
        action: str,
        body: dict[str, Any],
        admission: ManipulationAdmission | None,
    ) -> dict[str, Any]:
        self.fresh(group)
        execution = self.adapter.get_state().execution_status.name
        with self.lock:
            self.require_admission(admission)
            if self._pending_native is not None:
                raise ManipulationError("busy", "native command pending")
            if action == "resume":
                if client_id in self.session.retired or self._pending_native is not None:
                    raise ManipulationError("retired", "connection retired or command pending")
                if not self.session.stopped or self.session.owner is not None:
                    raise ManipulationError(
                        "ownership", "resume requires stopped, unowned manipulation"
                    )
                if self._cooling and not self._temperatures_cool(self.adapter.protection):
                    raise ManipulationError("protection", "Wait for fresh motor readings at or below 55 °C")
                if not self.session.stop_confirmed:
                    raise ManipulationError("stopped", "stop was not confirmed")
            else:
                self.require_owner(client_id, group)
                if self.operation.id is not None:
                    raise ManipulationError("stopped", "execution active or outcome uncertain")
                if action == "acquire":
                    if self.session.token is not None:
                        raise ManipulationError(
                            "rejected", "release following before another operation"
                        )
                    if execution in {"ACCEPTED", "EXECUTING", "UNCERTAIN", "FAULT"}:
                        raise ManipulationError("stopped", "execution active or outcome uncertain")
                    if group not in self.config.following_tasks:
                        raise ManipulationError(
                            "rejected", "following is unavailable for this group"
                        )
                if action == "gripper":
                    self.operation.outcome = None
                    self.operation.plan = None
            if self._return_thread is not None:
                raise ManipulationError("busy", "Arm is returning to Reset")
            if action != "resume":
                self._admit_rest_motion(phase="manual_idle")
            self.session.generation += 1
            generation = self.session.generation
            self._pending_native = NativeAdmission(action, generation)
        try:
            if action == "resume":
                result = self.adapter.reset()
                if not result.succeeded:
                    raise ValueError(result.message)
                with self._effect_dispatch, self._stop_dispatch:
                    with self.lock:
                        if generation != self.session.generation:
                            raise ManipulationError("retired", "resume retired by stop")
                        if self._cooling and self.adapter.protection.get("state") != "normal":
                            raise ManipulationError("protection", "Wait for normal motor protection")
                        self.require_admission(admission)
                    if self.adapter.set_estop(False) is False:
                        self.adapter.set_estop(True)
                        raise ManipulationError("stopped", "native resume was not confirmed")
                    with self.lock:
                        if generation == self.session.generation:
                            self.session.resume()
                            self._following_failure = None
                            return {"status": "resumed"}
                    self.adapter.set_estop(True)
                    raise ManipulationError("retired", "resume retired by stop")
            elif action == "gripper":
                self.adapter.clear_planned_path()
                result = self.dispatch_motion(
                    generation,
                    lambda: self.adapter.set_gripper_position(body["value"], planning_group=group),
                )
            else:
                result = self.adapter.cancel()
            with self.lock:
                current = generation == self.session.generation
                if current:
                    if action == "gripper":
                        return {
                            "status": "completed" if result.succeeded else "rejected",
                            "message": result.message,
                        }
                    if result.status.name in {"UNCERTAIN", "FAULT"}:
                        self.session.latch_stop()
                        raise ManipulationError("rejected", "could not retire prior motion")
                    self.operation.clear()
                    self._following_failure = None
                    self._following_target = None
                    self.session.acquire_following(
                        client_id, group, uuid4().hex, now=time.monotonic()
                    )
                    return {"status": "acquired", "token": self.session.token}
            raise ManipulationError("retired", "native command retired")
        finally:
            with self.lock:
                if self._pending_native == (action, generation):
                    self._pending_native = None

    def execute(
        self,
        client_id: str,
        group: str,
        body: dict[str, Any],
        admission: ManipulationAdmission | None,
    ) -> dict[str, Any]:
        state = self.adapter.get_state()
        self.fresh(group, state=state)
        execution = state.execution_status.name
        with self.lock:
            self.require_owner(client_id, group)
            if self._pending_native is not None:
                raise ManipulationError("busy", "native command pending")
            if self.operation.id is not None or self.session.token is not None:
                raise ManipulationError("stopped", "execution active or following not released")
            if execution in {"ACCEPTED", "EXECUTING", "UNCERTAIN", "FAULT"}:
                raise ManipulationError("stopped", "execution active or outcome uncertain")
            plan = self.operation.plan
            if (
                plan is None
                or plan["plan_id"] != body["plan_id"]
                or plan.get("group_id", group) != group
                or (
                    admission is not None
                    and plan.get("target_revision") != admission.target_revision
                )
            ):
                raise ManipulationError("retired", "reviewed plan was retired or replaced")
            if trajectory_task_context.get() is None:
                self._admit_rest_motion(phase="manual_idle")
            self.session.generation += 1
            generation = self.session.generation
            self.operation.begin(uuid4().hex, "executing", admitting=True)
        try:
            endpoint = dict(
                zip(plan["joint_names"], plan["trajectory"][-1]["positions"], strict=True)
            )
            endpoint_pose = self.adapter.endpoint_pose(group, endpoint)
            with self.lock:
                if generation != self.session.generation or self.session.stopped:
                    raise ExecutionNotStartedError("retired", "execution admission retired")
                self.require_admission(admission, allow_released=True)
                task_context = trajectory_task_context.get()
                if task_context is not None:
                    try:
                        self.tasks.require(task_context)
                    except ValueError as exc:
                        raise ExecutionNotStartedError("retired", str(exc)) from exc
            result = self.dispatch_motion(
                generation, lambda: self.adapter.execute(blocking=False, plan_id=body["plan_id"]),
            )
        except ExecutionNotStartedError:
            with self.lock:
                if generation == self.session.generation:
                    self.operation.clear()
            raise
        except Exception:
            with self.lock:
                current = generation == self.session.generation
            if current:
                self.emergency_stop(expected_generation=generation)
            raise
        if result.status.name in {"UNCERTAIN", "FAULT"}:
            self.emergency_stop(expected_generation=generation)
            return {
                "status": result.status.name.lower(),
                "message": result.message,
                "operation": None,
                "operation_id": None,
            }
        with self.lock:
            if generation != self.session.generation or self.session.stopped:
                raise ManipulationError("retired", "execution admission retired")
            if result.status.name in {"ACCEPTED", "COMPLETED"}:
                activity = self._task_activity
                if (
                    task_context is not None and activity is not None
                    and activity.context.identity == task_context.identity
                ):
                    activity.motion_generation = generation
                self.operation.confirm_execution(
                    group, endpoint_pose, endpoint, now=time.monotonic()
                )
            else:
                self.operation.reject_execution()
            return {
                "status": result.status.name.lower(),
                "message": result.message,
                "operation": None,
                "operation_id": self.operation.id,
            }

    def update(
        self,
        client_id: str,
        group: str,
        body: dict[str, Any],
        *,
        admission: ManipulationAdmission | None = None,
    ) -> dict[str, Any]:
        with self.lock:
            self.require_owner(client_id, group)
            feedback = self.adapter.feedback
            if feedback is None or not measurement_is_fresh(
                feedback.ts, time.time(), self.config.feedback_max_age_s
            ):
                raise ManipulationError("stale_feedback", "joint feedback is stale or unavailable")
            if self.session.token != body["token"] or self.session.owner != client_id:
                return {
                    "status": "rejected",
                    "code": "retired",
                    "message": "Following retired",
                    "sequence": body["sequence"],
                }
            if (
                body["sequence"] <= self.session.sequence
                or not -0.1 <= time.time() - body["ts"] <= 0.5
            ):
                return {"status": "following", "code": "stale_target", "sequence": body["sequence"]}
            epoch = self.session.generation
            key = (*body["position"], *body["orientation"])
            self.session.accept_sample(body["sequence"], key, now=time.monotonic())
            if key == self.session.rejected_key:
                return {"status": "following", "sequence": body["sequence"]}
        with self.lock:
            if (
                epoch != self.session.generation
                or self.session.stopped
                or (admission is not None and not self.authority().current(admission))
            ):
                return {"status": "rejected", "sequence": body["sequence"], "code": "retired"}
            if time.time() - body["ts"] > 0.5:
                return {"status": "following"}
        task = self.config.following_tasks[group]
        failure = self.dispatch_motion(
            epoch,
            lambda: self.adapter.task_invoke(
                task, "set_target",
                {"pose": self.pose(body), "value": body["speed_scale"], "t_now": None},
            ),
        )
        with self.lock:
            if epoch != self.session.generation or self.session.stopped:
                return {"status": "rejected", "sequence": body["sequence"], "code": "retired"}
        if isinstance(failure, dict) and failure.get("message"):
            return {"status": "infeasible", "sequence": body["sequence"], **failure}
        if isinstance(failure, str) and failure:
            return {
                "status": "infeasible",
                "sequence": body["sequence"],
                "code": "ik_failed",
                "message": failure,
            }
        return {"status": "following", "sequence": body["sequence"]}

    def evaluate_following(self, client_id: str, request: dict[str, Any]) -> dict[str, Any]:
        body = decode_request({**request, "action": "update", "request_id": "advisory"}).payload
        group = request["group_id"]
        with self.lock:
            self.require_owner(client_id, group)
            if self.session.owner != client_id or self.session.token != body["token"]:
                return {"status": "following", "code": "retired"}
            epoch = self.session.generation
        try:
            evaluation = self.adapter.evaluate(group, self.pose(body))
            result = {
                "status": "feasible" if evaluation.success else "infeasible",
                "message": evaluation.message,
                "joints": self.joints(evaluation.target_joints),
                "pose": self.pose_wire(evaluation.group_poses.get(group)),
            }
            if not evaluation.success:
                result["code"] = self.adapter.evaluation_code(evaluation)
        except Exception as exc:  # noqa: BLE001 — native IK failures become advisory wire results
            result = {
                "status": "infeasible",
                "code": spatial_error_code(str(exc), "ik_failed"),
                "message": str(exc),
            }
        validated = None
        rejected = False
        with self.lock:
            if epoch != self.session.generation or self.session.token != body["token"]:
                return {"status": "following", "code": "retired"}
            key = (*body["position"], *body["orientation"])
            if (
                result["status"] == "feasible"
                and self.session.target_key == key
                and result.get("joints")
            ):
                self.session.rejected_key = None
                self._following_target = FollowingTarget(
                    group,
                    dict(body),
                    result["joints"],
                    self.authority().target_revision,
                )
                pose = self.pose(body)
                native_key = [
                    pose.x,
                    pose.y,
                    pose.z,
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                ]
                validated = {"key": native_key, "joints": result["joints"]}
            if result["status"] == "infeasible" and self.session.target_key == key:
                self.session.rejected_key = key
                rejected = True
        if validated is not None:
            self.adapter.task_invoke(
                self.config.following_tasks[group], "set_validated_target", validated
            )
        if rejected:
            self.clear_following()
        with self.lock:
            if epoch != self.session.generation:
                return {"status": "following", "code": "retired"}
        return result

    def pose(self, body: dict[str, Any]) -> PoseStamped:
        position, orientation = self.config.wire_from_world.transform(
            body["position"], body["orientation"], inverse=True
        )
        return PoseStamped(
            ts=time.time(),
            frame_id="world",
            position=position,
            orientation=orientation,
        )

    def pose_wire(self, pose: Any) -> dict[str, Any] | None:
        if pose is None:
            return None
        position, orientation = self.config.wire_from_world.transform(
            [pose.x, pose.y, pose.z],
            [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
        )
        return {"position": position, "orientation": orientation}

    @staticmethod
    def joints(joints: Any) -> dict[str, float] | None:
        return None if joints is None else dict(zip(joints.name, joints.position, strict=True))

    def snapshot(self, *, include_bulk: bool = True) -> dict[str, Any]:
        if not self.started or not self.adapter.ready:
            return {"available": False, "message": "Manipulation runtime is starting"}
        feedback = self.adapter.feedback
        if feedback is None or not measurement_is_fresh(
            feedback.ts, time.time(), self.config.feedback_max_age_s
        ):
            protection = self.adapter.protection
            faulted = isinstance(protection, dict) and protection.get("state") in {
                "paused",
                "fault",
            }
            with self.lock:
                return {
                    "available": False,
                    "message": "Waiting for arm feedback",
                    "protection": protection,
                    "stopped": self.session.stopped or faulted,
                    "stop_confirmed": self.session.stop_confirmed,
                    **self._priority_reset_snapshot(),
                }
        state = self.adapter.get_state()
        feedback_faulted = self._feedback_faulted()
        groups = self.adapter.list_planning_groups()
        if self.descriptor is None:
            display_model = getattr(self.config, "display_model", None) or self.config.model.model
            self.descriptor = describe_model(
                display_model.load().xml,
                self.config.model_asset_url,
                visual_profile=self.config.model_visual_profile,
                gripper_open_at_lower=self.config.gripper_open_at_lower,
                gripper_joint_names=self.config.gripper_joint_names,
            )
            if signature := getattr(self.config, "model_asset_signature", None):
                self.descriptor["visual_signature"] = signature
        with self.lock:
            goal = self.session.target_key
            tracking = (
                self.adapter.following_status.get(self.session.group_id)
                if self.session.group_id is not None
                else None
            )
            at_target = False
            if (
                goal
                and isinstance(tracking, dict)
                and tracking.get("arrived")
                and time.monotonic() - self.adapter.following_status_at < 0.3
            ):
                native = self.pose({"position": goal[:3], "orientation": goal[3:]})
                key = [
                    native.x,
                    native.y,
                    native.z,
                    native.orientation.x,
                    native.orientation.y,
                    native.orientation.z,
                    native.orientation.w,
                ]
                at_target = tracking.get("target_key") is not None and all(
                    abs(a - b) < 1e-6 for a, b in zip(key, tracking["target_key"], strict=True)
                )
            tail = self.following_tail
            result: dict[str, Any] = {
                "available": True,
                "simulated": bool(global_config.simulation),
                "protection": self.adapter.protection,
                "ts": time.time(),
                "model": self.descriptor,
                "root_pose": (
                    self.pose_wire(self.config.model.base_pose)
                    if getattr(self.config, "model", None) is not None
                    and getattr(self.config.model, "base_pose", None) is not None
                    else self.config.wire_from_world.model_dump()
                ),
                "groups": [
                    {
                        "id": g.id,
                        "joint_names": list(g.joint_names),
                        "base_frame": g.base_frame,
                        "tip_frame": g.tip_frame,
                        "has_gripper": g.has_gripper,
                        "following": g.id in self.config.following_tasks,
                    }
                    for g in groups
                ],
                "observations": {
                    key: {
                        "joints": self.joints(value.joints),
                        "measured_at": value.joints.ts if value.joints and not feedback_faulted else None,
                        "pose": self.pose_wire(value.end_effector_pose),
                        "gripper": jaw[1],
                        "gripper_measured_at": (
                            jaw[0]
                            if not feedback_faulted and jaw[1] is not None
                            and measurement_is_fresh(jaw[0], time.time(), self.config.feedback_max_age_s)
                            else None
                        ),
                        "gripper_target": self.adapter.gripper_target,
                        "joint_velocities": dict(
                            zip(value.joints.name, value.joints.velocity, strict=True)
                        )
                        if value.joints and getattr(value.joints, "velocity", None)
                        else {},
                    }
                    for key, value in state.groups.items()
                    for jaw in (self.adapter.gripper_measurements.get(key, (0.0, None)),)
                },
                "execution": "aborted"
                if self.operation.failed_id
                else "completed"
                if self.operation.completed_id
                else "executing"
                if self.operation.id
                and (
                    self.operation.admitting
                    or self.operation.phase == "gripper"
                    or state.execution_status.name == "COMPLETED"
                )
                else state.execution_status.name.lower()
                if self.operation.id
                else "idle",
                "execution_phase": self.operation.published_phase,
                "message": self.operation.gripper_error
                or self._following_failure
                or self._return_failure
                or (self.adapter.protection or {}).get("reason")
                or state.error,
                "owner": self.session.owner,
                "following": self.session.token is not None,
                "following_at_target": at_target,
                "following_goal": {"position": list(goal[:3]), "orientation": list(goal[3:])}
                if goal
                else None,
                "following_tail": (tail.wire() if tail is not None else None),
                "evaluation": self.evaluation.wire() if self.evaluation is not None else None,
                "stopped": self.session.stopped,
                "stop_confirmed": self.session.stop_confirmed,
                "confirmed_estop": self._estop_admission
                if self.session.stopped and self.session.stop_confirmed
                else None,
                "plan": self.operation.plan,
                "operation": self.operation.kind
                if self.operation.kind in {"resetting", "parking"}
                else None,
                "operation_id": self.operation.id
                or self.operation.completed_id
                or self.operation.failed_id,
            }

            result.update(self._priority_reset_snapshot())
            phase = self._rest_phase
            manual_motion_pending = phase == "manual_idle" and (
                self.operation.id is not None or self._pending_native is not None
                or self.session.token is not None or self.following_tail is not None
            )
            if phase is not None and not manual_motion_pending:
                result["rest_phase"] = phase

        if not include_bulk:
            model = result.pop("model")
            result["model_revision"] = model["revision"]
            plan = result.pop("plan")
            result["plan_revision"] = plan["plan_id"] if plan is not None else None
            result["plan_metadata"] = (
                {key: value for key, value in plan.items() if key != "trajectory"}
                if plan is not None
                else None
            )
        return result

    def asset(self, kind: str, revision: str) -> dict[str, Any] | None:
        with self.lock:
            value = (
                self.descriptor
                if kind == "model"
                else self.operation.plan
                if kind == "plan"
                else None
            )
            identity = "revision" if kind == "model" else "plan_id"
            return (
                cast("dict[str, Any]", value)
                if value is not None and value.get(identity) == revision
                else None
            )

    def suspend(self, client_id: str, deadline: float, token: str | None = None) -> None:
        with self.lock:
            now = time.monotonic()
            if (
                self.session.owner != client_id
                or token is None
                or self.session.token != token
                or not now < deadline <= now + 2.05
            ):
                return
            generation = self.session.generation
        # Recovery reserves editing authority on the server, never motion.
        # A fresh native token is required after the transport returns.
        self.retire_following(generation)

    def disconnect(self, client_id: str) -> None:
        with self.lock:
            self.session.retire_client(client_id)
            owned = self.session.owner == client_id and self.session.token is not None
            generation = self.session.generation
        if owned:
            # A lost editor retires only its following generation. Accepted
            # executions belong to the robot, and another editor may already
            # have taken over by the time this callback reaches native code.
            self.retire_following(generation)

    def emergency_stop(
        self,
        *,
        epoch: str | None = None,
        revision: int | None = None,
        expected_generation: int | None = None,
    ) -> None:
        with self.lock:
            if expected_generation is not None and expected_generation != self.session.generation:
                raise ManipulationError("retired", "execution generation retired")
            if epoch is not None and revision is not None:
                self.authority().stop(epoch, revision)
                if self._estop_admission is None or revision >= self._estop_admission[1]:
                    self._estop_admission = (epoch, revision)
            retired_task = self.tasks.current
            self.tasks.retire()
            self._task_activity = None
            self._interrupt_rest()
            self.session.latch_stop()
            self.session.cancelling = False
            self.retire()
            generation = self.session.generation
        failures: list[Exception] = []
        confirmed = False
        held = False
        # Assert the native stop first: retirement failure must never prevent
        # the E-stop request. Both operations still depend on the coordinator.
        try:
            with self._stop_dispatch:
                held = self.adapter.set_estop(True) is not False
        except Exception:
            logger.exception("Failed to assert manipulation emergency stop")
        try:
            coordinator = getattr(
                getattr(self.adapter, "module", None), "_control_coordinator", None
            )
            if coordinator is not None and hasattr(coordinator, "task_retire"):
                if retired_task is not None:
                    coordinator.task_retire(retired_task, retire_all=True)
                else:
                    coordinator.task_retire()
        except Exception:
            logger.exception("Failed to retire task during emergency stop")
        try:
            self.clear_following()
        except Exception as exc:
            logger.exception("Failed to stop manipulation following")
            failures.append(exc)
        try:
            result = self.adapter.cancel()
            confirmed = result.status.name not in {"UNCERTAIN", "FAULT"}
        except Exception as exc:
            logger.exception("Failed to cancel manipulation execution")
            failures.append(exc)
        with self.lock:
            current = generation == self.session.generation
            if current:
                self.session.confirm_stop(generation, confirmed=held and confirmed and not failures)
            quiesce = current and self.session.shutdown and self.session.stop_confirmed
        if quiesce:
            self.adapter.quiesce()
            with self.lock:
                if generation == self.session.generation:
                    self.session.confirm_quiesced(generation)
        if failures:
            raise failures[0]

    def check_control_lease(self) -> None:
        with self.lock:
            active = (
                self.tasks.current is not None
                or self.session.token is not None
                or self.following_tail
                or self.operation.id is not None
            )
            expired = (
                active
                and not self._priority_reset_pending()
                and self._control_epoch is not None
                and time.monotonic() >= self._control_deadline
            )
            epoch, revision = self._control_epoch, self._control_revision
        task = self.tasks.current
        if expired or (task is not None and time.monotonic() >= task.deadline):
            self.emergency_stop(epoch=epoch, revision=revision)

    def advance(self) -> None:
        protection = self.adapter.protection
        with self.lock:
            protection_stop = (
                isinstance(protection, dict)
                and protection.get("state") in {"paused", "fault"}
                and not self.session.stopped
            )
        if protection_stop:
            self.emergency_stop()
        else:
            self.check_control_lease()
        self._observe_rest(protection)
        self._advance_priority_reset()
        if protection_stop:
            return
        with self.lock:
            tail = copy(self.following_tail)
            generation = self.session.generation
        if tail is not None:
            try:
                observation = self.fresh(tail.group_id)
                now = time.monotonic()
                expired = now - tail.started_at >= 55
                arrived = tail.arrived(observation, now=now)
                stalled = tail.stalled(now=now)
                if expired or arrived or stalled:
                    if self.retire_following(generation):
                        logger.info(
                            "Following target finished",
                            generation=tail.generation,
                            reason="arrived" if arrived else "stalled" if stalled else "deadline",
                            elapsed_s=round(now - tail.started_at, 3),
                            remaining=tail.progress_error,
                        )
                elif now - tail.refreshed_at >= 0.1:
                    with self.lock:
                        current = generation == self.session.generation and not self.session.stopped
                    if current:
                        task = self.config.following_tasks[tail.group_id]
                        body = tail.body
                        self.dispatch_motion(
                            generation,
                            lambda: self.adapter.task_invoke(
                                task, "set_target",
                                {"pose": self.pose(body), "value": body["speed_scale"], "t_now": None},
                            ),
                        )
                        failure = self.adapter.task_invoke(task, "get_failure", {})
                        if isinstance(failure, (str, dict)) and failure:
                            if self.retire_following(generation):
                                with self.lock:
                                    self._following_failure = (
                                        failure.get("message", "IK failed")
                                        if isinstance(failure, dict)
                                        else failure
                                    )
                        else:
                            tail.refreshed_at = time.monotonic()
                            with self.lock:
                                if (
                                    generation == self.session.generation
                                    and self.following_tail is not None
                                ):
                                    self.following_tail = tail
                else:
                    with self.lock:
                        if (
                            generation == self.session.generation
                            and self.following_tail is not None
                        ):
                            self.following_tail = tail
            except ValueError:
                self.retire_following(generation)
        with self.lock:
            generation = self.session.generation
            expired = (
                self.session.token is not None and time.monotonic() - self.session.updated_at > 0.5
            )
        if expired:
            self.retire_following(generation)
        with self.lock:
            if not self.operation.id or self.operation.admitting:
                return
            operation = self.operation.copy_for_observation()
            operation_id = operation.id
            generation = self.session.generation
            stopped = self.session.stopped
        finished = operation.advance(
            self.adapter, stopped=stopped, feedback_max_age_s=self.config.feedback_max_age_s,
            gripper_effect=lambda group, value: self.dispatch_motion(
                generation, lambda: self.adapter.set_gripper_position(value, planning_group=group),
            ),
            task_endpoint_samples=lambda group, after: self._owned_endpoint_samples(
                generation, operation_id, group, after,
            ),
        )
        with self.lock:
            if generation == self.session.generation and operation_id == self.operation.id:
                self.operation = operation
                if finished:
                    self.session.release_owner()

    def _owned_endpoint_samples(
        self, generation: int, operation_id: str | None, group: str, after: float,
    ) -> list[tuple[JointState, PoseStamped]]:
        def owns() -> bool:
            with self.lock, self.tasks.lock:
                task, plan = self.tasks.current, self.operation.plan
                request = self._priority_reset
                reset_owner = request is not None and task is not None and (
                    task.actor_session == request.actor and self._priority_reset_pending()
                )
                return (
                    not self.session.stopped and self.session.generation == generation
                    and self.operation.id == operation_id and task is not None
                    and plan is not None and task.group_id == group
                    and (
                        reset_owner or (
                            task.control_epoch == self._control_epoch
                            and time.monotonic() < self._control_deadline
                        )
                    )
                    and time.monotonic() < task.deadline
                    and self.adapter.protection.get("state") not in {"paused", "fault"}
                    and (plan.get("task_id"), plan.get("task_generation"))
                    == (task.task_id, task.task_generation)
                )

        measured = getattr(self.adapter.module, "measured_group_samples", None)
        if not callable(measured):
            raise EndpointSamplesUnavailableError("measured history unavailable")
        if not owns():
            raise EndpointSamplesUnavailableError("task ownership unavailable")
        try:
            samples = measured(group, after)
        except (ValueError, RuntimeError, OSError):
            raise EndpointSamplesUnavailableError("measured history read failed") from None
        if not owns():
            raise EndpointSamplesUnavailableError("task retired during history read")
        return list(samples)
