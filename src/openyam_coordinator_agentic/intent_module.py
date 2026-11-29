"""Native module bridge between AR admission and task-bound agent tools."""

from __future__ import annotations

from dataclasses import asdict, replace
import json
import logging
import threading
import time
from typing import Any, Protocol

from pydantic import Field

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.spec.utils import Spec
from openyam_coordinator_agentic.manipulation_intent import (
    AcceptedIntent,
    ExactPlanPreview,
    HeldObject,
    IntentLedger,
    PreviewIdentity,
    PublicationNotStarted,
    StagedTarget,
    TaskManipulationGateway,
    rigid_matrix,
)
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.task_agent import TaskAgentReservationSpec

logger = logging.getLogger(__name__)


class TaskRuntimeSpec(Spec, Protocol):
    def ar_task_reserve(self, context: Any) -> None: ...
    def ar_task_heartbeat(self, context: Any) -> bool: ...
    def ar_task_retire(self, context: Any) -> None: ...
    def ar_task_command(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...
    def ar_task_read(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...
    def ar_reconcile_empty_payload(self, group: str, object_id: str, revision: int) -> bool: ...


class SpatialPresenterSpec(Spec, Protocol):
    def ar_present_motion_preview(
        self, identity: dict[str, Any], trajectory: Any, duration_s: float
    ) -> Any: ...
    def ar_publish_spatial_task(self, task: dict[str, Any]) -> None: ...
    def ar_spatial_actor_context(self, actor_session: str) -> dict[str, Any]: ...


class TaskWorkflowSpec(Spec, Protocol):
    def run_accepted_intent(
        self, intent: AcceptedIntent, context: Any, held: HeldObject | None
    ) -> tuple[WorkflowOutcome, HeldObject | None]: ...
    def preview_staged_placement(
        self, object_id: str, observation_revision: int, group: str, source: Any,
        destination: Any, box_size: tuple[float, float, float], held: HeldObject | None = None,
        label: str = "",
    ) -> dict[str, Any]: ...
    def prepare_pickup_preview_geometry(self, object_id: str, observation_revision: int) -> None: ...


class ManipulationIntentConfig(ModuleConfig):
    task_lease_s: float = Field(default=5.0, gt=0)
    preview_duration_s: float = Field(default=0.15, gt=0)
    preview_timeout_s: float = Field(default=5.0, gt=0)


class ManipulationIntentModule(Module):
    """Publish immutable task references and resolve every tool against that ID."""

    config: ManipulationIntentConfig
    human_input: Out[str]
    _task_runtime: TaskRuntimeSpec
    _spatial_presenter: SpatialPresenterSpec
    _task_workflow: TaskWorkflowSpec
    _task_agent: TaskAgentReservationSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.ledger = IntentLedger()
        self.preview = ExactPlanPreview(
            duration_s=self.config.preview_duration_s, timeout_s=self.config.preview_timeout_s
        )
        self._gateways: dict[str, TaskManipulationGateway] = {}
        self._held: HeldObject | None = None
        self._held_revision = 0
        self._lock = threading.RLock()
        self._running: set[str] = set()
        self._resume_confirmed = False
        self._resume_generation = 0
        self._resume_retry_generation: int | None = None
        self._reconcile_lock = threading.Lock()

    def _reserve(self, intent: AcceptedIntent, *, manual: bool = False) -> None:
        from dimos.ar.manipulation.task import TaskContext

        with self._lock:
            if self._held is not None and (
                self._held.object_id != intent.object_id or self._held.state != "held"
                or self._held.attachment_revision != intent.attachment_revision or bool(intent.attempt_id)
            ):
                raise RuntimeError("another object is held or holding is uncertain")
            if self._held is None and intent.attachment_revision is not None:
                raise RuntimeError("Held attachment changed")
        context = TaskContext(
            intent.task_id,
            intent.task_generation,
            intent.actor_session,
            intent.group_id,
            intent.control_epoch,
            time.monotonic() + self.config.task_lease_s,
        )
        gateway = TaskManipulationGateway(self._task_runtime, context)
        if not manual:
            self._task_agent.ar_agent_reserve_task(intent.task_id)
        try:
            gateway.reserve()
        except Exception:
            if not manual:
                self._task_agent.ar_agent_release_task(intent.task_id)
            raise
        with self._lock:
            self._gateways[intent.task_id] = gateway

    def _compensate(self, intent: AcceptedIntent, *, manual: bool) -> None:
        try:
            self._gateways[intent.task_id].retire()
        finally:
            if not manual:
                self._task_agent.ar_agent_release_task(intent.task_id)

    def _publish(self, task_id: str) -> None:
        # Only the task ID enters language-model context; destination and object
        # are resolved from the frozen ledger by the sole movement tool.
        # A transport error can occur after delivery. The ledger reconciles
        # that uncertainty under the same task ID instead of assuming rollback.
        self.human_input.publish(json.dumps({"type": "spatial_task", "task_id": task_id}))

    @rpc
    def ar_spatial_admit(self, staged: dict[str, Any], admission: dict[str, Any]) -> dict[str, Any]:
        manual = admission.get("mode") == "manual" or bool(staged.get("attempt_id"))
        try:
            target = StagedTarget(**staged)
            result = self.ledger.admit(
                target,
                **{key: value for key, value in admission.items() if key != "mode"},
                reserve=lambda intent: self._reserve(intent, manual=manual),
                publish=self._dispatch_manual if manual else self._publish,
                compensate=lambda intent: self._compensate(intent, manual=manual),
            )
        except (TypeError, ValueError, KeyError) as exc:
            return {"status": "rejected", "task_id": None, "reason": str(exc)}
        self._emit_snapshot()
        return asdict(result)

    def _dispatch_manual(self, task_id: str) -> None:
        worker = threading.Thread(
            target=self._run_manual_task, args=(task_id,), name=f"placement-{task_id}", daemon=True
        )
        try:
            worker.start()
        except RuntimeError as exc:
            raise PublicationNotStarted(str(exc)) from exc

    def _run_manual_task(self, task_id: str) -> None:
        try:
            self._execute_accepted_task(task_id, manual=True)
        except Exception:
            # The shared task runner records the terminal failure before propagating it.
            logging.getLogger(__name__).exception("Manual placement %s failed", task_id)

    @rpc
    def ar_spatial_admission_status(
        self, epoch: str, object_id: str, target_revision: int, attempt_id: str | None = None
    ) -> dict[str, Any] | None:
        progress = self.ledger.admission_status(epoch, object_id, target_revision, attempt_id)
        return asdict(progress) if progress is not None else None

    @rpc
    def ar_spatial_preview_placement(
        self, staged: dict[str, Any], admission: dict[str, Any],
    ) -> dict[str, Any]:
        import numpy as np

        target = StagedTarget(**staged)
        transform = np.asarray(rigid_matrix(admission["native_from_shared"]))
        if not self.ar_spatial_quiescent():
            raise ValueError("An object placement is already running")
        with self._lock:
            held = self._held
            if held is not None and (
                held.object_id != target.object_id or held.state != "held"
                or held.attachment_revision != target.attachment_revision
            ):
                raise ValueError("Held attachment changed")
            if held is None and target.attachment_revision is not None:
                raise ValueError("Held attachment changed")
        return self._task_workflow.preview_staged_placement(
            target.object_id, target.observation_revision, admission["group_id"],
            transform @ target.observed_box_pose,
            None if target.target_revision == 0 else transform @ target.object_pose,
            target.box_size,
            held,
            target.label,
        )

    @rpc
    def ar_spatial_prepare_pickup_preview(self, object_id: str, observation_revision: int) -> None:
        self._task_workflow.prepare_pickup_preview_geometry(object_id, observation_revision)

    @rpc
    def ar_motion_preview_receipt(
        self,
        identity: dict[str, Any],
        completed: bool,
        active_localized_xr: bool,
        complete_bulk: bool,
        frame_loop_running: bool,
    ) -> bool:
        try:
            key = PreviewIdentity(**identity)
        except (TypeError, ValueError):
            return False
        return self.preview.receipt(
            key,
            completed=completed,
            active_localized_xr=active_localized_xr,
            complete_bulk=complete_bulk,
            frame_loop_running=frame_loop_running,
        )

    @rpc
    def ar_spatial_stop(self, reason: str, actor_session: str | None = None) -> None:
        pending = {p.task_id for p in self.ledger.snapshot() if p.outcome is None}
        with self._lock:
            gateways = tuple(
                g
                for g in self._gateways.values()
                if (actor_session is None or g.context.actor_session == actor_session)
                and (g.context.task_id in pending or g.context.task_id in self._running)
            )
            if actor_session is None or gateways:
                self._resume_confirmed = False
                self._resume_generation += 1
        for gateway in gateways:
            self._retire_spatial_gateway(gateway, reason)
        self._emit_snapshot()

    def _retire_spatial_gateway(self, gateway: TaskManipulationGateway, reason: str) -> None:
        task_id = gateway.context.task_id
        self.preview.cancel_task(task_id)
        retirement_uncertain = False
        try:
            gateway.retire()
        except Exception:
            retirement_uncertain = True
            logging.getLogger(__name__).exception("Task %s retirement was not confirmed", task_id)
        try:
            self._task_agent.ar_agent_release_task(task_id)
        except Exception:
            logging.getLogger(__name__).exception("Task %s agent release failed", task_id)
        with self._lock:
            held = self._held is not None
            if self._held is not None and self._held.state != "uncertain":
                self._held = replace(self._held, state="uncertain")
                self._held_revision += 1
        self.ledger.finish(task_id, "cancelled", reason, uncertain=retirement_uncertain or held)

    @rpc
    def ar_spatial_heartbeat(self, actor_session: str, control_epoch: str, deadline: float) -> None:
        pending = {p.task_id for p in self.ledger.snapshot() if p.outcome is None}
        with self._lock:
            gateways = tuple(g for key, g in self._gateways.items() if key in pending)
        retired = False
        for gateway in gateways:
            if (
                gateway.context.actor_session == actor_session
                and gateway.context.control_epoch == control_epoch
            ):
                try:
                    renewed = gateway.current() and gateway.heartbeat(
                        replace(gateway.context, deadline=deadline)
                    )
                except Exception:
                    logging.getLogger(__name__).warning(
                        "Task %s heartbeat acknowledgement unavailable", gateway.context.task_id
                    )
                    continue
                if renewed is False:
                    logging.getLogger(__name__).info(
                        "Task %s retired by native renewal fence", gateway.context.task_id
                    )
                    self._retire_spatial_gateway(gateway, "Task lease expired")
                    retired = True
        if retired:
            self._emit_snapshot()

    @rpc
    def ar_record_held_object(self, task_id: str, held: HeldObject | None) -> None:
        intent = self.ledger.resolve(task_id)
        if held is not None and held.object_id != intent.object_id:
            raise ValueError("held object cannot substitute the accepted object")
        if not self._gateways[task_id].current():
            # A delayed closure result after Stop is physical evidence, not a
            # new command. Keep uncertain context rather than losing the object.
            if held is not None:
                held = replace(held, state="uncertain")
                self.ledger.record_late_hold(task_id)
            else:
                return
        with self._lock:
            self._held = held
            self._held_revision += 1
        self._emit_snapshot()

    @rpc
    def ar_spatial_quiescent(self) -> bool:
        with self._lock:
            return not self._running and not any(g.current() for g in self._gateways.values())

    @rpc
    def ar_spatial_resolve_stopped_motion(self) -> None:
        with self._lock:
            self._resume_confirmed = True
            self._resume_generation += 1
        if self._reconcile_or_retry_after_resume():
            self._emit_snapshot()

    def _reconcile_or_retry_after_resume(self) -> bool:
        if self._reconcile_stopped_motion_if_idle():
            return True
        with self._lock:
            generation = self._resume_generation
            if (
                not self._resume_confirmed or not self.ar_spatial_quiescent()
                or self._resume_retry_generation == generation
            ):
                return False
            self._resume_retry_generation = generation
        threading.Thread(
            target=self._retry_resume_reconciliation, args=(generation,),
            name="openyam-resume-reconciliation", daemon=True,
        ).start()
        return False

    def _retry_resume_reconciliation(self, generation: int) -> None:
        # A stale first sample need not strand a verified empty gripper.
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            time.sleep(.1)
            with self._lock:
                if not self._resume_confirmed or generation != self._resume_generation:
                    return
            if self._reconcile_stopped_motion_if_idle():
                self._emit_snapshot()
                return

    def _reconcile_stopped_motion_if_idle(self) -> bool:
        if not self._reconcile_lock.acquire(blocking=False):
            return False
        try:
            return self._reconcile_stopped_motion()
        finally:
            self._reconcile_lock.release()

    def _reconcile_stopped_motion(self) -> bool:
        with self._lock:
            if not self._resume_confirmed:
                return False
            # Allow a retiring workflow to finish unwinding before admitting
            # another one through the shared worker.
            if not self.ar_spatial_quiescent():
                return False
            generation = self._resume_generation
            held = self._held
            if held is None:
                self._resume_confirmed = False
                return self.ledger.resolve_stopped_motion()
            if held.state != "uncertain":
                self._resume_confirmed = False
                return False
            task_ids = (task.task_id for task in reversed(self.ledger.snapshot()))
            intent = next((item for item in map(self.ledger.resolve, task_ids)
                           if item.object_id == held.object_id), None)
            if intent is None:
                self._resume_confirmed = False
                return False
        try:
            cleared = self._task_runtime.ar_reconcile_empty_payload(
                intent.group_id, held.object_id, held.attachment_revision,
            )
        except (RemoteError, RuntimeError, ValueError, OSError):
            logger.warning("Empty-jaw recovery could not be verified", exc_info=True)
            return False
        with self._lock:
            if (
                not cleared or generation != self._resume_generation or not self._resume_confirmed
                or self._held is not held or not self.ar_spatial_quiescent()
            ):
                return False
            self._resume_confirmed = False
            self._held = None
            self._held_revision += 1
            self.ledger.resolve_stopped_motion()
        return True

    @rpc
    def ar_spatial_snapshot(self) -> dict[str, Any]:
        with self._lock:
            held = None if self._held is None else asdict(self._held)
            revision = self._held_revision
        return {"tasks": [asdict(p) for p in self.ledger.snapshot()],
                "held_object": held, "held_revision": revision}

    def _emit_snapshot(self) -> None:
        self._spatial_presenter.ar_publish_spatial_task(self.ar_spatial_snapshot())

    @rpc
    def ar_present_retained_plan(
        self, task_id: str, plan: dict[str, Any], references: dict[str, Any] | None = None
    ) -> bool:
        intent = self.ledger.resolve(task_id)
        gateway = self._gateways[task_id]
        from uuid import uuid4

        if references is None:
            keys = ("scene_revision", "attachment_revision", "model_signature")
            references = (
                {key: plan[key] for key in keys}
                if all(key in plan for key in keys)
                else self._task_runtime.ar_task_read(gateway.context, "plan_context", {})
            )
        else:
            references = dict(references)
        references.update(self._spatial_presenter.ar_spatial_actor_context(intent.actor_session))
        identity = PreviewIdentity(
            preview_id=uuid4().hex,
            plan_id=plan["plan_id"],
            task_id=task_id,
            task_generation=intent.task_generation,
            target_revision=intent.target_revision,
            scene_revision=references["scene_revision"],
            attachment_revision=references["attachment_revision"],
            model_signature=references["model_signature"],
            actor_session=intent.actor_session,
            connection_id=references["connection_id"],
            bulk_epoch=references["bulk_epoch"],
        )
        # Internal trajectory receipts are part of Execute. Keep the task in
        # planning until its first dispatch, then executing between segments.
        started = time.monotonic()
        accepted = self.preview.present(
            identity,
            plan,
            lambda key, trajectory, duration: self._spatial_presenter.ar_present_motion_preview(
                asdict(key), trajectory, duration
            ),
            gateway.current,
        )
        logger.info(
            "Retained plan presentation %s for task %s, plan %s (%.3f s)",
            "completed" if accepted else "failed",
            task_id,
            identity.plan_id,
            time.monotonic() - started,
        )
        if accepted:
            # The task can retire between acknowledgement and dispatch. Native
            # admission still checks the reservation immediately before motion.
            try:
                changed = self.ledger.progress(task_id, "executing")
            except RuntimeError:
                return False
            if changed is not None:
                self._emit_snapshot()
        return accepted

    @skill(uses=[CAP_MOVEMENT])
    def execute_manipulation_task(self, task_id: str) -> SkillResult:
        """Execute one accepted AR task ID exactly once; never supply another target."""
        return self._execute_accepted_task(task_id, manual=False)

    def _execute_accepted_task(self, task_id: str, *, manual: bool) -> SkillResult:
        intent = self.ledger.resolve(task_id)
        with self._lock:
            current = next(p for p in self.ledger.snapshot() if p.task_id == task_id)
            if task_id in self._running or current.outcome is not None:
                return SkillResult("Task was already submitted", metadata=asdict(current))
            gateway = self._gateways[task_id]
            self._running.add(task_id)
            held = self._held
        workflow_started = False
        try:
            if not gateway.current():
                result = WorkflowOutcome.fail("TASK_RETIRED", "Task lease expired")
                if current.outcome is None:
                    self.ledger.finish(task_id, "cancelled", result.message)
                return result.to_skill_result()
            self.ledger.progress(task_id, "planning")
            self._emit_snapshot()
            workflow_started = True
            result, held = self._task_workflow.run_accepted_intent(intent, gateway.context, held)
            if held is not None and not gateway.current():
                held = replace(held, state="uncertain")
            with self._lock:
                self._held = held
                self._held_revision += 1
            self.ledger.finish(
                task_id,
                "completed" if result.success else "failed",
                result.message,
                uncertain=bool(result.metadata.get("effect_uncertain"))
                or (held is not None and held.state == "uncertain"),
            )
            return result.to_skill_result()
        except Exception as exc:
            with self._lock:
                if self._held is not None:
                    self._held = replace(self._held, state="uncertain")
                    self._held_revision += 1
            self.ledger.finish(
                task_id, "failed", str(exc), uncertain=workflow_started or self._held is not None
            )
            raise
        finally:
            try:
                try:
                    gateway.retire()
                finally:
                    if not manual:
                        self._task_agent.ar_agent_release_task(task_id)
            finally:
                with self._lock:
                    self._running.discard(task_id)
                self._reconcile_or_retry_after_resume()
                self._emit_snapshot()


ManipulationIntentModule.execute_manipulation_task.__task_bound__ = True
