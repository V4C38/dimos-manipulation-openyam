"""Native module bridge between AR admission and task-bound agent tools."""

from __future__ import annotations

from dataclasses import asdict, replace
import json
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
from dimos.spec.utils import Spec
from openyam_coordinator_agentic.manipulation_intent import (
    AcceptedIntent,
    ExactPlanPreview,
    HeldObject,
    IntentLedger,
    PreviewIdentity,
    StagedTarget,
    TaskManipulationGateway,
)
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.task_agent import TaskAgentReservationSpec


class TaskRuntimeSpec(Spec, Protocol):
    def ar_task_reserve(self, context: Any) -> None: ...
    def ar_task_heartbeat(self, context: Any) -> None: ...
    def ar_task_retire(self, context: Any) -> None: ...
    def ar_task_command(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...
    def ar_task_read(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...


class SpatialPresenterSpec(Spec, Protocol):
    def ar_present_motion_preview(
        self, identity: dict[str, Any], trajectory: Any, duration_s: float
    ) -> Any: ...
    def ar_publish_spatial_task(self, task: dict[str, Any]) -> None: ...
    def ar_spatial_actor_context(self, actor_session: str) -> dict[str, Any]: ...
    def ar_publish_spatial_scene(
        self, objects: list[dict[str, Any]], cloud: Any = None
    ) -> None: ...


class ObservedSceneSpec(Spec, Protocol):
    def get_objects(self) -> list[dict[str, Any]]: ...
    def scan(self, names: list[str]) -> list[dict[str, Any]]: ...


class TaskWorkflowSpec(Spec, Protocol):
    def run_accepted_intent(
        self, intent: AcceptedIntent, context: Any, held: HeldObject | None
    ) -> tuple[WorkflowOutcome, HeldObject | None]: ...


class ManipulationIntentConfig(ModuleConfig):
    task_lease_s: float = Field(default=5.0, gt=0)
    preview_duration_s: float = Field(default=1.0, gt=0)
    preview_timeout_s: float = Field(default=5.0, gt=0)


class ManipulationIntentModule(Module):
    """Publish immutable task references and resolve every tool against that ID."""

    config: ManipulationIntentConfig
    human_input: Out[str]
    _task_runtime: TaskRuntimeSpec
    _spatial_presenter: SpatialPresenterSpec
    _task_workflow: TaskWorkflowSpec
    _observed_scene: ObservedSceneSpec
    _task_agent: TaskAgentReservationSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.ledger = IntentLedger()
        self.preview = ExactPlanPreview(
            duration_s=self.config.preview_duration_s, timeout_s=self.config.preview_timeout_s
        )
        self._gateways: dict[str, TaskManipulationGateway] = {}
        self._held: HeldObject | None = None
        self._lock = threading.RLock()
        self._running: set[str] = set()

    def _reserve(self, intent: AcceptedIntent) -> None:
        from dimos.ar.manipulation.task import TaskContext

        with self._lock:
            if self._held is not None and (
                self._held.object_id != intent.object_id or self._held.state != "held"
            ):
                raise RuntimeError("another object is held or holding is uncertain")
        context = TaskContext(
            intent.task_id,
            intent.task_generation,
            intent.actor_session,
            intent.group_id,
            intent.control_epoch,
            time.monotonic() + self.config.task_lease_s,
        )
        gateway = TaskManipulationGateway(self._task_runtime, context)
        self._task_agent.ar_agent_reserve_task(intent.task_id)
        try:
            gateway.reserve()
        except Exception:
            self._task_agent.ar_agent_release_task(intent.task_id)
            raise
        with self._lock:
            self._gateways[intent.task_id] = gateway

    def _compensate(self, intent: AcceptedIntent) -> None:
        self._gateways[intent.task_id].retire()
        self._task_agent.ar_agent_release_task(intent.task_id)

    def _publish(self, task_id: str) -> None:
        # Only the task ID enters language-model context; destination and object
        # are resolved from the frozen ledger by the sole movement tool.
        # A transport error can occur after delivery. The ledger reconciles
        # that uncertainty under the same task ID instead of assuming rollback.
        self.human_input.publish(json.dumps({"type": "spatial_task", "task_id": task_id}))

    @rpc
    def ar_spatial_admit(self, staged: dict[str, Any], admission: dict[str, Any]) -> dict[str, Any]:
        try:
            target = StagedTarget(**staged)
            result = self.ledger.admit(
                target,
                **admission,
                reserve=self._reserve,
                publish=self._publish,
                compensate=self._compensate,
            )
        except (TypeError, ValueError, KeyError) as exc:
            return {"status": "rejected", "task_id": None, "reason": str(exc)}
        self._emit_snapshot()
        return asdict(result)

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
        with self._lock:
            gateways = tuple(
                g
                for g in self._gateways.values()
                if (actor_session is None or g.context.actor_session == actor_session)
                and (g.current() or g.context.task_id in self._running)
            )
            if gateways and self._held is not None:
                self._held = replace(self._held, state="uncertain")
        for gateway in gateways:
            self.preview.cancel_task(gateway.context.task_id)
            gateway.retire()
            self._task_agent.ar_agent_release_task(gateway.context.task_id)
            current = next(
                (p for p in self.ledger.snapshot() if p.task_id == gateway.context.task_id), None
            )
            if current is not None and current.outcome is None:
                self.ledger.finish(
                    current.task_id, "cancelled", reason, uncertain=self._held is not None
                )
        self._emit_snapshot()

    @rpc
    def ar_spatial_heartbeat(self, actor_session: str, control_epoch: str, deadline: float) -> None:
        with self._lock:
            gateways = tuple(self._gateways.values())
        for gateway in gateways:
            if (
                gateway.context.actor_session == actor_session
                and gateway.context.control_epoch == control_epoch
                and gateway.current()
            ):
                gateway.heartbeat(replace(gateway.context, deadline=deadline))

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
            else:
                return
        with self._lock:
            self._held = held
        self._emit_snapshot()

    @rpc
    def ar_publish_observed_scene(self) -> None:
        objects = self._observed_scene.get_objects()
        descriptors = [
            {
                "object_id": item["object_id"],
                "observation_revision": item["revision"],
                "label": item["label"],
                "position": item["position"],
                "orientation": item["quaternion_xyzw"],
                "size": item["size"],
                "timestamp": item["timestamp"],
                "state": item["state"],
            }
            for item in objects
        ]
        self._spatial_presenter.ar_publish_spatial_scene(descriptors)

    @rpc
    def ar_spatial_quiescent(self) -> bool:
        with self._lock:
            return not self._running and not any(g.current() for g in self._gateways.values())

    @rpc
    def ar_spatial_snapshot(self) -> dict[str, Any]:
        with self._lock:
            held = None if self._held is None else asdict(self._held)
        return {"tasks": [asdict(p) for p in self.ledger.snapshot()], "held_object": held}

    def _emit_snapshot(self) -> None:
        self._spatial_presenter.ar_publish_spatial_task(self.ar_spatial_snapshot())

    @rpc
    def ar_present_retained_plan(
        self, task_id: str, plan: dict[str, Any], references: dict[str, Any] | None = None
    ) -> bool:
        intent = self.ledger.resolve(task_id)
        gateway = self._gateways[task_id]
        from uuid import uuid4

        references = (
            self._task_runtime.ar_task_read(gateway.context, "plan_context", {})
            if references is None
            else dict(references)
        )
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
        self.ledger.progress(task_id, "preview")
        self._emit_snapshot()
        accepted = self.preview.present(
            identity,
            plan,
            lambda key, trajectory, duration: self._spatial_presenter.ar_present_motion_preview(
                asdict(key), trajectory, duration
            ),
            gateway.current,
        )
        if not accepted:
            gateway.retire()
            self.ledger.finish(
                task_id,
                "preview_failed",
                "Presentation failed or timed out",
                uncertain=self._held is not None,
            )
            self._emit_snapshot()
        return accepted

    @skill
    def scan_manipulation_scene(self, names: list[str]) -> SkillResult:
        """Detect requested labels from a fresh RGB-D snapshot and publish observed boxes."""
        objects = self._observed_scene.scan(names)
        self.ar_publish_observed_scene()
        return SkillResult(
            message="Observed a fresh manipulation snapshot", metadata={"objects": objects}
        )

    @skill(uses=[CAP_MOVEMENT])
    def execute_manipulation_task(self, task_id: str) -> SkillResult:
        """Execute one accepted AR task ID exactly once; never supply another target."""
        intent = self.ledger.resolve(task_id)
        with self._lock:
            current = next(p for p in self.ledger.snapshot() if p.task_id == task_id)
            if task_id in self._running or current.outcome is not None:
                return SkillResult("Task was already submitted", metadata=asdict(current))
            gateway = self._gateways[task_id]
            if not gateway.current():
                return WorkflowOutcome.fail("TASK_RETIRED", "Task lease expired").to_skill_result()
            self._running.add(task_id)
            held = self._held
        self.ledger.progress(task_id, "executing")
        self._emit_snapshot()
        try:
            result, held = self._task_workflow.run_accepted_intent(intent, gateway.context, held)
            if held is not None and not gateway.current():
                held = replace(held, state="uncertain")
            with self._lock:
                self._held = held
            self.ledger.finish(
                task_id,
                "completed" if result.success else "failed",
                result.message,
                uncertain=held is not None and held.state == "uncertain",
            )
            return result.to_skill_result()
        except Exception as exc:
            with self._lock:
                if self._held is not None:
                    self._held = replace(self._held, state="uncertain")
            self.ledger.finish(task_id, "failed", str(exc), uncertain=True)
            raise
        finally:
            gateway.retire()
            self._task_agent.ar_agent_release_task(task_id)
            with self._lock:
                self._running.discard(task_id)
            self._emit_snapshot()


ManipulationIntentModule.execute_manipulation_task.__task_bound__ = True
