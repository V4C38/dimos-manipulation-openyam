"""Native module bridge between AR admission and task-bound agent tools."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, replace
import json
import logging
import math
import threading
import time
from typing import Any, Protocol
from uuid import uuid4

import numpy as np
from pydantic import Field

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skill_result import SkillResult
from dimos.ar.manipulation.task import TaskContext, TaskTermination
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.spec.utils import Spec
from openyam_coordinator_agentic.grasp_quality import pose_matrix
from openyam_coordinator_agentic.manipulation_intent import (
    AcceptedIntent,
    HeldObject,
    IntentLedger,
    Matrix,
    PreviewIdentity,
    PublicationNotStarted,
    StagedTarget,
    TaskManipulationGateway,
    rigid_matrix,
)
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.placement_query import (
    HorizontalDisplacement,
    PlacementBounds,
    PlacementRegion,
)
from openyam_coordinator_agentic.task_agent import TaskAgentReservationSpec

logger = logging.getLogger(__name__)


class TaskRuntimeSpec(Spec, Protocol):
    def ar_task_reserve(self, context: Any) -> None: ...
    def ar_task_heartbeat(self, context: Any) -> bool: ...
    def ar_task_retire(self, context: Any, termination: TaskTermination | None = None) -> None: ...
    def ar_task_command(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...
    def ar_task_read(self, context: Any, action: str, body: dict[str, Any]) -> Any: ...
    def ar_reconcile_empty_payload(
        self, group: str, object_id: str, revision: int, resting: dict[str, Any] | None = None,
    ) -> bool: ...


class SpatialPresenterSpec(Spec, Protocol):
    def ar_present_motion_preview(
        self, identity: dict[str, Any], trajectory: Any, duration_s: float
    ) -> Any: ...
    def ar_publish_spatial_task(self, task: dict[str, Any]) -> None: ...
    def ar_spatial_actor_context(self, actor_session: str) -> dict[str, Any]: ...


class PlacementObservationSpec(Spec, Protocol):
    def get_objects(self) -> list[dict[str, Any]]: ...


class TaskWorkflowSpec(Spec, Protocol):
    def run_accepted_intent(
        self, intent: AcceptedIntent, context: Any, held: HeldObject | None
    ) -> tuple[WorkflowOutcome, HeldObject | None]: ...
    def preview_staged_placement(
        self, object_id: str, observation_revision: int, group: str, source: Any,
        destination: Any, box_size: tuple[float, float, float], held: HeldObject | None = None,
        label: str = "",
    ) -> dict[str, Any]: ...
    def preview_displacement(
        self, object_id: str, observation_revision: int, group: str, source: Any,
        displacement: HorizontalDisplacement, box_size: tuple[float, float, float],
        label: str = "",
    ) -> dict[str, Any]: ...
    def prepare_pickup_preview_geometry(self, object_id: str, observation_revision: int) -> None: ...


class ManipulationIntentConfig(ModuleConfig):
    task_lease_s: float = Field(default=5.0, gt=0)


class ManipulationIntentModule(Module):
    """Publish immutable task references and resolve every tool against that ID."""

    config: ManipulationIntentConfig
    human_input: Out[str]
    _task_runtime: TaskRuntimeSpec
    _spatial_presenter: SpatialPresenterSpec
    _task_workflow: TaskWorkflowSpec
    _placement_observations: PlacementObservationSpec
    _task_agent: TaskAgentReservationSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.ledger = IntentLedger()
        self._presentation = ThreadPoolExecutor(max_workers=1, thread_name_prefix="openyam-presentation")
        self._gateways: dict[str, TaskManipulationGateway] = {}
        self._held: HeldObject | None = None
        self._held_revision = 0
        self._held_created_at = 0.0
        self._reset_open_cutoff = 0.0
        self._lock = threading.RLock()
        self._running: set[str] = set()
        self._resume_confirmed = False
        self._resume_generation = 0
        self._resume_retry_generation: int | None = None
        self._reconcile_lock = threading.Lock()

    def _reserve(self, intent: AcceptedIntent, *, manual: bool = False) -> None:
        terminal_uncertain = {
            progress.task_id for progress in self.ledger.snapshot()
            if progress.outcome is not None and progress.uncertain
        }
        with self._lock:
            superseded = [self._gateways[task_id] for task_id in terminal_uncertain
                          if task_id in self._gateways]
        for gateway in superseded:
            if gateway.current():
                self._retire_spatial_gateway(gateway, "Replaced by newer request")
        with self._lock:
            if self._held is not None and (
                self._held.object_id != intent.object_id or self._held.state == "lifting"
                or self._held.attachment_revision != intent.attachment_revision or bool(intent.attempt_id)
            ):
                raise RuntimeError("Held attachment changed or pickup is already active")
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
        target = StagedTarget(**staged)
        transform = np.asarray(rigid_matrix(admission["native_from_shared"]))
        if not self.ar_spatial_quiescent():
            raise ValueError("An object placement is already running")
        with self._lock:
            held = self._held
            if held is not None and (
                held.object_id != target.object_id or held.state == "lifting"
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
    def ar_spatial_stop(
        self, reason: str, actor_session: str | None = None,
        termination: TaskTermination | None = None,
    ) -> None:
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
            self._retire_spatial_gateway(gateway, reason, termination)
        self._emit_snapshot()

    def _retire_spatial_gateway(
        self, gateway: TaskManipulationGateway, reason: str,
        termination: TaskTermination | None = None,
    ) -> None:
        task_id = gateway.context.task_id
        retirement_uncertain = False
        try:
            gateway.retire(termination)
        except Exception:
            retirement_uncertain = True
            logging.getLogger(__name__).exception("Task %s retirement was not confirmed", task_id)
        try:
            self._task_agent.ar_agent_release_task(task_id)
        except Exception:
            logging.getLogger(__name__).exception("Task %s agent release failed", task_id)
        with self._lock:
            if (gateway.created_at > self._reset_open_cutoff
                    and gateway.created_at >= self._held_created_at
                    and self._held is not None and self._held.state != "uncertain"):
                self._held = replace(self._held, state="uncertain")
                self._held_revision += 1
        self.ledger.finish(task_id, "cancelled", reason, uncertain=retirement_uncertain)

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
        gateway = self._gateways[task_id]
        if not gateway.current():
            # A delayed closure result after Stop is physical evidence, not a
            # new command. Keep uncertain context rather than losing the object.
            if held is not None:
                held = replace(held, state="uncertain")
            else:
                return
        with self._lock:
            if (
                gateway.created_at <= self._reset_open_cutoff
                or gateway.created_at < self._held_created_at
            ):
                return
            self._held = held
            self._held_created_at = gateway.created_at
            self._held_revision += 1
        self._emit_snapshot()

    @rpc
    def ar_reset_held_object(self) -> tuple[HeldObject | None, Matrix | None]:
        """Read attachment geometry for an exclusively reserved Reset recovery."""
        with self._lock:
            held = self._held
        if held is None:
            return None, None
        intents = (self.ledger.resolve(task.task_id) for task in reversed(self.ledger.snapshot()))
        source = next((intent.frozen_box_pose for intent in intents
                       if intent.object_id == held.object_id), None)
        return held, source

    @rpc
    def ar_confirm_reset_open(self, cutoff: float) -> None:
        """Retire attachment updates from tasks admitted before native opening."""
        with self._lock:
            if cutoff <= self._reset_open_cutoff:
                return
            self._reset_open_cutoff = cutoff
            if self._held_created_at > cutoff:
                return
            self._held = None
            self._held_revision += 1
            self._resume_confirmed = False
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
            resolved = self.ledger.resolve_stopped_motion()
            if held is None or held.state != "uncertain":
                self._resume_confirmed = False
                return resolved
            task_ids = (task.task_id for task in reversed(self.ledger.snapshot()))
            intent = next((item for item in map(self.ledger.resolve, task_ids)
                           if item.object_id == held.object_id), None)
            if intent is None:
                self._resume_confirmed = False
                return resolved
        if resolved:
            self._emit_snapshot()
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
        return True

    @rpc
    def ar_spatial_reconcile_reset_scan(
        self, object_id: str, attachment_revision: int, objects: list[dict[str, Any]],
    ) -> None:
        """Reconcile an interrupted bench pickup from a normal workbench scan."""
        with self._reconcile_lock:
            with self._lock:
                held = self._held
                if (
                    held is None or held.state != "uncertain"
                    or (held.object_id, held.attachment_revision) != (object_id, attachment_revision)
                    or not self.ar_spatial_quiescent()
                ):
                    return
                intents = (self.ledger.resolve(task.task_id) for task in reversed(self.ledger.snapshot()))
                intent = next((item for item in intents if item.object_id == object_id), None)
                if intent is None or not intent.unique_label_observation:
                    return
            matches = [
                item for item in objects
                if item.get("state") == "observed"
                and str(item.get("label", "")).casefold() == held.label.casefold()
            ]
            if len(matches) != 1:
                return
            observation = matches[0]
            if observation.get("frame_id") != "world":
                return
            try:
                timestamp = float(observation["timestamp"])
                size = tuple(float(value) for value in observation["size"])
                center = tuple(float(value) for value in observation["position"])
            except (KeyError, TypeError, ValueError):
                return
            if (
                len(size) != 3 or len(center) != 3
                or not all(math.isfinite(value) for value in (*size, *center, timestamp))
                or not all(0.5 * expected <= measured <= 1.5 * expected
                           for expected, measured in zip(held.box_size, size, strict=True))
            ):
                return
            # The OpenYAM bench and fixed arm base share the world origin.
            # Compare support heights, independent of how far the object rolled.
            previous_bottom = intent.frozen_box_pose[2][3] - held.box_size[2] / 2
            if abs(center[2] - size[2] / 2 - previous_bottom) > 0.025:
                return
            resting = {
                "timestamp": timestamp, "position": center, "observed_size": size,
                "offset": tuple(row[3] for row in held.tcp_from_object[:3]),
                "attached_size": held.box_size,
            }
            with self._lock:
                # Keep admission and attachment identity fixed while native verifies and detaches.
                if self._held is not held or not self.ar_spatial_quiescent():
                    return
                if not self._task_runtime.ar_reconcile_empty_payload(
                    intent.group_id, object_id, attachment_revision, resting,
                ):
                    return
                self._held = None
                self._held_revision += 1
                self._resume_confirmed = False
            self._emit_snapshot()
            logger.info("OpenYAM reconciled resting payload %s after Reset", object_id)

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
        self, task_id: str, operation_id: str, plan: dict[str, Any],
    ) -> None:
        if self.ledger.progress(task_id, "executing") is not None:
            self._presentation.submit(self._emit_snapshot)
        self._presentation.submit(self._publish_admitted_preview, task_id, operation_id, plan)

    @rpc
    def ar_record_retained_arrival(self, task_id: str, operation_id: str) -> None:
        """Publish only completion of the checked native operation."""
        if self.ledger.progress(task_id, "executing", arrived_operation_id=operation_id) is not None:
            self._presentation.submit(self._emit_snapshot)

    def _publish_admitted_preview(
        self, task_id: str, operation_id: str, plan: dict[str, Any],
    ) -> None:
        gateway = self._gateways[task_id]
        if not gateway.current():
            return
        try:
            intent = self.ledger.resolve(task_id)
            actor = self._spatial_presenter.ar_spatial_actor_context(intent.actor_session)
            if not (actor["active_localized_xr"] and actor["complete_bulk"] and gateway.current()):
                return
            duration = float(plan["trajectory"][-1]["time"])
            if duration <= 0:
                return
            identity = PreviewIdentity(
                preview_id=uuid4().hex,
                plan_id=plan["plan_id"],
                task_id=task_id,
                task_generation=intent.task_generation,
                target_revision=intent.target_revision,
                scene_revision=plan["scene_revision"],
                attachment_revision=plan["attachment_revision"],
                model_signature=plan["model_signature"],
                actor_session=intent.actor_session,
                connection_id=actor["connection_id"],
                bulk_epoch=actor["bulk_epoch"],
                operation_id=operation_id,
            )
            self._spatial_presenter.ar_present_motion_preview(asdict(identity), plan, duration)
        except Exception:
            logger.warning("Could not present admitted arm operation %s", operation_id, exc_info=True)

    @rpc
    def stop(self) -> None:
        self._presentation.shutdown(wait=False, cancel_futures=True)
        super().stop()

    @skill
    def preview_object_displacement(
        self, object_id: str, distance_m: float, bearing_deg: float | None = None,
        range_m: tuple[float, float] | None = None, observation_revision: int | None = None,
        placement_bounds: PlacementBounds | None = None,
        localized_source_position: tuple[float, float, float] | None = None,
        localized_source_orientation: tuple[float, float, float, float] | None = None,
    ) -> SkillResult:
        """Check a horizontal placement for a scanned object instance in workbench coordinates."""
        def source_observation() -> dict[str, Any]:
            sources = [
                item for item in self._placement_observations.get_objects()
                if item["object_id"] == object_id and item["state"] == "observed"
            ]
            if len(sources) != 1:
                raise ValueError("Expected one current observation for the selected instance")
            return sources[0]

        try:
            if not self.ar_spatial_quiescent():
                raise ValueError("An object placement is already running")
            with self._lock:
                if self._held is not None:
                    raise ValueError("An object is already held")
            source = source_observation()
            if observation_revision is not None and source["revision"] != observation_revision:
                raise ValueError("Source observation changed before displacement preview")
            if source["frame_id"] != "world":
                raise ValueError("The object has no workbench pose")
            size = tuple(source["size"])
            source_pose = pose_matrix(Pose(source["position"], source["quaternion_xyzw"]))
            region = None
            if placement_bounds is not None:
                if (observation_revision is None or localized_source_position is None
                        or localized_source_orientation is None):
                    raise ValueError("Placement bounds require a localized pose for the source revision")
                localized_source = pose_matrix(Pose(
                    localized_source_position, localized_source_orientation,
                ))
                region = PlacementRegion(
                    rigid_matrix(localized_source @ np.linalg.inv(source_pose)), placement_bounds,
                )
            request = HorizontalDisplacement(distance_m, bearing_deg, range_m, region)
            result = self._task_workflow.preview_displacement(
                object_id, source["revision"], "manipulator",
                rigid_matrix(source_pose), request, size, source["label"],
            )
            if source_observation()["revision"] != source["revision"]:
                raise ValueError("Source observation changed during displacement preview")
            if not self.ar_spatial_quiescent():
                raise ValueError("An object placement started during displacement preview")
        except (KeyError, LookupError, RemoteError, RuntimeError, TypeError, ValueError) as error:
            return WorkflowOutcome.fail("PLACEMENT_PREVIEW_FAILED", str(error)).to_skill_result()

        def destination(plan: dict[str, Any] | None) -> list[float] | None:
            return [row[3] for row in plan["destination"][:3]] if plan else None

        if result["status"] == "rejected":
            outcome = WorkflowOutcome.fail("INFEASIBLE_PLACEMENT", result["reason"])
            outcome.metadata["closest_feasible_m"] = destination(result["closest_feasible"])
        else:
            target = destination(result)
            assert target is not None
            # Express the displacement in the frozen source box's basis so a
            # localized client can use its own published pose for that revision.
            workbench_offset = target - source_pose[:3, 3]
            local_offset = source_pose[:3, :3].T @ workbench_offset
            outcome = WorkflowOutcome.ok(
                "Checked placement is available for review", destination_m=target,
                object_id=object_id, observation_revision=source["revision"],
                object_offset_m=local_offset.tolist(), workbench_offset_m=workbench_offset.tolist(),
                duration_s=result["duration"],
                speed_scale=result.get("speed_scale"),
            )
        return outcome.to_skill_result()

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
        termination = None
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
            if not result.success:
                termination = (
                    TaskTermination.INTERRUPTED if result.error_code == "CANCELLED"
                    else TaskTermination.FAILED
                )
            if held is not None and not gateway.current():
                held = replace(held, state="uncertain")
            with self._lock:
                if (
                    gateway.created_at > self._reset_open_cutoff
                    and gateway.created_at >= self._held_created_at
                ):
                    self._held = held
                    self._held_created_at = gateway.created_at
                    self._held_revision += 1
            logger.info(
                "OpenYAM spatial task %s for %s %s with %s grasp attempts (%s): %s",
                task_id, intent.object_id, "completed" if result.success else "failed",
                result.metadata.get("grasp_attempts"), result.error_code, result.message,
            )
            self.ledger.finish(
                task_id,
                "completed" if result.success else "failed",
                result.message,
                uncertain=bool(result.metadata.get("effect_uncertain")),
                object_release_verified=result.metadata.get("object_release_verified"),
                placement_verified=result.metadata.get("placement_verified"),
                arm_recovery_verified=result.metadata.get("arm_recovery_verified"),
                resting_observation=result.metadata.get("resting_observation"),
            )
            return result.to_skill_result()
        except Exception as exc:
            if workflow_started:
                termination = TaskTermination.FAILED
            with self._lock:
                if (
                    gateway.created_at > self._reset_open_cutoff
                    and gateway.created_at >= self._held_created_at
                    and self._held is not None
                ):
                    self._held = replace(self._held, state="uncertain")
                    self._held_revision += 1
            self.ledger.finish(
                task_id, "failed", str(exc), uncertain=workflow_started
            )
            raise
        finally:
            try:
                try:
                    gateway.retire(termination)
                finally:
                    if not manual:
                        self._task_agent.ar_agent_release_task(task_id)
            finally:
                with self._lock:
                    self._running.discard(task_id)
                self._reconcile_or_retry_after_resume()
                self._emit_snapshot()


ManipulationIntentModule.execute_manipulation_task.__task_bound__ = True
