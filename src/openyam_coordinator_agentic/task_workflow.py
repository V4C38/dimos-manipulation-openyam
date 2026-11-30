"""Task-only pick/place engine and native runtime facade.

The engine has no agent movement skills. Every plan, execution and jaw effect
passes through the fork's task reservation and final dispatch fence.
"""

from __future__ import annotations

from collections import OrderedDict
from concurrent.futures import Future
from dataclasses import dataclass, replace
from itertools import chain
import logging
import math
from threading import Lock
import time
from typing import Any, Protocol

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.ar.manipulation.payload import extend_released_retreat
from dimos.core.core import rpc
from dimos.core.rpc_client import RPCClient
from dimos.manipulation.grasp_verification import GripperSettle, await_gripper_settle
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    PlanResult,
    PlanStatus,
)
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger
from openyam_coordinator_agentic.checked_motion import pose_error
from openyam_coordinator_agentic.grasp_quality import (
    AppleShell,
    apple_closing_center,
    fit_apple_shell,
    pose_matrix,
)
from openyam_coordinator_agentic.intent_module import TaskRuntimeSpec
from openyam_coordinator_agentic.manipulation_intent import (
    AcceptedIntent,
    HeldObject,
    Matrix,
    TaskManipulationGateway,
    rigid_matrix,
)
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.pick_and_place_module import (
    OpenYamPickAndPlaceModule,
    ProposalBatch,
    confirmed_empty_close,
)
from openyam_coordinator_agentic.placement_preview import (
    PlacementPath,
    PreviewCandidatesExhausted,
    PreviewPregraspDeferred,
    released_box,
)

logger = setup_logger()
APPLE_PRECONTACT_OPENING = 0.80
APPLE_CONTACT_OPENING = 0.55
APPLE_CONTACT_OBSTRUCTION_LIMIT = 0.70
APPLE_CLOSURE_STEP_TOLERANCE = 0.015
ATTAINED_PICK_CHECK_TIMEOUT_S = 3.0
PreviewGraspKey = tuple[str, int, str, Matrix, Matrix | None, tuple[float, ...]]
RELEASE_HEIGHT_TOLERANCE_M = 0.010
RELEASE_LATERAL_CORRECTION_THRESHOLD_M = 0.005
RELEASE_CORRECTION_LIMIT_M = 0.015
RELEASE_MAX_XY_COMPENSATION_M = 0.010


@dataclass(frozen=True)
class PreviewGrasp:
    pose: PoseStamped
    standoff: float
    raw_score: float
    historical_fallback: bool


@dataclass(frozen=True)
class ApplePreviewGeometry:
    cloud: PointCloud2
    scene: PointCloud2
    shell: AppleShell | None
    center: np.ndarray | None


class TaskPresentationSpec(Spec, Protocol):
    def ar_present_retained_plan(
        self, task_id: str, operation_id: str, plan: dict[str, Any],
    ) -> None: ...
    def ar_record_retained_arrival(self, task_id: str, operation_id: str) -> None: ...
    def ar_record_held_object(self, task_id: str, held: HeldObject | None) -> None: ...


class ObservedScenePresentationSpec(Spec, Protocol):
    def ar_publish_observed_scene(self) -> None: ...

class PlacementPreviewSpec(Spec, Protocol):
    def ar_preview_placement(
        self, group: str, paths: list[PlacementPath], *, fast_pregrasp: bool = False,
    ) -> dict[str, Any]: ...

    def ar_prepare_pick_transit(self, context: Any, path: PlacementPath) -> dict[str, Any]: ...

    def ar_check_pick_from_contact(self, group: str, path: PlacementPath) -> None: ...


def matrix_pose(matrix: Any, frame_id: str) -> PoseStamped:
    value = np.asarray(rigid_matrix(matrix))
    return PoseStamped(
        frame_id=frame_id,
        position=Vector3(*value[:3, 3]),
        orientation=Quaternion(*Rotation.from_matrix(value[:3, :3]).as_quat()),
    )


class WorkflowGateway(TaskManipulationGateway):
    def __init__(self, runtime: Any, context: Any, presentation: TaskPresentationSpec) -> None:
        super().__init__(runtime, context)
        self.presentation = presentation
        self._plan: dict[str, Any] | None = None
        self._prechecked_transit: tuple[str, PlacementPath] | None = None
        self._transit_start_changed = False
        self.pickup_transit_prechecked = False
        self.effect_uncertain = False

    def command(self, action: str, **body: Any) -> Any:
        if action not in {"set_gripper_position", "execute_retained_plan"}:
            return super().command(action, **body)
        if not self.current():
            raise RuntimeError("task retired before dispatch")
        self.effect_uncertain = True
        result = super().command(action, **body)
        if result.get("status") in {"completed", "rejected"}:
            self.effect_uncertain = False
        return result

    def _refresh(self) -> bool:
        if self._retired.is_set():
            return False
        try:
            self.context = self.runtime.ar_task_read(self.context, "task_context", {})
            return time.monotonic() < self.context.deadline
        except Exception:
            return False

    def current(self) -> bool:
        return self._refresh()

    def read(self, action: str, **body: Any) -> Any:
        if not self.current():
            raise RuntimeError("task retired or expired")
        return self.runtime.ar_task_read(self.context, action, body)

    @staticmethod
    def _wire(pose: PoseStamped) -> dict[str, Any]:
        return {"position": pose.position.to_list(), "orientation": pose.orientation.to_list()}

    def _plan_result(self, action: str, body: dict[str, Any]) -> PlanResult:
        try:
            self._plan = self.command(action, **body)
        except Exception as exc:
            self._plan = None
            return PlanResult(PlanStatus.FAILED, str(exc))
        return PlanResult(PlanStatus.SUCCEEDED)

    def plan_to_poses(self, targets: dict[str, PoseStamped], **kwargs: Any) -> PlanResult:
        if tuple(targets) != (self.context.group_id,):
            return PlanResult(PlanStatus.INVALID_TARGET, "task group cannot be substituted")
        return self._plan_result(
            "plan_to_poses", self._wire(targets[self.context.group_id]) | kwargs
        )

    def plan_to_joints(self, targets: dict[str, Any], **kwargs: Any) -> PlanResult:
        if tuple(targets) != (self.context.group_id,):
            return PlanResult(PlanStatus.INVALID_TARGET, "task group cannot be substituted")
        joints = targets[self.context.group_id]
        return self._plan_result(
            "plan_to_joints",
            {
                "joints": dict(zip(joints.name, joints.position, strict=True)),
                **kwargs,
            },
        )

    def execute(self, *, blocking: bool = True) -> ExecutionResult:
        self._transit_start_changed = False
        if self._plan is None:
            return ExecutionResult(ExecutionStatus.NO_PLAN, "No task plan retained")
        plan = self._plan
        self._plan = None
        try:
            dispatch_started = time.monotonic()
            dispatch = self.command("execute_retained_plan", plan_id=plan["plan_id"])
            admitted_at = time.monotonic()
            logger.info(
                "OpenYAM retained dispatch timing",
                task_id=self.context.task_id,
                plan_id=plan["plan_id"],
                admission_s=admitted_at - dispatch_started,
                status=dispatch["status"],
            )
            if dispatch["status"] not in {"accepted", "executing", "completed"}:
                self._transit_start_changed = dispatch.get("code") == "pregrasp_start_changed"
                return ExecutionResult(ExecutionStatus.ABORTED, dispatch.get("message") or "Dispatch rejected")
            operation_id = dispatch.get("operation_id")
            if not isinstance(operation_id, str) or not operation_id:
                self.effect_uncertain = True
                return ExecutionResult(ExecutionStatus.UNCERTAIN, "Native operation identity unavailable")
            try:
                self.presentation.ar_present_retained_plan(self.context.task_id, operation_id, plan)
            except Exception:
                logger.warning("Could not queue admitted arm operation %s", operation_id, exc_info=True)
            if not blocking:
                return ExecutionResult(ExecutionStatus.ACCEPTED)
            while self.current():
                status = self.read("operation_status")
                if status["execution"] == "completed" and status.get("operation_id") == operation_id:
                    self.effect_uncertain = False
                    try:
                        self.presentation.ar_record_retained_arrival(self.context.task_id, operation_id)
                    except Exception:
                        logger.warning("Could not publish arm arrival %s", operation_id, exc_info=True)
                    return ExecutionResult(ExecutionStatus.COMPLETED)
                if status["execution"] in {"aborted", "failed", "fault", "uncertain", "timed_out"}:
                    if status["execution"] in {"aborted", "failed"}:
                        self.effect_uncertain = False
                    return ExecutionResult(
                        ExecutionStatus.ABORTED, status.get("message") or "Stopped"
                    )
                time.sleep(0.025)
            return ExecutionResult(ExecutionStatus.ABORTED, "Task retired during motion")
        except Exception as exc:
            return ExecutionResult(ExecutionStatus.ABORTED, str(exc))

    def move_to_contact(
        self, target: PoseStamped, group: str, *, retreat_obstacle: str | None = None,
        retreat_extension: bool = False,
    ) -> WorkflowOutcome:
        if group != self.context.group_id:
            return WorkflowOutcome.fail("INVALID_TARGET", "task group cannot be substituted")
        action, body = "plan_absolute_cartesian", self._wire(target)
        if retreat_obstacle is not None:
            action = "plan_retreat_after_release"
            body["obstacle"] = retreat_obstacle
            if retreat_extension:
                body["retreat_extension"] = True
        plan = self._plan_result(action, body)
        if not plan.succeeded:
            return WorkflowOutcome.fail("PLANNING_FAILED", plan.message)
        execution = self.execute()
        return (
            WorkflowOutcome.ok("Checked Cartesian leg completed")
            if execution.succeeded
            else WorkflowOutcome.fail("EXECUTION_FAILED", execution.message)
        )

    def check_grasp_path(
        self, pregrasp: PoseStamped, grasp: PoseStamped, group: str
    ) -> WorkflowOutcome:
        if group != self.context.group_id:
            return WorkflowOutcome.fail("INVALID_TARGET", "task group cannot be substituted")
        # The native planner retains the exact transit whose endpoint passed the
        # insertion check. The insertion is separately checked from feedback on arrival.
        plan = self._plan_result(
            "plan_grasp_transit", {"pregrasp": self._wire(pregrasp), "grasp": self._wire(grasp)}
        )
        if not plan.succeeded:
            return WorkflowOutcome.fail("PLANNING_FAILED", plan.message)
        assert self._plan is not None
        return WorkflowOutcome.ok("Grasp transit retained", plan_id=self._plan["plan_id"])

    def prepare_pick_transit(
        self, planner: PlacementPreviewSpec, path: PlacementPath,
    ) -> WorkflowOutcome:
        self._plan = None
        self._prechecked_transit = None
        if not self.current():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before planning")
        self._plan = planner.ar_prepare_pick_transit(self.context, path)
        self._prechecked_transit = self._plan["plan_id"], path
        return WorkflowOutcome.ok("Grasp transit retained", plan_id=self._plan["plan_id"])

    def execute_grasp_transit(self, plan_id: str, group: str) -> WorkflowOutcome:
        self.pickup_transit_prechecked = False
        if self._plan is None or self._plan["plan_id"] != plan_id or group != self.context.group_id:
            return WorkflowOutcome.fail("STALE_PLAN", "Grasp transit was replaced")
        prepared = self._prechecked_transit
        self._prechecked_transit = None
        result = self.execute()
        if self._transit_start_changed and prepared is not None and prepared[0] == plan_id:
            path = prepared[1]
            assert path.pregrasp is not None and path.grasp is not None
            fallback = self.check_grasp_path(path.pregrasp, path.grasp, group)
            if not fallback.success:
                return fallback
            result = self.execute()
        elif prepared is not None:
            self.pickup_transit_prechecked = result.succeeded
        return (
            WorkflowOutcome.ok("Grasp transit completed")
            if result.succeeded
            else WorkflowOutcome.fail("EXECUTION_FAILED", result.message)
        )

    def set_gripper_position(self, value: float, group: str) -> CommandResult:
        if group != self.context.group_id:
            return CommandResult(CommandStatus.REJECTED, "task group cannot be substituted")
        result = self.command("set_gripper_position", value=value)
        return CommandResult(
            CommandStatus.SUCCEEDED if result["status"] == "completed" else CommandStatus.REJECTED
        )

    def get_state(self) -> Any:
        return self.read("get_state")

    def measured_group_samples(self, group: str, after_ts: float) -> Any:
        return self.read("measured_group_samples", planning_group=group, after_ts=after_ts)

    def list_planning_groups(self) -> Any:
        return self.read("list_planning_groups")

    def show_grasp_proposals(self, candidates: Any) -> None:
        self.read("show_grasp_proposals", candidates=candidates)

    def report_tracking_failure(self, reason: str) -> None:
        self.read("report_tracking_failure", reason=reason)

    def clear_planned_path(self) -> None:
        self._plan = None


class TaskBoundPickAndPlaceModule(OpenYamPickAndPlaceModule):
    """Private task engine; inherited generic agent tools are explicitly hidden."""

    _task_runtime: TaskRuntimeSpec
    _task_presentation: TaskPresentationSpec
    _scene_presentation: ObservedScenePresentationSpec
    _placement_preview: PlacementPreviewSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._preview_grasps: OrderedDict[PreviewGraspKey, PreviewGrasp] = OrderedDict()
        self._preview_grasps_lock = Lock()
        self._preview_geometry: OrderedDict[tuple[str, int], Future[ApplePreviewGeometry]] = (
            OrderedDict()
        )

    @rpc
    def prepare_pickup_preview_geometry(self, object_id: str, observation_revision: int) -> None:
        self._apple_preview_geometry(object_id, observation_revision)

    def _apple_preview_geometry(
        self, object_id: str, observation_revision: int,
    ) -> ApplePreviewGeometry:
        key = object_id, observation_revision
        with self._preview_grasps_lock:
            future = self._preview_geometry.get(key)
            if future is None:
                future = Future()
                self._preview_geometry[key] = future
                compute = True
            else:
                self._preview_geometry.move_to_end(key)
                compute = False
        if compute:
            started = time.monotonic()
            try:
                cloud, scene = self._observed_geometry(*key)
                shell = fit_apple_shell(cloud, self.config.support_plane_z_m)
                center = (shell[0] if shell is not None
                          else apple_closing_center(cloud, self.config.support_plane_z_m))
                future.set_result(ApplePreviewGeometry(cloud, scene, shell, center))
                logger.info(
                    "OpenYAM Preview geometry prepared", object_id=object_id,
                    observation_revision=observation_revision, elapsed_s=time.monotonic() - started,
                )
            except Exception as error:
                with self._preview_grasps_lock:
                    self._preview_geometry.pop(key, None)
                future.set_exception(error)
            finally:
                with self._preview_grasps_lock:
                    for prior, cached in tuple(self._preview_geometry.items()):
                        if len(self._preview_geometry) <= 8:
                            break
                        if prior != key and cached.done():
                            del self._preview_geometry[prior]
        result = future.result()
        if not self._scene.confirm_pickup_source(*key):
            raise ValueError("Object observation changed during preview")
        return result

    @rpc
    def start(self) -> None:
        # Scene RPC replies decode clouds in this process. Load the native
        # decoder during blueprint startup so the first Preview can use it.
        PointCloud2.lcm_warmup()
        super().start()

    @rpc
    def set_module_ref(self, name: str, module_ref: RPCClient) -> None:
        super().set_module_ref(name, module_ref)
        if name == "_placement_preview":
            # Restored module proxies own their RPC transport independently
            # of the workflow module's RPC configuration.
            address = f"{module_ref.remote_name}/ar_check_pick_from_contact"
            module_ref.rpc.rpc_timeouts[address] = ATTAINED_PICK_CHECK_TIMEOUT_S

    def _remember_preview_grasp(self, key: PreviewGraspKey, grasp: PreviewGrasp) -> None:
        with self._preview_grasps_lock:
            self._preview_grasps[key] = grasp
            self._preview_grasps.move_to_end(key)
            if len(self._preview_grasps) > 32:
                self._preview_grasps.popitem(last=False)

    def _preferred_grasp_batch(
        self, object_id: str, planning_group: str | None, cloud: PointCloud2, scene: PointCloud2,
        failed_grasps: list[np.ndarray],
    ) -> ProposalBatch | None:
        intent = getattr(self, "_accepted_intent", None)
        if intent is None or object_id != intent.object_id or planning_group != intent.group_id:
            return None
        key = (
            object_id, intent.observation_revision, intent.group_id, rigid_matrix(intent.frozen_box_pose),
            None if intent.target_revision == 0 else rigid_matrix(intent.native_destination),
            tuple(intent.box_size),
        )
        with self._preview_grasps_lock:
            preview = self._preview_grasps.get(key)
        if preview is None:
            return None
        pose = PoseStamped(
            ts=cloud.ts, frame_id=cloud.frame_id, position=preview.pose.position,
            orientation=preview.pose.orientation,
        )
        candidate = GraspCandidate(Pose(pose.position, pose.orientation), score=preview.raw_score)
        registered = GraspCandidateArray(Header(cloud.ts, cloud.frame_id), [candidate])
        candidates, quality = self._grasp_quality.filter(
            registered, cloud, scene, support_z=self.config.support_plane_z_m,
            approach_distance=preview.standoff, failed_grasps=failed_grasps,
            historical_fallback=preview.historical_fallback,
        )
        logger.info(
            "OpenYAM preview grasp live geometry",
            accepted=bool(candidates.candidates), object_id=object_id,
            observation_revision=intent.observation_revision, rejected=quality["rejected"],
        )
        if not candidates.candidates:
            return None
        quality["retained"][0]["historical_fallback"] = preview.historical_fallback
        return candidates, quality, iter([(0, candidates.candidates[0], pose, preview.standoff, "preview")])

    def _observed_geometry(self, object_id: str, revision: int) -> tuple[PointCloud2, PointCloud2]:
        return self._checked_geometry(*self._scene.get_pickup_snapshot(object_id, revision))

    def _checked_geometry(self, cloud: PointCloud2, scene: PointCloud2) -> tuple[PointCloud2, PointCloud2]:
        if cloud.frame_id != self.config.planning_frame or scene.frame_id != cloud.frame_id:
            raise ValueError("Object and scene must share the planning frame")
        if not math.isfinite(cloud.ts) or not abs(scene.ts - cloud.ts) <= self.config.max_scene_skew_s:
            raise ValueError("Matching scene geometry is unavailable")
        return cloud, scene

    def _pickup_geometry(self, object_id: str) -> tuple[PointCloud2, PointCloud2]:
        return self._checked_geometry(*self._scene.get_live_pickup_snapshot(
            object_id, self._accepted_intent.observation_revision
        ))

    def _before_pick_effect(self, object_id: str) -> WorkflowOutcome | None:
        if not self._scene.confirm_pickup_source(object_id, self._accepted_intent.observation_revision):
            return WorkflowOutcome.fail("STALE_OBSERVATION", "Object observation changed; scan again")
        return None

    def _check_pick_candidate(
        self, pregrasp: PoseStamped, grasp: PoseStamped, group: str,
    ) -> WorkflowOutcome | None:
        intent = getattr(self, "_accepted_intent", None)
        if intent is None:
            return None
        destination = None if intent.attempt_id else intent.native_destination
        path = self._pickup_path(
            intent.object_id, intent.box_size, intent.frozen_box_pose, destination, pregrasp, grasp,
        )
        started = time.monotonic()
        try:
            checked = self._manipulation.prepare_pick_transit(self._placement_preview, path)
        except (PreviewCandidatesExhausted, RemoteError) as error:
            if isinstance(error, RemoteError) and error.remote_type != (
                f"{PreviewCandidatesExhausted.__module__}.{PreviewCandidatesExhausted.__name__}"
            ):
                raise
            failure = WorkflowOutcome.fail("PLANNING_FAILED", error.args[0])
            failure.metadata["completed_pick_legs"] = error.args[1]
            logger.info(
                "OpenYAM Execute loaded path rejected",
                task_id=intent.task_id, elapsed_s=time.monotonic() - started,
                completed_legs=error.args[1], reason=error.args[0],
            )
            return failure
        if checked.success:
            logger.info(
                "OpenYAM Execute loaded path checked",
                task_id=intent.task_id, elapsed_s=time.monotonic() - started,
                includes_placement=destination is not None,
            )
        return checked

    def _pickup_path(
        self, object_id: str, box_size: tuple[float, float, float], source: Any,
        destination: Any, pregrasp: PoseStamped, grasp: PoseStamped,
    ) -> PlacementPath:
        tcp_from_object = np.linalg.inv(pose_matrix(grasp)) @ np.asarray(source)
        place = None if destination is None else matrix_pose(
            np.asarray(destination) @ np.linalg.inv(tcp_from_object), grasp.frame_id,
        )
        lift = PoseStamped(
            frame_id=grasp.frame_id,
            position=grasp.position + Vector3(0, 0, self.config.lift_distance_m),
            orientation=grasp.orientation,
        )
        return PlacementPath(
            pregrasp, grasp, lift,
            self._offset_pose(place, self.config.pregrasp_offset) if place is not None else None,
            place, object_id, box_size, tcp_from_object,
        )

    def _check_attained_pick_path(
        self, requested: PoseStamped, grasp: PoseStamped, group: str,
    ) -> WorkflowOutcome | None:
        intent = getattr(self, "_accepted_intent", None)
        if intent is None:
            return None
        if not self._task_current():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before planning")
        # Nominal transit already checks all legs. Repeat only if measured
        # contact drift or a correction materially changes the payload pose.
        distance, angle = pose_error(grasp, requested)
        if (
            distance <= 0.003 and angle <= 2.0
            and getattr(self._manipulation, "pickup_transit_prechecked", False)
        ):
            return None
        path = replace(self._pickup_path(
            intent.object_id, intent.box_size, intent.frozen_box_pose,
            None if intent.attempt_id else intent.native_destination, grasp, grasp,
        ), pregrasp=None, starts_at_contact=True)
        started = time.monotonic()
        try:
            self._placement_preview.ar_check_pick_from_contact(group, path)
        except TimeoutError:
            failure = WorkflowOutcome.fail("PLANNING_FAILED", "Loaded path check timed out")
            failure.metadata["completed_pick_legs"] = 2
            return failure
        except (PreviewCandidatesExhausted, RemoteError) as error:
            if isinstance(error, RemoteError) and error.remote_type != (
                f"{PreviewCandidatesExhausted.__module__}.{PreviewCandidatesExhausted.__name__}"
            ):
                raise
            failure = WorkflowOutcome.fail("PLANNING_FAILED", error.args[0])
            failure.metadata["completed_pick_legs"] = error.args[1]
            logger.info(
                "OpenYAM attained loaded path rejected",
                task_id=intent.task_id, completed_legs=error.args[1], reason=error.args[0],
            )
            return failure
        logger.info(
            "OpenYAM attained loaded path checked",
            task_id=intent.task_id, elapsed_s=time.monotonic() - started,
        )
        return None

    def _prepare_candidates(self, cloud, scene, *, failed_grasps=None, sample_limit=None):
        started = time.monotonic()
        raw = self._propose_grasps(cloud, sample_limit)
        logger.info(
            "OpenYAM grasp proposals received",
            count=len(raw.candidates), elapsed_s=time.monotonic() - started,
        )

        def checked(batch, distance, historical_fallback):
            return self._grasp_quality.filter(
                batch, cloud, scene, support_z=self.config.support_plane_z_m,
                approach_distance=distance, failed_grasps=failed_grasps,
                historical_fallback=historical_fallback,
            )

        def check_standoffs(batch, *, historical_fallback=False):
            nominal = self.config.pregrasp_offset
            shorter = self.config.pregrasp_fallback_offset_m
            retained, report = checked(batch, nominal, historical_fallback)
            for item in report["retained"]:
                item["checked_standoff"] = nominal
            blocked = report.pop("sweep_blocked")
            if blocked and shorter < nominal:
                blocked_batch = type(batch)(batch.header, [batch.candidates[index] for index in blocked])
                fallback, alternate = checked(blocked_batch, shorter, historical_fallback)
                for item in alternate["retained"]:
                    item["checked_standoff"] = shorter
                retained = type(raw)(raw.header, [*retained.candidates, *fallback.candidates])
                report["retained"].extend(alternate["retained"])
                report["shorter_standoff_rejected"] = alternate["rejected"]
            return retained, report

        retained, report = check_standoffs(raw)
        collision_blocked = report.pop("collision_blocked", [])
        capture_blocked = report.pop("capture_blocked", [])
        if retained.candidates or not raw.candidates:
            return retained, report

        retained, historical = check_standoffs(raw, historical_fallback=True)
        report["historical_fallback"] = {
            "rejected": historical["rejected"], "retained_count": len(retained.candidates),
        }
        if "shorter_standoff_rejected" in historical:
            report["historical_fallback"]["shorter_standoff_rejected"] = historical[
                "shorter_standoff_rejected"
            ]
        if retained.candidates:
            for item in historical["retained"]:
                item["historical_fallback"] = True
            report["retained"] = historical["retained"]
            return retained, report

        collision = sorted(set(collision_blocked + historical.get("collision_blocked", [])))
        if collision:
            shallower = [(retreat, 0.0) for retreat in (0.005, 0.010, 0.015, 0.025, 0.035)]
            retained = self._checked_contact_variants(
                raw, collision, shallower, None, check_standoffs, report,
            )
            if retained.candidates:
                return retained, report
        indices = sorted(set(collision + capture_blocked + historical.get("capture_blocked", [])))
        if indices:
            recentered = ((0.025, 0.5), (0.025, 1.0), (0.009, 1.0), (-0.009, 1.0))
            center = np.median(cloud.points_f32(), axis=0)
            retained = self._checked_contact_variants(
                raw, indices, recentered, center, check_standoffs, report,
            )
        return retained, report

    @staticmethod
    def _checked_contact_variants(raw, indices, offsets, center, check_standoffs, report):
        """Keep the first two checked poses at each depth available to IK."""
        recovered = []
        for retreat, fraction in offsets:
            variants = []
            for index in indices:
                original = raw.candidates[index]
                tcp = pose_matrix(original)
                axis = tcp[:3, 2]
                point = tcp[:3, 3] + retreat * axis
                if center is not None:
                    delta = center - tcp[:3, 3]
                    lateral = delta - (delta @ axis) * axis
                    lateral *= min(1., .012 / max(1e-6, float(np.linalg.norm(lateral))))
                    point += fraction * lateral
                pose = Pose(Vector3(*point), original.pose.orientation)
                variants.append(GraspCandidate(pose, original.score))
            shifted = type(raw)(raw.header, variants)
            checked, adjusted = check_standoffs(shifted)
            historical = not checked.candidates
            if historical:
                checked, adjusted = check_standoffs(shifted, historical_fallback=True)
            summary = {
                "retreat_m": retreat, "rejected": adjusted["rejected"],
                "retained_count": len(checked.candidates),
            }
            if center is None:
                summary["historical"] = historical
                report.setdefault("shallower_contacts", []).append(summary)
            else:
                summary["centering_fraction"] = fraction
                report.setdefault("recentered_contacts", []).append(summary)
            for candidate, quality in zip(checked.candidates[:2], adjusted["retained"][:2], strict=True):
                recovered.append(candidate)
                report["retained"].append({
                    **quality, "contact_retreat_m": retreat, "historical_fallback": historical,
                })
        return type(raw)(raw.header, recovered)

    @rpc
    def preview_staged_placement(
        self,
        object_id: str,
        observation_revision: int,
        group: str,
        source: Any,
        destination: Any,
        box_size: tuple[float, float, float],
        held: HeldObject | None = None,
        label: str = "",
    ) -> dict[str, Any]:
        if held is not None:
            if destination is None:
                raise ValueError("An object is already held")
            target = matrix_pose(
                np.asarray(rigid_matrix(destination)) @ np.linalg.inv(held.tcp_from_object),
                self.config.planning_frame,
            )
            path = PlacementPath(
                None, None, None, self._offset_pose(target, self.config.pregrasp_offset), target,
                object_id, box_size, np.asarray(held.tcp_from_object), held.attachment_revision,
            )
            result = dict(self._placement_preview.ar_preview_placement(group, [path]))
            result.pop("_candidate_index", None)
            return result
        apple_shell = center = None
        if label.casefold() == "apple":
            geometry = self._apple_preview_geometry(object_id, observation_revision)
            cloud, scene, apple_shell, center = (
                geometry.cloud, geometry.scene, geometry.shell, geometry.center,
            )
        else:
            cloud, scene = self._observed_geometry(object_id, observation_revision)
        source = np.asarray(rigid_matrix(source))
        destination_key = None if destination is None else rigid_matrix(destination)
        destination = None if destination_key is None else np.asarray(destination_key)
        cache_key = (
            object_id, observation_revision, group, rigid_matrix(source), destination_key, tuple(box_size),
        )
        exhausted = ""
        deepest_failure = -1
        batches = self._proposal_batches(
            cloud, scene, may_repropose=lambda: bool(exhausted), closing_center=center,
            apple_shell=apple_shell,
        )
        for candidates, quality, options in batches:
            if candidates.header.frame_id != self.config.planning_frame:
                raise ValueError("Grasp candidates are in the wrong frame")
            if not candidates.candidates:
                logger.info(
                    "OpenYAM preview grasp geometry rejected",
                    object_id=object_id,
                    observation_revision=observation_revision,
                    quality=quality,
                )
                if not self._scene.confirm_pickup_source(object_id, observation_revision):
                    raise ValueError("Object observation changed during preview")
                exhausted = exhausted or "No clear grasp found"
                continue
            if not self._scene.confirm_pickup_source(object_id, observation_revision):
                raise ValueError("Object observation changed during preview")
            # Keep normal options lazy. Only the short IK misses are tried with
            # the configured search budget if no fast candidate succeeds.
            deferred = []
            fast_options = (
                (rank, grasp, distance, self._pickup_path(
                    object_id, box_size, source, destination, self._offset_pose(grasp, distance), grasp,
                ), True)
                for rank, _, grasp, distance, _ in options
                if apple_shell is None or self._grasp_quality.apple_bite(pose_matrix(grasp), apple_shell)[0]
            )
            full_options = ((*option, False) for option in deferred)
            for rank, grasp, distance, path, fast in chain(fast_options, full_options):
                try:
                    result = dict(self._placement_preview.ar_preview_placement(
                        group, [path], fast_pregrasp=fast,
                    ))
                except (PreviewCandidatesExhausted, PreviewPregraspDeferred, RemoteError) as error:
                    if isinstance(error, RemoteError):
                        failure_class = {
                            f"{cls.__module__}.{cls.__name__}": cls
                            for cls in (PreviewCandidatesExhausted, PreviewPregraspDeferred)
                        }.get(error.remote_type)
                        if failure_class is None:
                            raise
                    else:
                        failure_class = type(error)
                    if not self._scene.confirm_pickup_source(object_id, observation_revision):
                        raise ValueError("Object observation changed during preview") from error
                    if failure_class is PreviewPregraspDeferred:
                        if not fast:
                            raise
                        deferred.append((rank, grasp, distance, path))
                        continue
                    reason, completed_legs = error.args
                    if not exhausted or completed_legs > deepest_failure:
                        deepest_failure = completed_legs
                        exhausted = reason
                    continue
                if not self._scene.confirm_pickup_source(object_id, observation_revision):
                    raise ValueError("Object observation changed during preview")
                if result.pop("_candidate_index", None) == 0:
                    metrics = quality["retained"][rank]
                    self._remember_preview_grasp(cache_key, PreviewGrasp(
                        grasp, distance, metrics["raw_score"], metrics.get("historical_fallback", False),
                    ))
                    logger.info(
                        "OpenYAM Preview grasp selected",
                        object_id=object_id, observation_revision=observation_revision,
                        grasp=self._pose_record(grasp), standoff_m=distance,
                        proposal_source=metrics.get("proposal_source", "graspgenx"),
                    )
                return result
            exhausted = exhausted or "No grasp candidate was reachable"
        raise ValueError(exhausted or "No grasp candidate was reachable")

    # Native skill introspection looks up effective attributes. These overrides
    # deliberately carry no @skill marker; only the immutable-ID facade is public.
    def pick_object(self, *args: Any, **kwargs: Any) -> None:
        raise RuntimeError("Use the accepted task facade")

    def place_at(self, *args: Any, **kwargs: Any) -> None:
        raise RuntimeError("Use the accepted task facade")

    def propose_grasps(self, *args: Any, **kwargs: Any) -> None:
        raise RuntimeError("Use the accepted task facade")

    def scan_objects(self, *args: Any, **kwargs: Any) -> None:
        raise RuntimeError("Use the accepted task facade")

    def _command_and_settle(
        self, position: float, planning_group: str, arrival_tolerance: float | None = None
    ) -> GripperSettle:
        # Capture evidence immediately before a closure RPC. If transport loses
        # its reply after dispatch, the object must survive as uncertain.
        baseline = self._hold_feedback(planning_group)
        closing = position == self.config.grasp_verification.closed_position
        measured = None
        if closing:
            state = self._manipulation.get_state().groups[planning_group]
            measured = state.end_effector_pose
            if measured is None:
                raise RuntimeError("No measured TCP before closure")
            self._held_context = replace(
                HeldObject.after_closure(self._accepted_intent, pose_matrix(measured), 1),
                state="uncertain",
            )
            # Register the pending physical effect before dispatch, so Stop
            # during jaw settling cannot admit a second pick in the gap.
            self._task_presentation.ar_record_held_object(
                self._accepted_intent.task_id, self._held_context
            )
        try:
            if closing and self._accepted_intent.label.casefold() == "apple":
                return self._settle_apple_closure(planning_group, arrival_tolerance, baseline)
            return self._settle_acquired_gripper(position, planning_group, arrival_tolerance, baseline)
        except Exception:
            if closing and measured is not None:
                self._held_context = replace(
                    HeldObject.after_closure(self._accepted_intent, pose_matrix(measured), 1),
                    state="uncertain",
                )
                self._holding_object = True
                self._record_uncertain()
            raise

    def _settle_apple_closure(
        self, group: str, arrival_tolerance: float | None,
        baseline: tuple[float, float | None] | None,
    ) -> GripperSettle:
        """Reduce travel into first pad contact before applying the normal closing clamp."""
        config = self.config.grasp_verification
        closed = config.closed_position
        travel = config.open_position - closed
        precontact = closed + APPLE_PRECONTACT_OPENING * travel
        contact = closed + APPLE_CONTACT_OPENING * travel
        tolerance = APPLE_CLOSURE_STEP_TOLERANCE * travel
        elapsed = 0.0
        contact_obstructed = False
        for target in (precontact, contact, closed):
            if not self._task_current():
                raise RuntimeError("Task retired during apple closure")
            timestamp, opening = baseline if baseline is not None else (float("nan"), None)
            if opening is None or not math.isfinite(opening) or not (
                -0.1 <= time.time() - timestamp <= self.config.max_joint_state_age_s
            ):
                return GripperSettle(False, None, False, elapsed)
            if target == closed and contact_obstructed:
                # The contact stage already established pad obstruction. The
                # clamp can build load without further encoder travel.
                result = self._settle_acquired_gripper(
                    target, group, tolerance, baseline, settled_reference=opening,
                )
            else:
                result = self._settle_acquired_gripper(
                    target, group, arrival_tolerance if target == closed else tolerance, baseline,
                )
            elapsed += result.elapsed
            if target == closed:
                return replace(result, elapsed=elapsed)
            reading = result.position
            if reading is None or not result.settled:
                return replace(result, settled=False, elapsed=elapsed)
            # First arrive above the observed apple contact band. At the
            # second stage, progress into that band can stop on the fruit.
            upper = (
                target + tolerance
                if target == precontact
                else closed + APPLE_CONTACT_OBSTRUCTION_LIMIT * travel
            )
            if not target - tolerance <= reading <= upper:
                logger.info("OpenYAM apple closure stage blocked", target=target, readback=reading)
                return replace(result, settled=False, elapsed=elapsed)
            logger.info("OpenYAM apple closure stage reached", target=target, readback=reading)
            if target == contact:
                contact_obstructed = reading > contact + tolerance
            baseline = self._hold_feedback(group)
            if baseline is not None and baseline[1] is not None and abs(baseline[1] - reading) > tolerance:
                return GripperSettle(False, baseline[1], result.moved, elapsed)
        raise AssertionError("Apple closure must include the final clamp")

    def _settle_acquired_gripper(
        self, position: float, group: str, arrival_tolerance: float | None,
        baseline: tuple[float, float | None] | None,
        *, settled_reference: float | None = None,
    ) -> GripperSettle:
        config = self.config.grasp_verification
        before_dispatch = time.time()
        initial = None if baseline is None else baseline[1]
        if baseline is not None and not (
            -0.1 <= before_dispatch - baseline[0] <= self.config.max_joint_state_age_s
        ):
            initial = None
        result = self._manipulation.set_gripper_position(position, group)
        if not result.succeeded:
            raise RuntimeError(
                f"Gripper command to {position:.2f} on {group} was not accepted: {result.message}"
            )
        latest = time.time()
        buffered: float | None = None

        def read() -> float | None:
            nonlocal latest, buffered, initial
            if buffered is not None:
                reading, buffered = buffered, None
                return reading
            feedback = self._hold_feedback(group)
            if feedback is None:
                return None
            timestamp, reading = feedback
            if not (
                timestamp > latest
                and -0.1 <= time.time() - timestamp <= self.config.max_joint_state_age_s
            ):
                return None
            latest = timestamp
            if reading is None:
                return None
            before, initial = initial, None
            if before is not None and abs(reading - before) > config.settle_tolerance:
                # The first post-dispatch sample can already show completed
                # travel. Seed movement with the earlier reading only when
                # the new sample resets the native stillness count.
                buffered = reading
                return before
            return reading

        return await_gripper_settle(
            read, position if settled_reference is None else settled_reference,
            config, arrival_tolerance=arrival_tolerance,
            sleep=time.sleep, clock=time.monotonic,
        )

    def _close_stationary_and_verify(self, group: str, contact_pose: PoseStamped):
        failure = super()._close_stationary_and_verify(group, contact_pose)
        if failure is not None and failure.error_code == "CANCELLED" and self._held_context is None:
            return failure
        if failure is None:
            state = self._manipulation.get_state().groups[group]
            if state.end_effector_pose is None:
                raise RuntimeError("No measured TCP after verified closure")
            previous_revision = (
                0 if self._held_context is None else self._held_context.attachment_revision
            )
            self._held_context = replace(
                HeldObject.after_closure(
                    self._accepted_intent, pose_matrix(state.end_effector_pose), previous_revision + 1
                ),
                state="lifting", jaw_position=state.gripper_position,
            )
            # Persist before lift, so interruption cannot erase a verified hold.
            self._task_presentation.ar_record_held_object(
                self._accepted_intent.task_id, self._held_context
            )
            self._attach_payload(group)
            self._pickup_catalog_revision = self._scene.forget(self._accepted_intent.object_id)
            self._scene_presentation.ar_publish_observed_scene()
        elif confirmed_empty_close(failure):
            self._held_context = None
            self._task_presentation.ar_record_held_object(self._accepted_intent.task_id, None)
        else:
            state = self._manipulation.get_state().groups[group]
            measured = state.end_effector_pose
            if measured is not None:
                self._held_context = replace(
                    HeldObject.after_closure(self._accepted_intent, pose_matrix(measured), 1),
                    state="uncertain",
                )
                self._holding_object = True
                self._record_uncertain()
        return failure

    def _attach_payload(self, group: str, *, held: HeldObject | None = None) -> None:
        from dimos.ar.manipulation.payload import PayloadBox

        held = held or self._held_context
        if held is None:
            raise RuntimeError("No observed payload context")
        transform = np.asarray(held.tcp_from_object)
        tip = next(g.tip_frame for g in self._manipulation.list_planning_groups() if g.id == group)
        # The legacy sweeps are fingers only; palm remains part of the arm model.
        payload = PayloadBox(
            held.object_id,
            held.attachment_revision,
            tip,
            held.box_size,
            tuple(transform[:3, 3]),
            tuple(Rotation.from_matrix(transform[:3, :3]).as_euler("xyz")),
            ("arm/tip_left", "arm/tip_right"),
        )
        reply = self._manipulation.command("set_payload", payload=payload)
        if reply.get("status") != "completed":
            raise RuntimeError("Native runtime could not update the payload model")

    def _hold_feedback(self, group: str) -> tuple[float, float | None] | None:
        if group != self._manipulation.context.group_id:
            return None
        return self._manipulation.read("gripper_measurement")

    def _clear_payload_if_jaws_fully_closed(self) -> bool:
        """Clear a lost payload only after distinct, fresh empty-jaw samples."""
        if self._held_context is None or self._manipulation.effect_uncertain:
            return False
        cfg = self.config.grasp_verification
        previous = 0.0
        samples = 0
        deadline = time.monotonic() + self.config.hold_verification_s + 0.6
        while time.monotonic() < deadline and self._manipulation.current():
            feedback = self._manipulation.read("gripper_measurement")
            if feedback is None or feedback[1] is None:
                samples = 0
                time.sleep(0.05)
                continue
            ts, position = feedback
            if not -0.1 <= time.time() - ts <= self.config.max_joint_state_age_s:
                samples = 0
                time.sleep(0.05)
                continue
            if ts > previous:
                previous = ts
                fully_closed = (
                    abs(position - cfg.closed_position) <= cfg.settle_tolerance
                )
                samples = samples + 1 if fully_closed else 0
            if samples == 3:
                self._manipulation.command("set_payload", payload=None)
                self._holding_object = False
                self._held_context = None
                self._task_presentation.ar_record_held_object(self._accepted_intent.task_id, None)
                return True
            time.sleep(0.05)
        return False

    def _release_failed_close_at_contact(self, group: str) -> WorkflowOutcome | None:
        """Reopen a stalled close while the object is still over its original support."""
        if self._held_context is None or self._last_grasp_leg is None:
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Supported contact is unavailable")
        _, contact, contact_group = self._last_grasp_leg
        reached = self._fresh_group_pose(group)
        if reached is None or group != contact_group:
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Fresh contact pose is unavailable")
        if not self._at_source_support(reached, contact):
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Arm left the supported contact")
        if failure := self._open_gripper(group, "at the original supported contact"):
            return failure
        self._holding_object = False
        self._held_context = None
        self._task_presentation.ar_record_held_object(self._accepted_intent.task_id, None)
        return None

    def _at_source_support(self, reached: PoseStamped, contact: PoseStamped) -> bool:
        distance, angle = pose_error(reached, contact)
        return (
            distance <= self.config.contact_position_tolerance_m
            and angle <= self.config.contact_orientation_tolerance_deg
            and abs(reached.position.z - contact.position.z) <= RELEASE_HEIGHT_TOLERANCE_M
        )

    def _recover_unverified_lift(self, group: str) -> WorkflowOutcome | None:
        """Set a possible load back on its original support using the checked lift corridor."""
        held = self._held_context
        if held is None or held.state != "lifting" or self._last_grasp_leg is None:
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Lift recovery context unavailable")
        feedback = self._hold_feedback(group)
        cfg = self.config.grasp_verification
        if (
            feedback is None or feedback[1] is None
            or not -0.1 <= time.time() - feedback[0] <= self.config.max_joint_state_age_s
            or not cfg.held_low < feedback[1] < cfg.held_high
        ):
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Fresh obstructed jaw feedback unavailable")
        pregrasp, contact, contact_group = self._last_grasp_leg
        reached = self._fresh_group_pose(group)
        if reached is None or group != contact_group:
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Fresh lift pose is unavailable")
        displacement = pose_matrix(reached)[:3, 3] - pose_matrix(contact)[:3, 3]
        _, angle = pose_error(reached, contact)
        if not (
            np.linalg.norm(displacement[:2]) <= self.config.contact_position_tolerance_m
            and 0.0 <= displacement[2] <= (
                self.config.lift_distance_m + self.config.contact_position_tolerance_m
            )
            and angle <= self.config.contact_orientation_tolerance_deg
        ):
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Arm left the original lift corridor")
        if failure := self._servo(reached, contact, group):
            return failure
        reached = self._fresh_group_pose(group)
        if reached is None:
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Fresh release pose is unavailable")
        if not self._at_source_support(reached, contact):
            return WorkflowOutcome.fail("GRASP_RECOVERY_FAILED", "Arm did not reach source support")
        if failure := self._open_gripper(group, "at the original supported contact"):
            return failure
        obstacle = released_box(
            held.object_id, held.box_size, self.config.planning_frame,
            pose_matrix(reached) @ np.asarray(held.tcp_from_object),
        )
        self._manipulation.command("release_payload", obstacle=obstacle, scoped_finger_retreat=True)
        self._holding_object = False
        self._held_context = None
        self._task_presentation.ar_record_held_object(self._accepted_intent.task_id, None)
        failure = self._retreat_after_release(
            reached, pregrasp, group, obstacle.name,
        ) or self._return_home(group, settle_for_scan=True)
        if failure is None:
            self._manipulation.command("clear_retreat_obstacle", name=obstacle.name)
        return failure

    def _record_uncertain(self) -> None:
        if self._held_context is not None:
            self._held_context = replace(self._held_context, state="uncertain")
            self._task_presentation.ar_record_held_object(
                self._accepted_intent.task_id, self._held_context
            )

    def _task_failure(self, result: WorkflowOutcome) -> tuple[WorkflowOutcome, HeldObject | None]:
        if self._manipulation.effect_uncertain:
            self._record_uncertain()
            result.metadata["effect_uncertain"] = True
        if (
            result.error_code not in {"CANCELLED", "RESET_FAILED"}
            and not result.metadata.get("effect_uncertain")
            and not result.metadata.get("reset_completed")
            and (
                (self._held_context is None and not self._holding_object)
                or (self._held_context is not None and self._held_context.state == "held")
            )
            and self._task_current()
        ):
            try:
                reset_failure = self._return_home(self._accepted_intent.group_id, settle_for_scan=True)
            except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                reset_failure = WorkflowOutcome.fail("RESET_FAILED", str(error))
            result.metadata["reset_completed"] = reset_failure is None
            if reset_failure is not None:
                result.metadata["reset_reason"] = reset_failure.message
                logger.warning("OpenYAM failure reset incomplete", reason=reset_failure.message)
            elif self._held_context is not None:
                try:
                    if self._clear_payload_if_jaws_fully_closed():
                        result.metadata["payload_lost_during_recovery"] = True
                except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                    logger.warning("OpenYAM payload reconciliation deferred", reason=str(error))
        completed = result.metadata.get("completed_pick_legs")
        stages = ("approach", "insertion", "loaded lift", "loaded transit", "placement", "retreat")
        if type(completed) is int and 0 <= completed < len(stages):
            result.metadata["planner_reason"] = result.message
            result.message = f"No reachable {stages[completed]} path"
        elif result.error_code == "CONTACT_NOT_SUPPORTED":
            rejected = result.metadata.get("contact_quality", {}).get("rejected", {})
            result.metadata["contact_reason"] = result.message
            if any(rejected.get(reason) for reason in (
                "scene_insertion_collision", "support_plane_collision", "palm_object_collision",
            )):
                result.message = "Grasp blocked. Reposition and detect again."
            elif rejected.get("object_does_not_fit"):
                result.message = "Grasp did not fit. Turn the object."
            else:
                result.message = "Grip not secure. Reposition the object."
        return result, self._held_context

    def _pick_accepted_source(self, intent: AcceptedIntent) -> WorkflowOutcome:
        """Retry a safely recovered pickup using fresh geometry and the same destination."""
        self._holding_object = False
        self._failed_grasps = []
        self._last_grasp_leg = None
        self._minimum_observation_ts = 0.0
        self._pickup_catalog_revision: int | None = None
        for attempt in range(1, self.config.max_pick_attempts + 1):
            result = self._pick_once(intent.object_id, intent.group_id)
            result.metadata["grasp_attempts"] = attempt
            if result.success or self._manipulation.effect_uncertain or not self._task_current():
                return result
            can_retry = attempt < self.config.max_pick_attempts
            retry_catalog_revision = None
            lost = (result.error_code == "HOLD_VERIFICATION_FAILED"
                    and self._clear_payload_if_jaws_fully_closed())
            empty = (
                confirmed_empty_close(result)
                and not self._holding_object and self._held_context is None
            )
            if lost:
                result = WorkflowOutcome.fail("HOLD_LOST", "Grip lost. Detect object again.")
                result.metadata["grasp_attempts"] = attempt
                if not can_retry or self._pickup_catalog_revision is None:
                    return result
                retry_catalog_revision = self._pickup_catalog_revision
                failure = self._clear_view_for_pickup_retry(from_lift=True)
            elif (result.error_code == "HOLD_VERIFICATION_FAILED"
                  and self._last_grasp_leg is not None and self._held_context is not None):
                failure = self._recover_unverified_lift(intent.group_id)
                if failure is None:
                    result.metadata.update(reset_completed=True, released_at_source_support=True)
                    if not can_retry or self._pickup_catalog_revision is None:
                        return result
                    self._minimum_observation_ts = time.time()
                    self._last_grasp_leg = None
                    retry_catalog_revision = self._pickup_catalog_revision
            elif empty:
                if not can_retry:
                    return result
                failure = self._clear_view_for_pickup_retry()
            elif (result.error_code == "GRASP_VERIFICATION_FAILED"
                  and not confirmed_empty_close(result) and self._last_grasp_leg is not None):
                failure = self._release_failed_close_at_contact(intent.group_id)
                if failure is None:
                    result.metadata["released_at_source_support"] = True
                    if not can_retry:
                        return result
                    failure = self._clear_view_for_pickup_retry()
            elif (can_retry and not self._holding_object and self._held_context is None
                  and result.error_code in {"PLANNING_FAILED", "CONTACT_NOT_SUPPORTED",
                                            "INSUFFICIENT_GRASP_QUALITY"}
                  and result.message != "Arm starts in collision"):
                failure = self._return_home(intent.group_id, settle_for_scan=True)
                if failure is None:
                    result.metadata["reset_completed"] = True
                    self._minimum_observation_ts = time.time()
                    self._last_grasp_leg = None
            else:
                return result
            if failure is not None:
                failure.metadata.update(grasp_attempts=attempt, original_failure=result.message)
                return failure
            # Acquire only RGB-D captured after clearing the view.
            time.sleep(self.config.retry_frame_settle_s)
            if not self._task_current():
                stopped = WorkflowOutcome.fail("CANCELLED", "Task retired before retry")
                stopped.metadata["grasp_attempts"] = attempt
                return stopped
            try:
                refreshed = self._scene.redetect_pickup_source(
                    intent.object_id, intent.observation_revision,
                    retry_catalog_revision,
                    self._minimum_observation_ts,
                )
            except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                logger.info("OpenYAM pickup source redetection failed", reason=str(error))
                refreshed = None
            if not refreshed or not self._task_current():
                return result
            source = np.array(intent.frozen_box_pose)
            source[:3, 3] = refreshed["center"]
            intent = replace(
                intent, observation_revision=refreshed["revision"],
                frozen_box_pose=rigid_matrix(source), box_size=tuple(refreshed["size"]),
            )
            self._accepted_intent = intent
            self._scene_presentation.ar_publish_observed_scene()
        raise AssertionError("Pickup attempts must be positive")

    def _clear_view_for_pickup_retry(self, *, from_lift: bool = False) -> WorkflowOutcome | None:
        if self._last_grasp_leg is None:
            return WorkflowOutcome.fail("RETRY_BACKOFF_FAILED", "No completed grasp approach")
        _, contact, group = self._last_grasp_leg
        reached = self._fresh_group_pose(group)
        if reached is None:
            return WorkflowOutcome.fail("RETRY_BACKOFF_FAILED", "Fresh pickup pose is unavailable")
        clearance = min(self.config.lift_distance_m, 0.04)
        attained_lift = max(0.0, reached.position.z - contact.position.z) if from_lift else 0.0
        rise = clearance - attained_lift
        if rise > 0:
            clear = PoseStamped(
                frame_id=reached.frame_id, orientation=reached.orientation,
                position=reached.position + Vector3(0, 0, rise),
            )
            if failure := self._servo(reached, clear, group):
                return failure
        self._last_grasp_leg = None
        self._minimum_observation_ts = time.time()
        logger.info("OpenYAM pickup retry view clear", group=group, from_lift=from_lift)
        return None

    def _place_observed_apple(
        self, target: PoseStamped, observation_pose: PoseStamped, group: str,
    ) -> tuple[PoseStamped, WorkflowOutcome | None]:
        """Use a synchronized apple observation above the release support."""
        held = self._held_context
        if held is None or held.label.casefold() != "apple":
            return target, self._servo(observation_pose, target, group)
        reached = self._fresh_group_pose(group)
        if reached is None:
            return target, self._servo(observation_pose, target, group)
        distance, angle = pose_error(reached, observation_pose)
        if (
            not math.isfinite(distance + angle)
            or distance > RELEASE_HEIGHT_TOLERANCE_M
            or angle > self.config.contact_orientation_tolerance_deg
        ):
            return target, self._servo(reached, target, group)
        world_from_tcp = pose_matrix(reached)
        attachment = np.asarray(held.tcp_from_object).copy()
        expected = (world_from_tcp @ attachment)[:3, 3]
        observed = self._scene.observe_carried_apple(
            tuple(expected.tolist()), float(np.median(held.box_size)),
        )
        if observed is None:
            return target, self._servo(reached, target, group)
        release_height = (pose_matrix(target) @ attachment)[2, 3]
        if observed[2] < release_height + RELEASE_HEIGHT_TOLERANCE_M:
            return target, self._servo(reached, target, group)
        delta = np.asarray(observed[:2]) - expected[:2]
        shift = float(np.linalg.norm(delta))
        if not 0.005 < shift <= 0.040:
            return target, self._servo(reached, target, group)
        # Rebase the payload proxy before checking the corrective motion.
        local_offset = world_from_tcp[:3, :3].T @ np.r_[delta, 0.0]
        attachment[:3, 3] += local_offset
        refined = replace(held, tcp_from_object=rigid_matrix(attachment))
        self._attach_payload(group, held=refined)
        self._held_context = refined
        xy = (pose_matrix(target)[:3, :3] @ local_offset)[:2]
        xy *= min(1.0, 0.020 / max(float(np.linalg.norm(xy)), 1e-9))
        logger.info(
            "OpenYAM carried apple placement correction", group=group,
            attachment_xy_error_m=delta.tolist(), placement_xy_correction_m=(-xy).tolist(),
        )
        corrected = PoseStamped(
            frame_id=target.frame_id, orientation=target.orientation,
            position=target.position - Vector3(float(xy[0]), float(xy[1]), 0.0),
        )
        failure = self._servo(reached, corrected, group)
        if failure is not None and failure.error_code == "PLANNING_FAILED":
            logger.info("OpenYAM carried apple correction rejected before motion", group=group)
            return target, self._servo(reached, target, group)
        return corrected, failure

    @rpc
    def run_accepted_intent(
        self, intent: AcceptedIntent, context: Any, held: HeldObject | None
    ) -> tuple[WorkflowOutcome, HeldObject | None]:
        self._accepted_intent = intent
        self._held_context = held
        self._manipulation = WorkflowGateway(self._task_runtime, context, self._task_presentation)
        self._task_current = self._manipulation.current
        try:
            if held is None:
                result = self._pick_accepted_source(intent)
                if not result.success:
                    if self._holding_object:
                        self._record_uncertain()
                    return self._task_failure(result)
                if self._held_context is not None:
                    self._held_context = replace(self._held_context, state="held")
                    self._task_presentation.ar_record_held_object(intent.task_id, self._held_context)
                if intent.attempt_id and self._held_context is not None:
                    return WorkflowOutcome.ok("Lift verified. Holding object"), self._held_context
            elif (
                held.object_id != intent.object_id or held.state == "lifting"
                or held.attachment_revision != intent.attachment_revision
            ):
                return WorkflowOutcome.fail("STALE_ATTACHMENT", "Held attachment changed"), held
            else:
                self._holding_object = True
                self._attach_payload(intent.group_id)
            if self._held_context is None:
                return self._task_failure(WorkflowOutcome.fail(
                    "NO_PAYLOAD", "Verified closure context unavailable"
                ))
            place = matrix_pose(
                self._held_context.placement_tcp(intent), self.config.planning_frame
            )
            preplace = self._offset_pose(place, self.config.pregrasp_offset)
            failure = self._move(preplace, intent.group_id)
            if failure is None and self._held_context.label.casefold() == "apple":
                # Gather the observation before the apple can contact its support.
                observation_pose = PoseStamped(
                    frame_id=place.frame_id, orientation=place.orientation,
                    position=place.position + Vector3(0, 0, 0.020),
                )
                failure = self._servo(preplace, observation_pose, intent.group_id,
                                      position_tolerance_m=RELEASE_HEIGHT_TOLERANCE_M)
                if failure is None:
                    place, failure = self._place_observed_apple(
                        place, observation_pose, intent.group_id,
                    )
                elif failure.error_code == "PLANNING_FAILED":
                    failure = self._servo(preplace, place, intent.group_id)
            elif failure is None:
                failure = self._servo(preplace, place, intent.group_id)
            if failure is not None:
                return self._task_failure(failure)
            reached, measured_placement, failure = self._measure_release_pose(
                place, intent.group_id, self._held_context
            )
            if failure is not None:
                return self._task_failure(failure)
            assert reached is not None and measured_placement is not None
            if failure := self._open_gripper(intent.group_id, "at the verified placement"):
                self._record_uncertain()
                return self._task_failure(failure)
            # Only acknowledged measured release clears the held proxy.
            placed = released_box(
                intent.object_id, intent.box_size, self.config.planning_frame,
                measured_placement,
            )
            self._manipulation.command("release_payload", obstacle=placed, scoped_finger_retreat=True)
            self._holding_object = False
            self._held_context = None
            self._scene.retire_released_object(intent.object_id)
            self._scene_presentation.ar_publish_observed_scene()
            self._task_presentation.ar_record_held_object(intent.task_id, None)
            failure = self._retreat_after_release(
                reached, self._offset_pose(place, self.config.pregrasp_offset),
                intent.group_id, placed.name,
            ) or self._return_home(intent.group_id, settle_for_scan=True)
            if failure is not None:
                if failure.error_code == "CANCELLED":
                    return self._task_failure(failure)
                logger.info("OpenYAM post-place reset incomplete", task_id=intent.task_id, reason=failure.message)
                failure.error_code = "RESET_FAILED"
                failure.metadata.update(placement_released=True, reset_reason=failure.message)
                failure.message = "Object placed. Reset incomplete."
                return self._task_failure(failure)
            self._manipulation.command("clear_retreat_obstacle", name=placed.name)
            return WorkflowOutcome.ok(
                "Object placed. Arm reset.", task_id=intent.task_id
            ), None
        except Exception:
            logging.getLogger(__name__).exception("OpenYAM task %s failed", intent.task_id)
            self._record_uncertain()
            failure = WorkflowOutcome.fail("TASK_FAILED", "Grasp or placement failed")
            return self._task_failure(failure)

    def _measure_release_pose(
        self,
        target: PoseStamped,
        group: str,
        held: HeldObject,
    ) -> tuple[PoseStamped | None, np.ndarray | None, WorkflowOutcome | None]:
        """Measure the payload at release and allow one small checked correction."""
        tcp_from_object = np.asarray(held.tcp_from_object)
        planned_placement = pose_matrix(target) @ tcp_from_object
        for allow_correction in (True, False):
            reached = self._fresh_group_pose(group)
            if reached is None:
                return None, None, WorkflowOutcome.fail(
                    "EXECUTION_FAILED", "Fresh placement feedback unavailable"
                )
            distance, angle = pose_error(reached, target)
            measured = pose_matrix(reached) @ tcp_from_object
            residual = measured[:3, 3] - planned_placement[:3, 3]
            lateral = float(np.linalg.norm(residual[:2]))
            height = abs(float(residual[2]))
            if (
                not math.isfinite(distance + angle + lateral + height)
                or distance > self.config.contact_position_tolerance_m
                or angle > self.config.contact_orientation_tolerance_deg
            ):
                break
            nearby_release_error = (
                max(distance, float(np.linalg.norm(residual))) <= RELEASE_CORRECTION_LIMIT_M
                and (lateral > RELEASE_LATERAL_CORRECTION_THRESHOLD_M
                     or height > RELEASE_HEIGHT_TOLERANCE_M)
            )
            # A shortfall above the placement can be corrected at the planned
            # release height. Keep the payload within the existing Cartesian band.
            high_release_pose = (
                residual[2] > RELEASE_HEIGHT_TOLERANCE_M
                and float(np.linalg.norm(residual)) <= self.config.contact_position_tolerance_m
            )
            if allow_correction and (nearby_release_error or high_release_pose):
                xy_offset = -residual[:2]
                if lateral > RELEASE_MAX_XY_COMPENSATION_M:
                    xy_offset *= RELEASE_MAX_XY_COMPENSATION_M / lateral
                corrected_target = PoseStamped(
                    frame_id=target.frame_id,
                    position=target.position + Vector3(float(xy_offset[0]), float(xy_offset[1]), 0.0),
                    orientation=target.orientation,
                )
                logger.info(
                    "OpenYAM release pose correction", group=group, lateral_error_m=lateral,
                    vertical_error_m=float(residual[2]), xy_compensation_m=xy_offset.tolist(),
                )
                if failure := self._servo(reached, corrected_target, group):
                    return None, None, failure
                continue
            if height > RELEASE_HEIGHT_TOLERANCE_M:
                break
            logger.info(
                "OpenYAM measured release pose", group=group,
                target_m=planned_placement[:3, 3].tolist(),
                measured_m=measured[:3, 3].tolist(),
                position_error_m=distance, orientation_error_deg=angle,
                corrected=not allow_correction,
            )
            return reached, measured, None
        return None, None, WorkflowOutcome.fail(
            "EXECUTION_FAILED", "Arm moved outside the placement tolerance"
        )

    def _retreat_after_release(
        self, reached: PoseStamped, target: PoseStamped, group: str, obstacle: str,
    ) -> WorkflowOutcome | None:
        """Hand back to the normal planner only after full-scene measured clearance."""
        for extension in (False, True):
            goal = extend_released_retreat(target) if extension else target
            options = {"retreat_extension": True} if extension else {}
            if failure := self._servo(
                reached, goal, group,
                position_tolerance_m=self.config.transit_position_tolerance_m,
                retreat_obstacle=obstacle, **options,
            ):
                return failure
            try:
                clear = self._manipulation.read("full_scene_clear_at_feedback")
            except (LookupError, RemoteError, RuntimeError, ValueError):
                if not self._task_current():
                    return WorkflowOutcome.fail("CANCELLED", "Task retired during retreat")
                return WorkflowOutcome.fail("RESET_FAILED", "Retreat clearance unavailable")
            logger.info("OpenYAM retreat clearance", clear=clear, extension=extension)
            if clear:
                return None
            if not extension:
                attained = self._fresh_group_pose(group)
                if attained is None:
                    return WorkflowOutcome.fail("RESET_FAILED", "Retreat feedback unavailable")
                reached = attained
        return WorkflowOutcome.fail("RESET_FAILED", "Retreat is not clear in the full scene")
