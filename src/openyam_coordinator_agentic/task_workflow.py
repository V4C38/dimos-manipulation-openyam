"""Task-only pick/place engine and native runtime facade.

The engine has no agent movement skills. Every plan, execution and jaw effect
passes through the fork's task reservation and final dispatch fence.
"""

from __future__ import annotations

from collections import OrderedDict, deque
from collections.abc import Callable, Iterator
from concurrent.futures import Future
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, field, replace
from enum import Enum
from itertools import chain, count, groupby, tee
import logging
import math
from threading import Lock
import time
from typing import Any, Literal, Protocol, cast
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.ar.manipulation.payload import extend_released_retreat
from dimos.core.core import rpc
from dimos.core.rpc_client import RPCClient
from dimos.manipulation.grasp_verification import GripperSettle
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    PlanResult,
    PlanStatus,
)
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger
from openyam_coordinator_agentic.checked_motion import CheckedManipulationSpec, pose_error
from openyam_coordinator_agentic.grasp_quality import (
    GraspQualityFilter,
    RoundShell,
    fit_round_shell,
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
from openyam_coordinator_agentic.placement_query import (
    HorizontalDisplacement,
    PlacementDestination,
)
from openyam_coordinator_agentic.workspace_geometry import WorkspaceBoxConfig

logger = setup_logger()
CLOSURE_STEP_TOLERANCE = 0.015
ATTAINED_PICK_CHECK_TIMEOUT_S = 3.0
PICKUP_RETRY_VIEW_CLEARANCE_M = 0.08
PLACEMENT_LIFT_M = 0.045
PLACEMENT_CLEARANCE_LIFT_M = 0.070
PICKUP_RETRY_REPOSITION_M = 0.05


def _camera_clearance_direction(
    position: np.ndarray, camera: np.ndarray, object_center: np.ndarray,
) -> np.ndarray:
    """Clear the camera-to-object sightline without moving toward the camera."""
    away = np.asarray(position[:2] - camera[:2], dtype=float)
    away_norm = float(np.linalg.norm(away))
    if not math.isfinite(away_norm) or away_norm < 1e-9:
        away = np.array([1.0, 0.0])
    else:
        away /= away_norm
    height_delta = object_center[2] - camera[2]
    if not math.isfinite(height_delta) or abs(height_delta) < 1e-9:
        return away
    fraction = (position[2] - camera[2]) / height_delta
    sightline = camera[:2] + fraction * (object_center[:2] - camera[:2])
    direction = position[:2] - sightline
    if not np.all(np.isfinite(direction)) or np.linalg.norm(direction) < 1e-9:
        return away
    toward = float(direction @ away)
    if toward < 0:
        direction -= toward * away
    length = float(np.linalg.norm(direction))
    if length < 1e-9:
        # A purely camera-facing offset needs a sideways move to clear view.
        return np.array([-away[1], away[0]])
    return direction / length
PreviewGraspKey = tuple[str, int, str, Matrix, Matrix | None, tuple[float, ...]]
RELEASE_HEIGHT_TOLERANCE_M = 0.010
RELEASE_LATERAL_CORRECTION_THRESHOLD_M = 0.010
RELEASE_CORRECTION_LIMIT_M = 0.015
RELEASE_MAX_XY_COMPENSATION_M = 0.010
RELEASE_MAX_DOWNWARD_COMPENSATION_M = 0.008
PLACEMENT_STEP_ATTEMPTS = 3
PLACEMENT_TARGET_CLEARANCE_M = 0.015
PLACEMENT_RELEASE_CLEARANCE_M = 0.010
RESET_OPEN_MIN = 0.95
RESET_SUPPORT_GRID_M = 0.030
RESET_SUPPORT_HEIGHT_M = 0.002


@dataclass(frozen=True)
class GraspSeed:
    pose: PoseStamped
    standoff: float
    raw_score: float
    historical_fallback: bool
    shell_proposal: bool = False


@dataclass(frozen=True)
class VerifiedShellGrasp:
    center: tuple[float, float, float]
    pose: PoseStamped
    standoff: float


@dataclass(frozen=True)
class PickupPreviewGeometry:
    cloud: PointCloud2
    scene: PointCloud2
    shell: RoundShell | None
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
        pickup_cache_id: str | None = None,
    ) -> dict[str, Any]: ...

    def ar_clear_pickup_preview_cache(self, pickup_cache_id: str) -> None: ...

    def ar_check_release_exit(
        self, context: Any, obstacle: Obstacle | str, target: PoseStamped,
        release_pose: PoseStamped, *, home_only: bool = False, prepare: bool = False,
    ) -> PoseStamped: ...

    def ar_prepare_pick_transit(self, context: Any, path: PlacementPath) -> dict[str, Any]: ...

    def ar_check_pick_from_contact(self, group: str, path: PlacementPath) -> None: ...


def matrix_pose(matrix: Any, frame_id: str) -> PoseStamped:
    value = np.asarray(rigid_matrix(matrix))
    return PoseStamped(
        frame_id=frame_id,
        position=Vector3(*value[:3, 3]),
        orientation=Quaternion(*Rotation.from_matrix(value[:3, :3]).as_quat()),
    )


def release_within_checked_support(
    planned: np.ndarray, measured: np.ndarray, size: tuple[float, float, float], margin: float,
) -> bool:
    half_size = np.asarray(size) / 2
    planned_half = np.abs(planned[:2, :3]) @ half_size + margin
    measured_half = np.abs(measured[:2, :3]) @ half_size
    center_error = np.abs(measured[:2, 3] - planned[:2, 3])
    return bool(np.all(center_error + measured_half <= planned_half))


def reset_support_targets(
    carried: np.ndarray, size: tuple[float, float, float], bench: WorkspaceBoxConfig,
    support_z: float, margin: float,
) -> list[np.ndarray]:
    """Order supported footprints by displacement from the carried object's position."""
    basis = Rotation.from_quat(bench.quaternion_xyzw).as_matrix()
    if not np.allclose(basis[:, 2], [0, 0, 1], atol=1e-4):
        return []
    center = np.asarray(bench.center_m)
    position = (basis.T @ (carried[:3, 3] - center))[:2]
    half_size = np.asarray(size) / 2
    half_footprint = np.abs((basis.T @ carried[:3, :3])[:2, :]) @ half_size
    bounds = np.asarray(bench.size_m[:2]) / 2 - half_footprint - margin
    if np.any(bounds < 0):
        return []
    closest = np.clip(position, -bounds, bounds)
    axes = [
        np.unique(np.clip(offset + np.arange(-width, width + 1) * RESET_SUPPORT_GRID_M, -b, b))
        for offset, b in zip(closest, bounds, strict=True)
        for width in [math.ceil(2 * b / RESET_SUPPORT_GRID_M)]
    ]
    points = sorted(
        ((x, y) for x in axes[0] for y in axes[1]),
        key=lambda xy: math.dist(xy, position),
    )
    center_z = support_z + np.abs(carried[2, :3]) @ half_size + RESET_SUPPORT_HEIGHT_M
    targets = []
    for x, y in points:
        target = carried.copy()
        target[:3, 3] = center + basis @ [x, y, 0]
        target[2, 3] = center_z
        targets.append(target)
    return targets




@dataclass(frozen=True)
class CheckedRelease:
    obstacle: Obstacle
    retreat: PoseStamped


@dataclass(frozen=True)
class ResetGoal:
    held: HeldObject | None
    support: WorkspaceBoxConfig
    source: Matrix | None

class OperationStage(str, Enum):
    OBSERVE = "observe"
    PICKUP = "pickup"
    CARRY = "carry"
    RELEASE = "release"
    WITHDRAW = "withdraw"
    RETURN = "return"
    VERIFY = "verify"
    RECOVER = "recover"


@dataclass
class OpenYamOperation:
    task_id: str
    generation: int
    goal: AcceptedIntent | ResetGoal
    stage: OperationStage
    verified_effects: set[str] = field(default_factory=set)
    resting_observation: dict[str, Any] | None = None

    def report(self, outcome: WorkflowOutcome) -> None:
        outcome.metadata.update(
            motion_generation=self.generation,
            final_stage=self.stage.value,
            verified_effects=sorted(self.verified_effects),
            object_release_verified="release" in self.verified_effects,
            placement_verified="placement" in self.verified_effects,
            arm_recovery_verified="arm_recovery" in self.verified_effects,
            resting_observation=self.resting_observation,
        )



def replayable_proposal_batches(
    source: Iterator[ProposalBatch],
) -> Callable[[], Iterator[ProposalBatch]]:
    """Replay the same pickup options while preparing later batches only on demand."""
    batches: list[ProposalBatch] = []

    def replay() -> Iterator[ProposalBatch]:
        for index in count():
            if index == len(batches):
                batch = next(source, None)
                if batch is None:
                    return
                batches.append(batch)
            candidates, quality, options = batches[index]
            retained, current = tee(options)
            batches[index] = candidates, quality, retained
            yield candidates, quality, current

    return replay


class ReleaseAdmissionChanged(RuntimeError):
    """Native admission rejected the opening before any gripper effect."""


@dataclass(frozen=True)
class PreparedPickupTransit:
    plan_id: str
    path: PlacementPath
    planner: PlacementPreviewSpec
    reused: bool
    joined: bool


class WorkflowGateway(TaskManipulationGateway):
    def __init__(
        self, runtime: Any, context: Any, presentation: TaskPresentationSpec | None,
        *, before_pick_effect: Callable[[], WorkflowOutcome | None] | None = None,
    ) -> None:
        super().__init__(runtime, context)
        self.presentation = presentation
        self._before_pick_effect = before_pick_effect
        self._plan: dict[str, Any] | None = None
        self._joint_plan_request: dict[str, Any] | None = None
        self._prechecked_transit: PreparedPickupTransit | None = None
        self._transit_start_changed = False
        self.pickup_transit_prechecked = False
        self.pickup_contact_pose: PoseStamped | None = None
        self.effect_uncertain = False
        self._completed_operation_id: str | None = None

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
        self._joint_plan_request = None
        try:
            self._plan = self.command(action, **body)
        except Exception as exc:
            self._plan = None
            return PlanResult(PlanStatus.FAILED, str(exc))
        if action == "plan_to_joints":
            self._joint_plan_request = body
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
        joint_request = self._joint_plan_request
        self._joint_plan_request = None
        result = self._execute_once(blocking=blocking)
        if joint_request is None or not self._transit_start_changed or not self.current():
            return result
        plan = self._plan_result("plan_to_joints", joint_request)
        self._joint_plan_request = None
        if not plan.succeeded:
            return ExecutionResult(ExecutionStatus.ABORTED, plan.message)
        return self._execute_once(blocking=blocking)

    def _execute_once(self, *, blocking: bool) -> ExecutionResult:
        self._completed_operation_id = None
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
                code=dispatch.get("code"),
            )
            if dispatch["status"] not in {"accepted", "executing", "completed"}:
                self._transit_start_changed = dispatch.get("code") == "pregrasp_start_changed"
                return ExecutionResult(ExecutionStatus.ABORTED, dispatch.get("message") or "Dispatch rejected")
            operation_id = dispatch.get("operation_id")
            if not isinstance(operation_id, str) or not operation_id:
                self.effect_uncertain = True
                return ExecutionResult(ExecutionStatus.UNCERTAIN, "Native operation identity unavailable")
            if self.presentation is not None:
                try:
                    self.presentation.ar_present_retained_plan(self.context.task_id, operation_id, plan)
                except Exception:
                    logger.warning("Could not queue admitted arm operation %s", operation_id, exc_info=True)
            if not blocking:
                return ExecutionResult(ExecutionStatus.ACCEPTED)
            while self.current():
                status = self.read("operation_status")
                if status["execution"] == "completed" and status.get("operation_id") == operation_id:
                    if not self.current():
                        break
                    self.effect_uncertain = False
                    self._completed_operation_id = operation_id
                    if self.presentation is not None:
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
        for attempt in range(2):
            plan = self._plan_result(action, body)
            if not plan.succeeded:
                return WorkflowOutcome.fail("PLANNING_FAILED", plan.message)
            execution = self.execute()
            if execution.succeeded:
                return WorkflowOutcome.ok("Checked Cartesian leg completed")
            if (
                attempt or retreat_obstacle is None or retreat_extension
                or not self._transit_start_changed or not self.current()
            ):
                return WorkflowOutcome.fail("EXECUTION_FAILED", execution.message)
        raise AssertionError("Withdrawal retry budget exhausted")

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
        self.clear_planned_path()
        self._prechecked_transit = None
        if not self.current():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before planning")
        self._plan = dict(planner.ar_prepare_pick_transit(self.context, path))
        reused = self._plan.pop("_pickup_path_reused", False) is True
        joined = self._plan.pop("_pickup_contact_joined", False) is True
        self._prechecked_transit = PreparedPickupTransit(
            self._plan["plan_id"], path, planner, reused, joined,
        )
        return WorkflowOutcome.ok("Grasp transit retained", plan_id=self._plan["plan_id"])

    def execute_grasp_transit(self, plan_id: str, group: str) -> WorkflowOutcome:
        self.pickup_transit_prechecked = False
        self.pickup_contact_pose = None
        if self._plan is None or self._plan["plan_id"] != plan_id or group != self.context.group_id:
            return WorkflowOutcome.fail("STALE_PLAN", "Grasp transit was replaced")
        prepared = self._prechecked_transit
        self._prechecked_transit = None
        result = self.execute()
        if prepared is not None and prepared.plan_id == plan_id:
            path = prepared.path
            if self._transit_start_changed and prepared.joined and self.current():
                try:
                    retry = self.prepare_pick_transit(prepared.planner, path)
                except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                    return WorkflowOutcome.fail("PLANNING_FAILED", str(error))
                if not retry.success:
                    return retry
                prepared = self._prechecked_transit
                self._prechecked_transit = None
                if self._before_pick_effect is not None and (failure := self._before_pick_effect()):
                    self.clear_planned_path()
                    return failure
                result = self.execute()
            if self._transit_start_changed and self.current():
                assert path.pregrasp is not None and path.grasp is not None
                fallback = self.check_grasp_path(path.pregrasp, path.grasp, group)
                if not fallback.success:
                    return fallback
                if self._before_pick_effect is not None and (failure := self._before_pick_effect()):
                    self.clear_planned_path()
                    return failure
                prepared = None
                result = self.execute()
            if result.succeeded and prepared is not None:
                self.pickup_transit_prechecked = prepared.reused
                if prepared.reused and prepared.joined:
                    self.pickup_contact_pose = path.grasp
                    logger.info("OpenYAM joined pickup trajectory completed", plan_id=prepared.plan_id)
        if not result.succeeded:
            return WorkflowOutcome.fail("EXECUTION_FAILED", result.message)
        return WorkflowOutcome.ok("Grasp transit completed")

    def set_gripper_position(self, value: float, group: str) -> CommandResult:
        if group != self.context.group_id:
            return CommandResult(CommandStatus.REJECTED, "task group cannot be substituted")
        result = self.command("set_gripper_position", value=value)
        if result.get("code") in {"release_scene_changed", "release_start_changed"}:
            raise ReleaseAdmissionChanged(result["message"])
        return CommandResult(
            CommandStatus.SUCCEEDED if result["status"] == "completed" else CommandStatus.REJECTED
        )

    def get_state(self) -> Any:
        return self.read("get_state")

    def measured_group_samples(self, group: str, after_ts: float) -> Any:
        return self.read("measured_group_samples", planning_group=group, after_ts=after_ts)

    def completed_endpoint_samples(self, group: str) -> list[JointState]:
        if group != self.context.group_id or self._completed_operation_id is None:
            return []
        return self.read("completed_endpoint_samples", operation_id=self._completed_operation_id)

    def list_planning_groups(self) -> Any:
        return self.read("list_planning_groups")

    def show_grasp_proposals(self, candidates: Any) -> None:
        self.read("show_grasp_proposals", candidates=candidates)

    def report_tracking_failure(self, reason: str) -> None:
        self.read("report_tracking_failure", reason=reason)

    def clear_planned_path(self) -> None:
        self._plan = None
        self._joint_plan_request = None


_WORKFLOW_VALUES: ContextVar[tuple[TaskBoundPickAndPlaceModule, dict[str, Any]] | None] = (
    ContextVar("openyam_workflow_values", default=None)
)


class _WorkflowField:
    """Keep synchronous workflow scratch per invocation while sharing the existing helpers."""

    def __set_name__(self, _owner: type, name: str) -> None:
        self.name = name

    def __get__(self, module: TaskBoundPickAndPlaceModule | None, _owner: type) -> Any:
        if module is None:
            return self
        current = _WORKFLOW_VALUES.get()
        values = current[1] if current is not None and current[0] is module else module.__dict__
        try:
            return values[self.name]
        except KeyError:
            raise AttributeError(self.name) from None

    def __set__(self, module: TaskBoundPickAndPlaceModule, value: Any) -> None:
        current = _WORKFLOW_VALUES.get()
        values = current[1] if current is not None and current[0] is module else module.__dict__
        values[self.name] = value


class TaskBoundPickAndPlaceModule(OpenYamPickAndPlaceModule):
    """Private task engine; inherited generic agent tools are explicitly hidden."""

    _rejected_contacts_per_observation = 1
    _task_runtime: TaskRuntimeSpec
    _task_presentation: TaskPresentationSpec
    _scene_presentation: ObservedScenePresentationSpec
    _placement_preview: PlacementPreviewSpec

    _grasp_quality = cast(GraspQualityFilter, _WorkflowField())
    _manipulation = cast(CheckedManipulationSpec, _WorkflowField())
    _task_current = cast(Callable[[], bool], _WorkflowField())
    _operation = cast(OpenYamOperation, _WorkflowField())
    _accepted_intent = cast(AcceptedIntent | None, _WorkflowField())
    _held_context = cast(HeldObject | None, _WorkflowField())
    _holding_object = cast(bool, _WorkflowField())
    _objects = cast(dict[str, dict[str, Any]], _WorkflowField())
    _last_grasp_leg = cast(tuple[PoseStamped, PoseStamped, str] | None, _WorkflowField())
    _last_grasp_quality = cast(dict[str, Any], _WorkflowField())
    _last_object_center = cast(np.ndarray | None, _WorkflowField())
    _failed_grasps = cast(list[np.ndarray], _WorkflowField())
    _minimum_observation_ts = cast(float, _WorkflowField())
    _checked_pickup_lift_m = cast(float | None, _WorkflowField())
    _pickup_catalog_revision = cast(int | None, _WorkflowField())
    _grasp_candidates = cast(GraspCandidateArray, _WorkflowField())
    _selected_grasp = cast(PoseStamped | None, _WorkflowField())
    _selected_object_id = cast(str | None, _WorkflowField())

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # Execute confirms the configured aperture before its checked transit.
        # Preview owns no jaw command and must allow any current aperture.
        self._execution_grasp_quality = self._grasp_quality
        self._grasp_quality = GraspQualityFilter(
            self.config.gripper.model_dump(), self.config.grasp_frame_to_tcp, self.config.quality,
            self._execution_grasp_quality.geometry.with_unverified_opening(),
        )
        self._preview_grasps: OrderedDict[PreviewGraspKey, GraspSeed] = OrderedDict()
        self._preview_grasps_lock = Lock()
        self._verified_shell_grasps: dict[str, deque[VerifiedShellGrasp]] = {}
        self._preview_geometry: OrderedDict[tuple[str, int], Future[PickupPreviewGeometry]] = (
            OrderedDict()
        )

    @contextmanager
    def _workflow_scope(self) -> Iterator[None]:
        values: dict[str, Any] = {
            "_failed_grasps": [],
            "_grasp_candidates": GraspCandidateArray(),
            "_holding_object": False,
            "_last_grasp_leg": None,
            "_last_grasp_quality": {},
            "_last_object_center": None,
            "_minimum_observation_ts": 0.0,
            "_objects": {},
            "_selected_grasp": None,
            "_selected_object_id": None,
        }
        values["_grasp_quality"] = getattr(
            self, "_execution_grasp_quality", self.__dict__.get("_grasp_quality"),
        )
        token = _WORKFLOW_VALUES.set((self, values))
        try:
            yield
        finally:
            _WORKFLOW_VALUES.reset(token)
            if values["_last_grasp_quality"]:
                # The diagnostic RPC reads the latest completed quality report.
                self.__dict__["_last_grasp_quality"] = values["_last_grasp_quality"]

    @rpc
    def prepare_pickup_preview_geometry(self, object_id: str, observation_revision: int) -> None:
        self._pickup_preview_geometry(object_id, observation_revision)

    def _pickup_preview_geometry(
        self, object_id: str, observation_revision: int,
    ) -> PickupPreviewGeometry:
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
                shell = fit_round_shell(cloud, self.config.support_plane_z_m)
                center = shell[0] if shell is not None else None
                future.set_result(PickupPreviewGeometry(cloud, scene, shell, center))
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

    def _remember_preview_grasp(self, key: PreviewGraspKey, grasp: GraspSeed) -> None:
        with self._preview_grasps_lock:
            self._preview_grasps[key] = grasp
            self._preview_grasps.move_to_end(key)
            if len(self._preview_grasps) > 32:
                self._preview_grasps.popitem(last=False)

    def _preferred_grasp_batch(
        self, object_id: str, planning_group: str | None, cloud: PointCloud2, scene: PointCloud2,
        failed_grasps: list[np.ndarray], *, round_shell: RoundShell | None = None,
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
        if preview is not None and (
            not preview.shell_proposal or (
                round_shell is not None and self._grasp_quality.fitted_shell_contact(
                    pose_matrix(preview.pose), round_shell, preview.standoff,
                ) is not None
            )
        ):
            if preferred := self._check_grasp_seed(preview, "preview", cloud, scene, failed_grasps):
                return preferred
        if round_shell is None or failed_grasps or self._minimum_observation_ts:
            return None
        for seed in self._verified_shell_seeds(intent.group_id, round_shell, cloud):
            if preferred := self._check_grasp_seed(seed, "verified_shell", cloud, scene, failed_grasps):
                return preferred
        return None

    def _remember_verified_shell_grasp(
        self, group: str, shell: RoundShell, target: PoseStamped, standoff: float,
    ) -> None:
        center = shell[0]
        history = self._verified_shell_grasps.setdefault(group, deque(maxlen=4))
        history.append(VerifiedShellGrasp(
            (float(center[0]), float(center[1]), float(center[2])), target, standoff,
        ))

    def _verified_shell_seeds(
        self, group: str, shell: RoundShell, cloud: PointCloud2,
    ) -> Iterator[GraspSeed]:
        history = self._verified_shell_grasps.get(group, ())
        center = shell[0]
        for previous in sorted(reversed(history), key=lambda sample: math.dist(sample.center, center)):
            position = previous.pose.position.to_numpy() + center - previous.center
            pose = PoseStamped(
                ts=cloud.ts, frame_id=cloud.frame_id, position=position.tolist(),
                orientation=previous.pose.orientation,
            )
            if self._grasp_quality.fitted_shell_contact(pose_matrix(pose), shell, previous.standoff):
                yield GraspSeed(
                    pose, previous.standoff, self._grasp_quality.fitted_shell_score(shell),
                    historical_fallback=True, shell_proposal=True,
                )

    def _check_grasp_seed(
        self, seed: GraspSeed, variant: str, cloud: PointCloud2, scene: PointCloud2,
        failed_grasps: list[np.ndarray],
    ) -> ProposalBatch | None:
        pose = PoseStamped(
            ts=cloud.ts, frame_id=cloud.frame_id, position=seed.pose.position,
            orientation=seed.pose.orientation,
        )
        candidate = GraspCandidate(Pose(pose.position, pose.orientation), score=seed.raw_score)
        registered = GraspCandidateArray(Header(cloud.ts, cloud.frame_id), [candidate])
        candidates, quality = self._grasp_quality.filter(
            registered, cloud, scene, support_z=self.config.support_plane_z_m,
            approach_distance=seed.standoff, failed_grasps=failed_grasps,
            historical_fallback=seed.historical_fallback,
        )
        intent = self._accepted_intent
        logger.info(
            "OpenYAM grasp seed live geometry",
            variant=variant, accepted=bool(candidates.candidates), object_id=intent.object_id,
            observation_revision=intent.observation_revision, rejected=quality["rejected"],
        )
        if not candidates.candidates:
            return None
        quality["retained"][0]["historical_fallback"] = seed.historical_fallback
        if seed.shell_proposal:
            quality["retained"][0]["proposal_source"] = "round_shell"
        return candidates, quality, iter([(0, candidates.candidates[0], pose, seed.standoff, variant)])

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
        return self._check_pickup_lift_candidates(
            intent, pregrasp, grasp, group, self.config.lift_distance_m,
        )

    def _placement_lift_distances(self, maximum: float) -> tuple[float, ...]:
        preferred = min(PLACEMENT_LIFT_M, maximum)
        clearance = min(PLACEMENT_CLEARANCE_LIFT_M, maximum)
        return (preferred, clearance) if clearance > preferred else (preferred,)

    def _check_pickup_lift_candidates(
        self, intent: AcceptedIntent, pregrasp: PoseStamped | None, grasp: PoseStamped,
        group: str, maximum: float,
    ) -> WorkflowOutcome | None:
        lifts = (maximum,) if intent.attempt_id else self._placement_lift_distances(maximum)
        if pregrasp is None and self._pickup_lift_distance_m() == lifts[-1]:
            lifts = (lifts[-1],)
        result = self._check_pickup_route(intent, pregrasp, grasp, group, lifts[0])
        if (
            len(lifts) == 2 and result is not None and not result.success
            and result.metadata.get("completed_pick_legs", -1) >= 2
            and self._task_current() and not getattr(self._manipulation, "effect_uncertain", False)
        ):
            return self._check_pickup_route(intent, pregrasp, grasp, group, lifts[1])
        return result

    def _pickup_path(
        self, object_id: str, box_size: tuple[float, float, float], source: Any,
        destination: Any, pregrasp: PoseStamped | None, grasp: PoseStamped, *,
        lift_distance_m: float | None = None,
        observation_revision: int | None = None,
    ) -> PlacementPath:
        tcp_from_object = np.linalg.inv(pose_matrix(grasp)) @ np.asarray(source)
        place = None if destination is None else matrix_pose(
            np.asarray(destination) @ np.linalg.inv(tcp_from_object), grasp.frame_id,
        )
        lift_distance = self.config.lift_distance_m if lift_distance_m is None else lift_distance_m
        lift = PoseStamped(
            frame_id=grasp.frame_id,
            position=grasp.position + Vector3(0, 0, lift_distance),
            orientation=grasp.orientation,
        )
        return PlacementPath(
            pregrasp, grasp, lift,
            self._offset_pose(place, self.config.pregrasp_offset) if place is not None else None,
            place, object_id, box_size, tcp_from_object, starts_at_contact=pregrasp is None,
            observation_revision=observation_revision,
        )

    def _pickup_lift_distance_m(self) -> float:
        selected = getattr(self, "_checked_pickup_lift_m", None)
        return self.config.lift_distance_m if selected is None else selected

    def _check_pickup_route(
        self, intent: AcceptedIntent, pregrasp: PoseStamped | None, grasp: PoseStamped,
        group: str, lift_distance: float,
    ) -> WorkflowOutcome | None:
        at_contact = pregrasp is None
        phase = "attained" if at_contact else "Execute"
        destination = None if intent.attempt_id else intent.native_destination
        path = self._pickup_path(
            intent.object_id, intent.box_size, intent.frozen_box_pose,
            destination, pregrasp, grasp, lift_distance_m=lift_distance,
            observation_revision=intent.observation_revision,
        )
        started = time.monotonic()
        try:
            if at_contact:
                self._placement_preview.ar_check_pick_from_contact(group, path)
                checked = None
            else:
                checked = self._manipulation.prepare_pick_transit(self._placement_preview, path)
        except TimeoutError:
            if not at_contact:
                raise
            failure = WorkflowOutcome.fail("PLANNING_FAILED", "Loaded path check timed out")
            failure.metadata["completed_pick_legs"] = 2
            return failure
        except (PreviewCandidatesExhausted, RemoteError) as error:
            if isinstance(error, RemoteError) and error.remote_type != (
                f"{PreviewCandidatesExhausted.__module__}.{PreviewCandidatesExhausted.__name__}"
            ):
                raise
            reason, completed_legs = error.args
            logger.info(
                f"OpenYAM {phase} loaded path rejected",
                task_id=intent.task_id, elapsed_s=time.monotonic() - started,
                completed_legs=completed_legs, reason=reason, lift_distance_m=lift_distance,
            )
            failure = WorkflowOutcome.fail("PLANNING_FAILED", reason)
            failure.metadata["completed_pick_legs"] = completed_legs
            return failure
        if checked is None or checked.success:
            self._checked_pickup_lift_m = lift_distance
            logger.info(
                f"OpenYAM {phase} loaded path checked",
                task_id=intent.task_id, elapsed_s=time.monotonic() - started,
                includes_placement=destination is not None, lift_distance_m=lift_distance,
            )
        return checked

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
        return self._check_pickup_lift_candidates(
            intent, None, grasp, group, self.config.lift_distance_m,
        )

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
        contacts = []
        for index in indices:
            original = raw.candidates[index]
            tcp = pose_matrix(original)
            origin, axis = tcp[:3, 3], tcp[:3, 2]
            lateral = None
            if center is not None:
                delta = center - origin
                lateral = delta - (delta @ axis) * axis
                lateral *= min(1., .012 / max(1e-6, float(np.linalg.norm(lateral))))
            contacts.append((original, origin, axis, lateral))
        recovered = []
        for retreat, fraction in offsets:
            variants = []
            for original, origin, axis, lateral in contacts:
                point = origin + retreat * axis
                if lateral is not None:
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
    def preview_displacement(
        self, object_id: str, observation_revision: int, group: str, source: Any,
        displacement: HorizontalDisplacement, box_size: tuple[float, float, float],
        label: str = "",
    ) -> dict[str, Any]:
        """Resolve a distance request with live scene checks and the staged planner."""
        source_pose = rigid_matrix(source)
        checked: set[Matrix] = set()
        failure: PreviewCandidatesExhausted | None = None
        pickup_cache_id = uuid4().hex

        def pickup_batches() -> Iterator[ProposalBatch]:
            geometry = self._pickup_preview_geometry(object_id, observation_revision)
            yield from self._proposal_batches(
                geometry.cloud, geometry.scene, may_repropose=lambda: True,
                closing_center=geometry.center, round_shell=geometry.shell,
            )

        proposals = replayable_proposal_batches(pickup_batches())

        def search(destinations: list[PlacementDestination]) -> dict[str, Any] | None:
            nonlocal failure
            for _, peers in groupby(destinations, key=lambda candidate: candidate.geometry_rank):
                best: dict[str, Any] | None = None
                best_rank = (math.inf, math.inf)
                for candidate in peers:
                    if candidate.pose in checked:
                        continue
                    checked.add(candidate.pose)
                    try:
                        plan = self._preview_staged_placement(
                            object_id, observation_revision, group, source_pose,
                            candidate.pose, box_size, label=label, proposals=proposals,
                            pickup_cache_id=pickup_cache_id,
                        )
                    except PreviewCandidatesExhausted as error:
                        if failure is None or error.args[1] > failure.args[1]:
                            failure = error
                        if error.pickup_blocked:
                            # All bearings share the same approach and grasp plans.
                            return None
                        continue
                    rank = (-plan.get("withdrawal_joint_margin_rad", 0.0), plan["duration"])
                    if rank < best_rank:
                        best_rank = rank
                        best = {**plan, "destination": candidate.pose}
                if best is not None:
                    return best
            return None

        try:
            destinations, blockage = self._scene.displacement_destinations(
                source_pose, box_size, displacement, PLACEMENT_TARGET_CLEARANCE_M,
            )
            if plan := search(destinations):
                return {"status": "previewed", **plan}
            reason = blockage or (
                str(failure) if failure is not None else "No checked displacement route found"
            )
            if failure is not None and failure.pickup_blocked:
                return {"status": "rejected", "reason": reason, "closest_feasible": None}
            alternatives, _ = self._scene.displacement_destinations(
                source_pose, box_size, displacement, PLACEMENT_TARGET_CLEARANCE_M, review=True,
            )
            closest = search(alternatives)
            if blockage and failure is not None and failure.pickup_blocked:
                reason = f"{blockage}. Pickup also blocked: {failure}"
            return {"status": "rejected", "reason": reason, "closest_feasible": closest}
        finally:
            if checked:
                try:
                    self._placement_preview.ar_clear_pickup_preview_cache(pickup_cache_id)
                except (LookupError, RemoteError, RuntimeError, TimeoutError, ValueError):
                    logger.warning("Could not clear the advisory pickup cache", exc_info=True)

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
        if destination is not None and (reason := self._scene.placement_area_error(
            rigid_matrix(destination), box_size, label, PLACEMENT_TARGET_CLEARANCE_M,
            require_empty=True,
        )):
            raise ValueError(reason)
        return self._preview_staged_placement(
            object_id, observation_revision, group, source, destination, box_size, held, label,
        )

    def _preview_staged_placement(
        self, object_id: str, observation_revision: int, group: str, source: Any,
        destination: Any, box_size: tuple[float, float, float], held: HeldObject | None = None,
        label: str = "", *, proposals: Callable[[], Iterator[ProposalBatch]] | None = None,
        pickup_cache_id: str | None = None,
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
        geometry = self._pickup_preview_geometry(object_id, observation_revision)
        cloud, scene, round_shell, center = (
            geometry.cloud, geometry.scene, geometry.shell, geometry.center,
        )
        source = np.asarray(rigid_matrix(source))
        destination_key = None if destination is None else rigid_matrix(destination)
        destination = None if destination_key is None else np.asarray(destination_key)
        cache_key = (
            object_id, observation_revision, group, rigid_matrix(source), destination_key, tuple(box_size),
        )
        exhausted = ""
        deepest_failure = -1
        batches = proposals() if proposals is not None else self._proposal_batches(
            cloud, scene, may_repropose=lambda: bool(exhausted), closing_center=center,
            round_shell=round_shell,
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
            lifts = (
                (self.config.lift_distance_m,)
                if destination is None else self._placement_lift_distances(self.config.lift_distance_m)
            )
            fast_options = (
                (rank, grasp, distance, self._pickup_path(
                    object_id, box_size, source, destination, self._offset_pose(grasp, distance), grasp,
                    lift_distance_m=lift_distance, observation_revision=observation_revision,
                ), True)
                for rank, _, grasp, distance, _ in options
                for lift_distance in lifts
            )
            full_options = ((*option, False) for option in deferred)
            blocked_pickup: PoseStamped | None = None
            for rank, grasp, distance, path, fast in chain(fast_options, full_options):
                if grasp is blocked_pickup:
                    continue
                try:
                    result = dict(self._placement_preview.ar_preview_placement(
                        group, [path], fast_pregrasp=fast,
                        **({"pickup_cache_id": pickup_cache_id} if pickup_cache_id is not None else {}),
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
                    if completed_legs < 2:
                        blocked_pickup = grasp
                    if not exhausted or completed_legs > deepest_failure:
                        deepest_failure = completed_legs
                        exhausted = reason
                    continue
                if not self._scene.confirm_pickup_source(object_id, observation_revision):
                    raise ValueError("Object observation changed during preview")
                if result.pop("_candidate_index", None) == 0:
                    metrics = quality["retained"][rank]
                    self._remember_preview_grasp(cache_key, GraspSeed(
                        grasp, distance, metrics["raw_score"], metrics.get("historical_fallback", False),
                        shell_proposal=metrics.get("proposal_source") == "round_shell",
                    ))
                    logger.info(
                        "OpenYAM Preview grasp selected",
                        object_id=object_id, observation_revision=observation_revision,
                        grasp=self._pose_record(grasp), standoff_m=distance,
                        proposal_source=metrics.get("proposal_source", "graspgenx"),
                    )
                return result
            exhausted = exhausted or "No grasp candidate was reachable"
        raise PreviewCandidatesExhausted(exhausted or "No grasp candidate was reachable", deepest_failure)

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
            if closing:
                contact = self._grasp_quality.contact_opening_fraction(
                    self._last_grasp_quality.get("attained_contact", {}),
                )
                if contact is not None:
                    return self._settle_measured_closure(
                        planning_group, arrival_tolerance, baseline, contact,
                    )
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

    def _settle_measured_closure(
        self, group: str, arrival_tolerance: float | None,
        baseline: tuple[float, float | None] | None, contact_fraction: float,
    ) -> GripperSettle:
        """Approach the measured contact band, then apply the normal closing clamp."""
        config = self.config.grasp_verification
        closed = config.closed_position
        travel = config.open_position - closed
        contact = closed + max(0.0, contact_fraction - 0.10) * travel
        tolerance = CLOSURE_STEP_TOLERANCE * travel
        elapsed = 0.0
        contact_obstructed = False
        for target in (contact, closed) if contact > closed else (closed,):
            if not self._task_current():
                raise RuntimeError("Task retired during measured closure")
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
                    continue_on_arrival=target != closed,
                )
            elapsed += result.elapsed
            if target == closed:
                return replace(result, elapsed=elapsed)
            reading = result.position
            if reading is None or not result.settled:
                return replace(result, settled=False, elapsed=elapsed)
            # Predicted object size and actual pad contact can differ. If the
            # jaws have travelled into the held band, finish the clamp and let
            # the measured close and lift checks determine whether it holds.
            if reading >= config.held_high:
                logger.info("OpenYAM measured closure did not leave open band", target=target, readback=reading)
                return replace(result, settled=False, elapsed=elapsed)
            logger.info("OpenYAM measured closure stage reached", target=target, readback=reading)
            contact_obstructed = reading > contact + tolerance
            baseline = self._hold_feedback(group)
            if baseline is not None and baseline[1] is not None and abs(baseline[1] - reading) > tolerance:
                return GripperSettle(False, baseline[1], result.moved, elapsed)
        raise AssertionError("Measured closure must include the final clamp")

    def _settle_acquired_gripper(
        self, position: float, group: str, arrival_tolerance: float | None,
        baseline: tuple[float, float | None] | None,
        *, settled_reference: float | None = None, continue_on_arrival: bool = False,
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
        start = time.monotonic()
        deadline = start + config.timeout
        reference = position if settled_reference is None else settled_reference
        tolerance = config.settle_tolerance if arrival_tolerance is None else arrival_tolerance
        last: float | None = None
        stable_samples = 0
        moved = False
        while True:
            feedback = self._hold_feedback(group)
            if feedback is not None:
                timestamp, reading = feedback
                if (
                    timestamp > latest
                    and -0.1 <= time.time() - timestamp <= self.config.max_joint_state_age_s
                ):
                    latest = timestamp
                    if reading is not None and math.isfinite(reading):
                        if initial is None or (
                            last is None and abs(reading - initial) <= config.settle_tolerance
                        ):
                            initial = reading
                        moved |= abs(reading - initial) > config.settle_tolerance
                        if last is not None and abs(reading - last) <= config.settle_tolerance:
                            stable_samples += 1
                        else:
                            stable_samples = 1
                        last = reading
                        arrived = abs(reading - reference) <= tolerance
                        # Advance through a reached intermediate aperture while
                        # closing. Obstruction and the final clamp still need
                        # distinct settled measurements.
                        continuing = (
                            continue_on_arrival and arrived
                            and moved and reading < initial
                        )
                        if continuing or (
                            stable_samples >= config.settle_samples and (moved or arrived)
                        ):
                            return GripperSettle(True, reading, moved, time.monotonic() - start)
            now = time.monotonic()
            if now >= deadline:
                return GripperSettle(False, last, moved, now - start)
            time.sleep(min(config.poll_interval, deadline - now))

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

    def _attach_payload(
        self, group: str, *, held: HeldObject | None = None,
        expected_scene: bytes | None = None,
    ) -> None:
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
        expected = {} if expected_scene is None else {"expected_scene": expected_scene}
        reply = self._manipulation.command("set_payload", payload=payload, **expected)
        if reply.get("code") == "payload_context_changed":
            raise ReleaseAdmissionChanged(reply["message"])
        if reply.get("status") != "completed":
            raise RuntimeError("Native runtime could not update the payload model")

    def _hold_feedback(self, group: str) -> tuple[float, float | None] | None:
        if group != self._manipulation.context.group_id:
            return None
        return self._manipulation.read("gripper_measurement")

    def _lift_jaw_history(self, group: str, after_ts: float) -> list[tuple[float, float | None]]:
        if group != self._manipulation.context.group_id:
            return []
        return self._manipulation.read("gripper_measurements_since", after_ts=after_ts)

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
        obstacle = released_box(
            held.object_id, held.box_size, self.config.planning_frame,
            pose_matrix(reached) @ np.asarray(held.tcp_from_object),
        )
        checked = self._check_supported_release(obstacle, reached, pregrasp)
        if isinstance(checked, WorkflowOutcome):
            return checked
        if failure := self._release_supported(group, checked):
            return failure
        self._holding_object = False
        self._held_context = None
        self._task_presentation.ar_record_held_object(self._accepted_intent.task_id, None)
        failure = self._retreat_after_release(
            reached, checked.retreat, group, obstacle.name,
        ) or self._clear_view_for_pickup_retry(from_lift=True)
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
        self._checked_pickup_lift_m: float | None = None
        self._pickup_catalog_revision: int | None = None
        retry_from_clearance = False
        pregrasp_repositioned = False
        planning_recoveries = 0
        perception_recoveries = 0
        attempt = 0
        while attempt < self.config.max_pick_attempts:
            result = self._pick_once(intent.object_id, intent.group_id)
            planning_failure = (
                not self._holding_object and self._held_context is None
                and result.error_code in {
                    "PLANNING_FAILED", "CONTACT_NOT_SUPPORTED", "INSUFFICIENT_GRASP_QUALITY",
                }
            )
            perception_failure = (
                not self._holding_object and self._held_context is None
                and result.error_code in {"PERCEPTION_FAILED", "STALE_OBSERVATION"}
                and self._last_grasp_leg is None
                and not self._manipulation.effect_uncertain and self._task_current()
            )
            if not (planning_failure or perception_failure):
                attempt += 1
                planning_recoveries = 0
                perception_recoveries = 0
                pregrasp_repositioned = False
            result.metadata["grasp_attempts"] = attempt
            if result.success or self._manipulation.effect_uncertain or not self._task_current():
                return result
            can_retry = attempt < self.config.max_pick_attempts
            retry_catalog_revision = None
            from_clearance = retry_from_clearance
            retry_from_clearance = False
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
                retry_from_clearance = failure is None
            elif (result.error_code == "HOLD_VERIFICATION_FAILED"
                  and self._last_grasp_leg is not None and self._held_context is not None):
                failure = self._recover_unverified_lift(intent.group_id)
                if failure is None:
                    result.metadata["released_at_source_support"] = True
                    if not can_retry or self._pickup_catalog_revision is None:
                        return result
                    self._minimum_observation_ts = time.time()
                    self._last_grasp_leg = None
                    retry_catalog_revision = self._pickup_catalog_revision
                    retry_from_clearance = True
            elif empty:
                if not can_retry:
                    return result
                failure = self._clear_view_for_pickup_retry()
                retry_from_clearance = failure is None
            elif (result.error_code == "GRASP_VERIFICATION_FAILED"
                  and not confirmed_empty_close(result) and self._last_grasp_leg is not None):
                failure = self._release_failed_close_at_contact(intent.group_id)
                if failure is None:
                    result.metadata["released_at_source_support"] = True
                    if not can_retry:
                        return result
                    failure = self._clear_view_for_pickup_retry()
                    retry_from_clearance = failure is None
            elif perception_failure and perception_recoveries < 2:
                perception_recoveries += 1
                self._minimum_observation_ts = time.time()
                logger.info(
                    "OpenYAM retrying pickup perception", task_id=intent.task_id,
                    grasp_attempt=attempt + 1, perception_retry=perception_recoveries,
                    reason=result.message,
                )
                failure = None
                retry_from_clearance = from_clearance
            elif (planning_failure and planning_recoveries < 2
                  and result.message != "Arm starts in collision"):
                planning_recoveries += 1
                reached_contact = self._last_grasp_leg is not None
                logger.info(
                    "OpenYAM pickup planning retry", task_id=intent.task_id,
                    grasp_attempt=attempt + 1, planning_retry=planning_recoveries,
                    reached_contact=reached_contact, reason=result.message,
                )
                if reached_contact:
                    failure = self._clear_view_for_pickup_retry(from_lift=True)
                elif from_clearance and not pregrasp_repositioned:
                    pregrasp_repositioned = True
                    failure = self._reposition_at_pickup_clearance(intent)
                else:
                    self._minimum_observation_ts = time.time()
                    failure = None
                retry_from_clearance = failure is None and (from_clearance or reached_contact)
            else:
                return result
            if failure is not None:
                failure.metadata.update(grasp_attempts=attempt, original_failure=result.message)
                return failure
            refreshed = None
            scan_budget = 3 - perception_recoveries if perception_failure else 3
            for scan_attempt in range(scan_budget):
                if scan_attempt:
                    if perception_failure:
                        perception_recoveries += 1
                    self._minimum_observation_ts = time.time()
                    if retry_from_clearance:
                        if failure := self._reposition_at_pickup_clearance(intent):
                            failure.metadata.update(
                                grasp_attempts=attempt, original_failure=result.message,
                            )
                            return failure
                refreshed = self._refresh_pickup_intent(intent, attempt, retry_catalog_revision)
                if (
                    refreshed is not None or not self._task_current()
                    or self._manipulation.effect_uncertain
                ):
                    break
            if not self._task_current():
                stopped = WorkflowOutcome.fail("CANCELLED", "Task retired during pickup redetection")
                stopped.metadata["grasp_attempts"] = attempt
                return stopped
            if refreshed is None:
                return result
            intent = refreshed
        raise AssertionError("Pickup attempts must be positive")

    def _pickup_source_is_current(self, intent: AcceptedIntent) -> bool:
        try:
            return self._scene.confirm_pickup_source(intent.object_id, intent.observation_revision)
        except (LookupError, RemoteError, RuntimeError, ValueError):
            return False

    def _refresh_pickup_intent(
        self, intent: AcceptedIntent, attempt: int, catalog_revision: int | None = None,
    ) -> AcceptedIntent | None:
        if not self._task_current():
            return None
        try:
            refreshed = self._scene.redetect_pickup_source(
                intent.object_id, intent.observation_revision,
                catalog_revision, self._minimum_observation_ts, self.config.retry_frame_settle_s,
            )
        except (LookupError, RemoteError, RuntimeError, ValueError) as error:
            logger.info(
                "OpenYAM pickup source redetection failed", task_id=intent.task_id,
                object_id=intent.object_id, attempt=attempt, reason=str(error),
            )
            return None
        if not self._task_current():
            return None
        if not refreshed:
            logger.info(
                "OpenYAM pickup source association missed", task_id=intent.task_id,
                object_id=intent.object_id, attempt=attempt,
                observation_revision=intent.observation_revision,
            )
            return None
        source = np.array(intent.frozen_box_pose)
        old_center = source[:3, 3].copy()
        new_center = np.asarray(refreshed["center"])
        source[:3, 3] = new_center
        logger.info(
            "OpenYAM pickup source refreshed", task_id=intent.task_id,
            object_id=intent.object_id, attempt=attempt,
            previous_revision=intent.observation_revision,
            revision=refreshed["revision"], previous_center_m=old_center.tolist(),
            center_m=new_center.tolist(),
            displacement_m=float(np.linalg.norm(new_center - old_center)),
        )
        intent = replace(
            intent, observation_revision=refreshed["revision"],
            frozen_box_pose=rigid_matrix(source), box_size=tuple(refreshed["size"]),
        )
        self._accepted_intent = intent
        self._scene_presentation.ar_publish_observed_scene()
        return intent

    def _reposition_at_pickup_clearance(
        self, intent: AcceptedIntent, *, distance_m: float = PICKUP_RETRY_REPOSITION_M,
    ) -> WorkflowOutcome | None:
        group = intent.group_id
        reached = self._fresh_group_pose(group)
        if reached is None:
            return WorkflowOutcome.fail("RETRY_BACKOFF_FAILED", "Fresh pickup pose is unavailable")
        # Clear the sightline at the attained height while avoiding movement
        # toward the camera. The last accepted observation is the best object
        # position available before the next scan.
        camera = getattr(self.config, "camera_position_m", None)
        position = reached.position.to_numpy()
        if camera is not None:
            object_center = np.asarray(intent.frozen_box_pose, dtype=float)[:3, 3]
            horizontal = _camera_clearance_direction(position, np.asarray(camera), object_center)
            direction = np.r_[horizontal, 0.0]
        else:
            direction = -position
            direction[2] = 0.0
        radius = float(np.linalg.norm(direction))
        if not math.isfinite(radius) or radius == 0.0:
            return WorkflowOutcome.fail("RETRY_BACKOFF_FAILED", "Pickup retraction direction unavailable")
        shift = distance_m if camera is not None else min(distance_m, radius / 2)
        distances = (shift, PICKUP_RETRY_REPOSITION_M) if shift > PICKUP_RETRY_REPOSITION_M else (shift,)
        for attempt, distance in enumerate(distances):
            target = PoseStamped(
                frame_id=reached.frame_id, orientation=reached.orientation,
                position=reached.position + Vector3(*(direction * (distance / radius))),
            )
            failure = self._servo(reached, target, group)
            logger.info(
                "OpenYAM pickup retry reposition", task_id=intent.task_id, distance_m=distance,
                success=failure is None, reason=failure.message if failure else None,
            )
            if not (
                failure is not None and failure.error_code == "PLANNING_FAILED"
                and not self._manipulation.effect_uncertain and self._task_current()
                and attempt + 1 < len(distances)
            ):
                break
        if failure is None or (
            failure.error_code == "PLANNING_FAILED" and not self._manipulation.effect_uncertain
            and self._task_current()
        ):
            # A rejected plan leaves the arm at its attained clearance.
            # The next scan still has to verify a fresh, unique observation.
            self._minimum_observation_ts = time.time()
            return None
        return failure

    def _clear_view_for_pickup_retry(self, *, from_lift: bool = False) -> WorkflowOutcome | None:
        if self._last_grasp_leg is None:
            return WorkflowOutcome.fail("RETRY_BACKOFF_FAILED", "No completed grasp approach")
        _, contact, group = self._last_grasp_leg
        reached = self._fresh_group_pose(group)
        if reached is None:
            return WorkflowOutcome.fail("RETRY_BACKOFF_FAILED", "Fresh pickup pose is unavailable")
        clearance = min(self.config.lift_distance_m, PICKUP_RETRY_VIEW_CLEARANCE_M)
        attained_lift = max(0.0, reached.position.z - contact.position.z) if from_lift else 0.0
        rise = clearance - attained_lift
        settled = reached
        if rise > 0:
            clear = PoseStamped(
                frame_id=reached.frame_id, orientation=reached.orientation,
                position=reached.position + Vector3(0, 0, rise),
            )
            if failure := self._servo(reached, clear, group):
                return failure
            settled = self._fresh_group_pose(group)
        intent = self._accepted_intent
        if intent is not None and getattr(self.config, "camera_position_m", None) is not None:
            if failure := self._reposition_at_pickup_clearance(intent, distance_m=0.08):
                return failure
        self._last_grasp_leg = None
        self._minimum_observation_ts = time.time()
        logger.info(
            "OpenYAM pickup retry view clear", group=group, from_lift=from_lift,
            clearance_target_m=clearance, attained_lift_m=attained_lift,
            commanded_rise_m=max(0.0, rise),
            measured_rise_m=settled.position.z - reached.position.z if settled else None,
        )
        return None

    def _place_observed_payload(
        self, target: PoseStamped, observation_pose: PoseStamped, group: str, *,
        reached: PoseStamped | None = None,
    ) -> tuple[PoseStamped, WorkflowOutcome | None]:
        """Use a synchronized payload observation above the release support."""
        held = self._held_context
        if held is None:
            return target, self._servo(observation_pose, target, group)
        reached = reached if reached is not None else self._fresh_group_pose(group)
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
        scene = self._manipulation.read("payload_refinement_scene")
        observed = self._scene.observe_carried_object(
            held.object_id, (world_from_tcp @ attachment).tolist(), held.box_size,
            after_ts=reached.ts,
        )
        if not self._task_current() or self._held_context is not held:
            return target, WorkflowOutcome.fail("CANCELLED", "Operation superseded during observation")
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
        try:
            self._attach_payload(group, held=refined, expected_scene=scene)
        except ReleaseAdmissionChanged as error:
            return target, WorkflowOutcome.fail("STALE_ATTACHMENT", str(error))
        self._held_context = refined
        try:
            self._task_presentation.ar_record_held_object(self._operation.task_id, refined)
        except (LookupError, RemoteError, RuntimeError, ValueError):
            logger.warning("Could not publish refined held geometry", task_id=self._operation.task_id)
        xy = (pose_matrix(target)[:3, :3] @ local_offset)[:2]
        xy *= min(1.0, 0.020 / max(float(np.linalg.norm(xy)), 1e-9))
        logger.info(
            "OpenYAM carried object placement correction", group=group,
            attachment_xy_error_m=delta.tolist(), placement_xy_correction_m=(-xy).tolist(),
        )
        corrected = PoseStamped(
            frame_id=target.frame_id, orientation=target.orientation,
            position=target.position - Vector3(float(xy[0]), float(xy[1]), 0.0),
        )
        failure = self._servo(reached, corrected, group)
        if failure is not None and failure.error_code == "PLANNING_FAILED":
            logger.info("OpenYAM carried object correction rejected before motion", group=group)
            return target, self._servo(reached, target, group)
        return corrected, failure

    def _open_for_reset(self, group: str) -> WorkflowOutcome | None:
        if not self._task_current():
            return WorkflowOutcome.fail("CANCELLED", "Reset recovery retired before gripper effect")
        cfg = self.config.grasp_verification
        try:
            settled = self._command_and_settle(cfg.open_position, group, arrival_tolerance=0.05)
        except ReleaseAdmissionChanged as error:
            return WorkflowOutcome.fail("RELEASE_EXIT_BLOCKED", str(error))
        if settled.settled and settled.position is not None and RESET_OPEN_MIN <= settled.position <= 1:
            return None
        return WorkflowOutcome.fail("GRIPPER_OPEN_FAILED", "Gripper opening was not confirmed")

    def _reset_jaw_evidence(self, group: str) -> float | None:
        deadline = time.monotonic() + 0.6
        previous = 0.0
        readings: deque[float] = deque(maxlen=3)
        while time.monotonic() < deadline and self._task_current():
            feedback = self._hold_feedback(group)
            if (
                feedback is not None and feedback[1] is not None and 0 <= feedback[1] <= 1
                and feedback[0] > previous
            ):
                previous = feedback[0]
                if -0.1 <= time.time() - previous <= self.config.max_joint_state_age_s:
                    readings.append(feedback[1])
                    if len(readings) == 3 and max(readings) - min(readings) <= 0.02:
                        return readings[-1]
                else:
                    readings.clear()
            time.sleep(0.025)
        return None

    @rpc
    def prepare_supported_reset(
        self, context: Any, held: HeldObject | None, bench: WorkspaceBoxConfig,
        source: Matrix | None,
    ) -> tuple[WorkflowOutcome, str | None]:
        """Release under a dedicated native reservation, then yield to WebXR Reset."""
        with self._workflow_scope():
            self._manipulation = WorkflowGateway(self._task_runtime, context, None)
            self._task_current = self._manipulation.current
            goal = ResetGoal(held, bench, source)
            self._operation = OpenYamOperation(
                context.task_id, context.task_generation, goal, OperationStage.RECOVER,
            )
            self._held_context = held
            self._accepted_intent = None
            result, obstacle = self._recover_for_reset(context.group_id, goal)
            self._operation.report(result)
            return result, obstacle

    def _recover_for_reset(
        self, group: str, goal: ResetGoal,
    ) -> tuple[WorkflowOutcome, str | None]:
        held = goal.held
        opening = self._reset_jaw_evidence(group)
        if opening is None:
            return WorkflowOutcome.fail("RESET_BLOCKED", "Fresh stationary jaw feedback unavailable"), None
        closed = self.config.grasp_verification
        if opening >= RESET_OPEN_MIN or abs(opening - closed.closed_position) <= closed.settle_tolerance:
            if opening < RESET_OPEN_MIN:
                if failure := self._open_for_reset(group):
                    return failure, None
            pending = self._manipulation.command("confirm_pending_release")
            if pending.get("status") != "completed" and held is not None:
                cleared = self._manipulation.command("set_payload", payload=None)
                if cleared.get("status") != "completed":
                    return WorkflowOutcome.fail(
                        "RESET_BLOCKED", "Native payload clearance unconfirmed",
                    ), None
            if pending.get("status") == "completed":
                self._operation.verified_effects.add("release")
            obstacle = self._manipulation.read("released_contact")
            if obstacle is not None:
                failure = self._recover_released_contact(group, obstacle)
                if failure is not None:
                    if pending.get("status") == "completed":
                        failure.metadata["released_at_support"] = True
                    return failure, obstacle
            return WorkflowOutcome.ok("Gripper open and clear"), obstacle
        if held is None:
            return WorkflowOutcome.fail("RESET_BLOCKED", "Partly open gripper has no payload geometry"), None
        return self._set_down_for_reset(group, held, goal.support, goal.source)

    def _recover_released_contact(self, group: str, obstacle: str) -> WorkflowOutcome | None:
        if self._manipulation.read("full_scene_clear_at_feedback"):
            return None
        reached = self._fresh_group_pose(group)
        if reached is None:
            return WorkflowOutcome.fail("RESET_BLOCKED", "Fresh TCP pose unavailable")
        offset = self.config.pregrasp_offset
        target = self._offset_pose(reached, offset)
        upward = PoseStamped(
            frame_id=reached.frame_id, orientation=reached.orientation,
            position=reached.position + Vector3(0, 0, offset),
        )
        candidates = [target]
        if pose_error(target, upward)[0] > .005:
            candidates.append(upward)
        blocker = "No checked separation from the released object"
        for candidate in candidates:
            if not self._task_current():
                return WorkflowOutcome.fail("CANCELLED", "Reset retired before withdrawal")
            try:
                checked = self._placement_preview.ar_check_release_exit(
                    self._manipulation.context, obstacle, candidate, reached, home_only=True,
                )
            except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                blocker = str(error)
                continue
            return self._retreat_after_release(reached, checked, group, obstacle)
        return WorkflowOutcome.fail("RELEASE_EXIT_BLOCKED", blocker)

    def _set_down_for_reset(
        self, group: str, held: HeldObject, bench: WorkspaceBoxConfig,
        source: Matrix | None,
    ) -> tuple[WorkflowOutcome, str | None]:
        reached = self._fresh_group_pose(group)
        if reached is None:
            return WorkflowOutcome.fail("RESET_BLOCKED", "Fresh TCP pose unavailable"), None
        attachment = np.asarray(held.tcp_from_object)
        self._attach_payload(group, held=held)
        support = self.config.support_plane_z_m
        # A registered box can omit the object's invisible underside. Preserve
        # its measured gap above support instead of plunging that proxy to the plane.
        proxy_bottom = support
        if source is not None:
            source_pose = np.asarray(source)
            source_bottom = (
                source_pose[2, 3] - np.abs(source_pose[2, :3]) @ (np.asarray(held.box_size) / 2)
            )
            proxy_bottom = max(support, source_bottom)
        targets = reset_support_targets(
            pose_matrix(reached) @ attachment, held.box_size, bench, proxy_bottom,
            RELEASE_LATERAL_CORRECTION_THRESHOLD_M,
        )
        clear = self._scene.clear_support_locations(
            [target.tolist() for target in targets], held.box_size,
            RELEASE_LATERAL_CORRECTION_THRESHOLD_M,
        )
        exit_blocker = None
        route_blocker = None
        support_blocker = None
        height_misses = 0
        for attempt, index in enumerate(clear):
            if not self._task_current():
                break
            target = targets[index]
            if attempt and not self._scene.clear_support_locations(
                [target.tolist()], held.box_size, RELEASE_LATERAL_CORRECTION_THRESHOLD_M,
            ):
                if support_blocker is None:
                    support_blocker = WorkflowOutcome.fail(
                        "RESET_BLOCKED", "Alternate set-down support is no longer clear",
                    )
                continue
            place = matrix_pose(target @ np.linalg.inv(attachment), self.config.planning_frame)
            if failure := self._servo(
                reached, place, group, position_tolerance_m=RELEASE_HEIGHT_TOLERANCE_M,
            ):
                if failure.error_code == "PLANNING_FAILED":
                    if route_blocker is None:
                        route_blocker = WorkflowOutcome.fail(
                            "RESET_BLOCKED", f"No checked route to clear set-down support. {failure.message}",
                        )
                    continue
                return failure, None
            attained, measured, failure = self._measure_release_pose(place, group, held)
            if failure is not None:
                return failure, None
            assert attained is not None and measured is not None
            bottom = measured[2, 3] - np.abs(measured[2, :3]) @ (np.asarray(held.box_size) / 2)
            if not -RESET_SUPPORT_HEIGHT_M <= bottom - proxy_bottom <= RELEASE_HEIGHT_TOLERANCE_M:
                exit_blocker = WorkflowOutcome.fail(
                    "RESET_BLOCKED", "Set-down missed the checked support height",
                )
                height_misses += 1
                if height_misses == PLACEMENT_STEP_ATTEMPTS:
                    break
                reached = attained
                continue
            if (
                np.linalg.norm(measured[:2, 3] - target[:2, 3])
                > RELEASE_LATERAL_CORRECTION_THRESHOLD_M
                or not release_within_checked_support(
                    target, measured, held.box_size, RELEASE_LATERAL_CORRECTION_THRESHOLD_M,
                )
            ):
                exit_blocker = WorkflowOutcome.fail("RESET_BLOCKED", "Set-down missed the checked support")
                reached = attained
                continue
            if reason := self._scene.placement_area_error(
                rigid_matrix(measured), held.box_size, held.label, PLACEMENT_RELEASE_CLEARANCE_M,
            ):
                exit_blocker = WorkflowOutcome.fail("RESET_BLOCKED", reason)
                reached = attained
                continue
            placed = released_box(held.object_id, held.box_size, self.config.planning_frame, measured)
            retreat = PoseStamped(
                frame_id=attained.frame_id, orientation=attained.orientation,
                position=attained.position + Vector3(0, 0, self.config.pregrasp_offset),
            )
            checked = self._check_supported_release(placed, attained, retreat, home_only=True)
            if isinstance(checked, WorkflowOutcome):
                if checked.error_code == "CANCELLED":
                    return checked, None
                exit_blocker = checked
                reached = attained
                continue
            if failure := self._release_supported(group, checked):
                return failure, None
            self._operation.verified_effects.add("release")
            if failure := self._retreat_after_release(attained, checked.retreat, group, placed.name):
                failure.metadata["released_at_support"] = True
                return failure, placed.name
            return WorkflowOutcome.ok("Object set down and gripper open"), placed.name
        return (
            route_blocker or support_blocker or exit_blocker
            or WorkflowOutcome.fail("RESET_BLOCKED", "No reachable clear workbench support"),
            None,
        )

    @rpc
    def run_accepted_intent(
        self, intent: AcceptedIntent, context: Any, held: HeldObject | None
    ) -> tuple[WorkflowOutcome, HeldObject | None]:
        with self._workflow_scope():
            self._accepted_intent = intent
            self._held_context = held
            self._manipulation = WorkflowGateway(
                self._task_runtime, context, self._task_presentation,
                before_pick_effect=lambda: self._before_pick_effect(intent.object_id),
            )
            self._task_current = self._manipulation.current
            operation = OpenYamOperation(
                context.task_id, context.task_generation, intent, OperationStage.OBSERVE,
            )
            self._operation = operation
            outcome, attachment = self._run_operation(intent, held)
            operation.report(outcome)
            return outcome, attachment

    def _run_operation(
        self, intent: AcceptedIntent, held: HeldObject | None,
    ) -> tuple[WorkflowOutcome, HeldObject | None]:
        try:
            if held is None:
                self._operation.stage = OperationStage.PICKUP
                result = self._pick_accepted_source(intent)
                if not result.success:
                    if self._holding_object:
                        self._record_uncertain()
                    return self._task_failure(result)
                if self._held_context is not None:
                    self._held_context = replace(self._held_context, state="held")
                    self._operation.verified_effects.add("attachment")
                    self._task_presentation.ar_record_held_object(intent.task_id, self._held_context)
                    try:
                        self._manipulation.command("retire_observed_source")
                    except (LookupError, RemoteError, RuntimeError, ValueError):
                        logger.warning("Pickup source clearance could not be recorded", exc_info=True)
                if intent.attempt_id and self._held_context is not None:
                    if failure := self._arm_idle_return("holding"):
                        return self._task_failure(failure)
                    return WorkflowOutcome.ok(
                        "Lift verified. Holding object", rest_phase="holding",
                    ), self._held_context
            elif (
                held.object_id != intent.object_id or held.state == "lifting"
                or held.attachment_revision != intent.attachment_revision
            ):
                return WorkflowOutcome.fail("STALE_ATTACHMENT", "Held attachment changed"), held
            else:
                identity = self._manipulation.read("payload_identity")
                if identity is None or tuple(identity) != (held.object_id, held.attachment_revision):
                    return WorkflowOutcome.fail("STALE_ATTACHMENT", "Native attachment changed"), None
                self._holding_object = True
            if self._held_context is None:
                return self._task_failure(WorkflowOutcome.fail(
                    "NO_PAYLOAD", "Verified closure context unavailable"
                ))
            if not self._task_current():
                return self._task_failure(WorkflowOutcome.fail("CANCELLED", "Operation superseded"))
            self._operation.stage = OperationStage.CARRY
            _, reached, measured_placement, failure = self._position_payload_for_release(intent)
            if failure is not None:
                return self._task_failure(failure)
            assert reached is not None and measured_placement is not None
            if not self._task_current():
                return self._task_failure(WorkflowOutcome.fail("CANCELLED", "Operation superseded"))
            self._operation.stage = OperationStage.RELEASE
            result = self._finish_placement(intent, reached, measured_placement)
            return (result, None) if result.success else self._task_failure(result)
        except Exception:
            logging.getLogger(__name__).exception("OpenYAM task %s failed", intent.task_id)
            self._record_uncertain()
            failure = WorkflowOutcome.fail("TASK_FAILED", "Grasp or placement failed")
            return self._task_failure(failure)

    def _arm_idle_return(self, phase: Literal["holding", "ready"]) -> WorkflowOutcome | None:
        try:
            result = self._manipulation.command("arm_idle_return", phase=phase)
        except (LookupError, RemoteError, RuntimeError, ValueError) as error:
            return WorkflowOutcome.fail("IDLE_RETURN_FAILED", str(error))
        if result.get("status") != "completed":
            return WorkflowOutcome.fail(
                "IDLE_RETURN_FAILED", result.get("message") or "Idle return was not armed",
            )
        return None

    def _finish_placement(
        self, intent: AcceptedIntent, reached: PoseStamped, measured_placement: np.ndarray,
    ) -> WorkflowOutcome:
        group = intent.group_id
        if not release_within_checked_support(
            np.asarray(intent.native_destination), measured_placement,
            intent.box_size, PLACEMENT_TARGET_CLEARANCE_M,
        ):
            return WorkflowOutcome.fail("INVALID_PLACEMENT", "Release moved outside the checked support")
        placed = released_box(
            intent.object_id, intent.box_size, self.config.planning_frame, measured_placement,
        )
        checked = self._check_supported_release(
            placed, reached, self._offset_pose(reached, self.config.pregrasp_offset),
        )
        if isinstance(checked, WorkflowOutcome):
            return checked
        retreat = checked.retreat
        released_after = time.time()
        if failure := self._release_supported(group, checked):
            if failure.error_code != "RELEASE_EXIT_BLOCKED" or failure.metadata.get("release_attempts") != 1:
                self._record_uncertain()
            return failure
        self._holding_object = False
        self._held_context = None
        self._operation.verified_effects.add("release")
        logger.info("OpenYAM placement release verified", task_id=intent.task_id, group=group)
        try:
            self._scene.record_released_object(
                intent.object_id, tuple(measured_placement[:3, 3]), intent.box_size, time.time(),
            )
            self._scene_presentation.ar_publish_observed_scene()
            self._task_presentation.ar_record_held_object(intent.task_id, None)
        except (LookupError, RemoteError, RuntimeError, ValueError):
            logger.warning("Could not publish acknowledged release", task_id=intent.task_id, exc_info=True)
        if not self._task_current():
            return WorkflowOutcome.fail("CANCELLED", "Operation superseded after verified release")
        self._operation.stage = OperationStage.WITHDRAW
        destination = "Reset"
        try:
            state = self._manipulation.get_state().groups.get(group)
            ready = None if state is None else state.joint_presets.get("ready")
            if ready is None:
                failure = self._return_home_after_release(reached, retreat, group, placed.name)
            else:
                destination = "Ready"
                failure = self._clear_after_release(reached, retreat, group, placed.name)
                if failure is None:
                    self._operation.stage = OperationStage.RETURN
                    failure = self._move_to_ready(group, ready)
                if failure is None:
                    failure = self._arm_idle_return("ready")
        except (LookupError, RemoteError, RuntimeError, ValueError) as error:
            failure = WorkflowOutcome.fail(
                "EXECUTION_FAILED" if self._task_current() else "CANCELLED", str(error),
            )
        if failure is None:
            self._operation.stage = OperationStage.VERIFY
            self._operation.verified_effects.add("arm_recovery")
        resting_observation = None
        if not self._manipulation.effect_uncertain and self._task_current():
            try:
                resting_observation = self._scene.verify_resting_placement(
                    intent.object_id, intent.label, intent.native_destination, intent.box_size, released_after,
                )
            except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                logger.info("OpenYAM resting placement unverified", task_id=intent.task_id, reason=str(error))
        verified = bool(resting_observation and self._task_current())
        if verified:
            self._operation.resting_observation = resting_observation
            self._operation.verified_effects.add("placement")
            try:
                self._scene_presentation.ar_publish_observed_scene()
            except (LookupError, RemoteError, RuntimeError, ValueError):
                logger.warning("Could not publish verified placement", task_id=intent.task_id, exc_info=True)
        if failure is not None:
            failure.metadata["placement_released"] = True
            if failure.error_code != "CANCELLED":
                logger.info(
                    "OpenYAM post-place move incomplete",
                    task_id=intent.task_id, destination=destination, reason=failure.message,
                )
                failure.error_code = f"{destination.upper()}_FAILED"
                failure.metadata[f"{destination.lower()}_reason"] = failure.message
                release_status = "Object placed" if verified else "Object released"
                failure.message = f"{release_status}. {destination} incomplete."
            return failure
        if destination == "Ready":
            logger.info("OpenYAM Ready settled", task_id=intent.task_id, group=group)
            return WorkflowOutcome.ok(
                "Object placed. Arm ready." if verified else "Object released. Arm ready.",
                task_id=intent.task_id,
                placement_released=True, rest_phase="ready",
            )
        return WorkflowOutcome.ok(
            "Object placed. Arm reset." if verified else "Object released. Arm reset.",
            task_id=intent.task_id, placement_released=True,
        )

    def _move_to_ready(self, group: str, target: JointState) -> WorkflowOutcome | None:
        plan = self._manipulation.plan_to_joints({group: target})
        if not plan.succeeded:
            return WorkflowOutcome.fail("PLANNING_FAILED", f"Could not plan to Ready: {plan.message}")
        execution = self._manipulation.execute(blocking=True)
        if not execution.succeeded:
            return WorkflowOutcome.fail(
                "EXECUTION_FAILED", f"Could not move to Ready: {execution.message}",
            )
        if failure := self._await_home(target, group, pose_name="Ready"):
            return failure
        opening = self._reset_jaw_evidence(group)
        if opening is None or opening < RESET_OPEN_MIN:
            return WorkflowOutcome.fail(
                "GRIPPER_OPEN_FAILED", "Open gripper was not confirmed at Ready",
            )
        return None

    def _position_payload_for_release(
        self, intent: AcceptedIntent, *, attempts: int = PLACEMENT_STEP_ATTEMPTS,
    ) -> tuple[PoseStamped | None, PoseStamped | None, np.ndarray | None, WorkflowOutcome | None]:
        group = intent.group_id
        held = self._held_context
        assert held is not None
        place = matrix_pose(held.placement_tcp(intent), self.config.planning_frame)
        preplace = self._offset_pose(place, self.config.pregrasp_offset)
        observation = self._payload_observation_pose(place)
        start, failure = self._move_to_preplace(preplace, group, observation=observation)
        if failure is not None:
            return None, None, None, failure
        at_observation = start is observation
        for attempt in range(1, attempts + 1):
            held = self._held_context
            assert held is not None
            place = matrix_pose(held.placement_tcp(intent), self.config.planning_frame)
            # Observe the payload before it can contact the destination.
            observation_pose = self._payload_observation_pose(place)
            failure = None if at_observation else self._servo(
                start, observation_pose, group,
                position_tolerance_m=RELEASE_HEIGHT_TOLERANCE_M,
            )
            if failure is None:
                place, failure = self._place_observed_payload(place, observation_pose, group)
            elif failure.error_code == "PLANNING_FAILED":
                failure = self._servo(start, place, group)
            if failure is None:
                assert self._held_context is not None
                reached, measured, failure = self._measure_release_pose(
                    place, group, self._held_context,
                )
                if failure is None:
                    return place, reached, measured, None
            failure.metadata["placement_attempts"] = attempt
            if (
                attempt == attempts or not self._task_current()
                or self._manipulation.effect_uncertain
                or failure.error_code not in {"PLANNING_FAILED", "EXECUTION_FAILED"}
            ):
                return None, None, None, failure
            attained = self._fresh_group_pose(group)
            if attained is None:
                return None, None, None, failure
            start = attained
            at_observation = False
            logger.info(
                "OpenYAM retrying placement from attained pose", task_id=intent.task_id,
                attempt=attempt, reason=failure.message,
            )
        raise AssertionError("Placement attempts must be positive")

    @staticmethod
    def _payload_observation_pose(place: PoseStamped) -> PoseStamped:
        return PoseStamped(
            frame_id=place.frame_id, orientation=place.orientation,
            position=place.position + Vector3(0, 0, 0.020),
        )

    def _move_to_preplace(
        self, target: PoseStamped, group: str, *, observation: PoseStamped | None = None,
    ) -> tuple[PoseStamped, WorkflowOutcome | None]:
        goal = observation if observation is not None else target
        for attempt in range(1, PLACEMENT_STEP_ATTEMPTS + 1):
            failure = self._move(goal, group)
            if (
                attempt == 1 and goal is observation and failure is not None
                and failure.error_code == "PLANNING_FAILED" and self._task_current()
                and not self._manipulation.effect_uncertain
            ):
                logger.info(
                    "OpenYAM direct loaded observation rejected before motion",
                    group=group, reason=failure.message,
                )
                goal = target
                failure = self._move(goal, group)
            if failure is None:
                return goal, None
            failure.metadata["preplace_attempts"] = attempt
            if (
                attempt == PLACEMENT_STEP_ATTEMPTS or not self._task_current()
                or self._manipulation.effect_uncertain
                or failure.error_code not in {"PLANNING_FAILED", "EXECUTION_FAILED"}
                or self._fresh_group_pose(group) is None
            ):
                return goal, failure
            logger.info("OpenYAM retrying preplace", group=group, attempt=attempt, reason=failure.message)
        raise AssertionError("Preplace attempts must be positive")

    def _check_supported_release(
        self, obstacle: Obstacle, attained: PoseStamped, retreat: PoseStamped, *,
        home_only: bool = False,
    ) -> CheckedRelease | WorkflowOutcome:
        try:
            target = self._placement_preview.ar_check_release_exit(
                self._manipulation.context, obstacle, retreat, attained,
                home_only=home_only, prepare=True,
            )
        except (LookupError, RemoteError, RuntimeError, ValueError) as error:
            if not self._task_current():
                return WorkflowOutcome.fail("CANCELLED", "Operation superseded before release")
            return WorkflowOutcome.fail("RELEASE_EXIT_BLOCKED", str(error))
        return CheckedRelease(obstacle, target)

    def _release_supported(self, group: str, checked: CheckedRelease) -> WorkflowOutcome | None:
        if failure := self._release_at_placement(group):
            return failure
        receipt = self._manipulation.command("confirm_pending_release")
        if receipt.get("status") != "completed" or receipt.get("obstacle") != checked.obstacle.name:
            return WorkflowOutcome.fail("RELEASE_FAILED", "Native payload release unconfirmed")
        return None

    def _release_at_placement(self, group: str) -> WorkflowOutcome | None:
        for attempt in range(1, PLACEMENT_STEP_ATTEMPTS + 1):
            failure = self._open_for_reset(group)
            if failure is None:
                return None
            failure.metadata["release_attempts"] = attempt
            if (
                attempt == PLACEMENT_STEP_ATTEMPTS or not self._task_current()
                or self._manipulation.effect_uncertain
                or failure.error_code != "GRIPPER_OPEN_FAILED"
            ):
                return failure
            logger.info("OpenYAM retrying release", group=group, attempt=attempt, reason=failure.message)
        raise AssertionError("Release attempts must be positive")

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
            # Compensate a measured high shortfall within the existing
            # Cartesian band. The loaded planner still checks the descent.
            high_release_pose = (
                residual[2] > RELEASE_HEIGHT_TOLERANCE_M
                and float(np.linalg.norm(residual)) <= self.config.contact_position_tolerance_m
            )
            lateral_support_miss = (
                height <= RELEASE_HEIGHT_TOLERANCE_M
                and PLACEMENT_TARGET_CLEARANCE_M < lateral <= self.config.contact_position_tolerance_m
            )
            if allow_correction and (nearby_release_error or high_release_pose or lateral_support_miss):
                xy_offset = -residual[:2]
                if lateral > RELEASE_MAX_XY_COMPENSATION_M:
                    xy_offset *= RELEASE_MAX_XY_COMPENSATION_M / lateral
                z_offset = (
                    -min(float(residual[2]), RELEASE_MAX_DOWNWARD_COMPENSATION_M)
                    if high_release_pose else 0.0
                )
                corrected_target = PoseStamped(
                    frame_id=target.frame_id,
                    position=target.position + Vector3(
                        float(xy_offset[0]), float(xy_offset[1]), z_offset,
                    ),
                    orientation=target.orientation,
                )
                logger.info(
                    "OpenYAM release pose correction", group=group, lateral_error_m=lateral,
                    vertical_error_m=float(residual[2]), xy_compensation_m=xy_offset.tolist(),
                    z_compensation_m=z_offset,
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
            else:
                break
        return WorkflowOutcome.fail("RESET_FAILED", "Retreat is not clear in the full scene")

    def _return_home_after_release(
        self, reached: PoseStamped, retreat: PoseStamped, group: str, obstacle: str,
    ) -> WorkflowOutcome | None:
        if failure := self._clear_after_release(reached, retreat, group, obstacle):
            return failure
        operation = getattr(self, "_operation", None)
        if operation is not None:
            operation.stage = OperationStage.RETURN
        return self._return_home(group, settle_for_scan=True)

    def _clear_after_release(
        self, reached: PoseStamped, retreat: PoseStamped, group: str, obstacle: str,
    ) -> WorkflowOutcome | None:
        try:
            clear = self._manipulation.read("full_scene_clear_at_feedback")
        except (LookupError, RemoteError, RuntimeError, ValueError):
            if not self._task_current():
                return WorkflowOutcome.fail("CANCELLED", "Task retired after release")
            clear = False
        logger.info("OpenYAM full-scene clearance after release", group=group, clear=clear)
        if clear is not True:
            return self._retreat_after_release(reached, retreat, group, obstacle)
        return None

    def _await_home(
        self, target: JointState, group: str, *, pose_name: Literal["Home", "Ready"] = "Home",
    ) -> WorkflowOutcome | None:
        """Reuse the completed native operation's measured endpoint window when available."""
        try:
            samples = self._manipulation.completed_endpoint_samples(group)
        except (AttributeError, LookupError, RemoteError, RuntimeError, TypeError, ValueError):
            samples = []
        expected = dict(zip(target.name, target.position, strict=True))
        now = time.time()
        first = previous = 0.0
        count = 0
        for sample in samples:
            if sample.ts < previous:
                return super()._await_home(target, group, pose_name=pose_name)
            if sample.ts == previous:
                continue
            valid = (
                expected and set(sample.name) == expected.keys()
                and len(sample.name) == len(sample.position) == len(expected)
                and -0.1 <= now - sample.ts <= self.config.max_joint_state_age_s
                and all(
                    abs(value - expected[name]) <= self.config.home_joint_tolerance_rad
                    for name, value in zip(sample.name, sample.position, strict=True)
                )
            )
            if not valid or not 0 < sample.ts - previous <= 0.1:
                first, count = sample.ts, 0
            if valid:
                if count == 0:
                    first = sample.ts
                count += 1
            previous = sample.ts
        if count >= 3 and previous - first >= 0.2 and now - previous <= 0.1 and self._task_current():
            return None
        return super()._await_home(target, group, pose_name=pose_name)
