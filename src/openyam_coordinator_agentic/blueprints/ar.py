"""Agentic AR composition with one native execution owner and task-only tools."""

from __future__ import annotations

from collections import Counter, deque
from collections.abc import Callable
from dataclasses import dataclass
import logging
import math
import os
import pickle
import threading
import time
from typing import Any, Protocol
from uuid import uuid4

import numpy as np
from reactivex.disposable import Disposable
from scipy.spatial.transform import Rotation

from dimos.agents.agent import AgentConfig
from dimos.agents.mcp.mcp_server import McpServer
from dimos.ar.manipulation.adapter import DimOSManipulationAdapter
from dimos.ar.manipulation.model import describe_model
from dimos.ar.manipulation.model_config import make_ar_openyam_model
from dimos.ar.manipulation.module import ARManipulationModule, ARManipulationModuleConfig
from dimos.ar.manipulation.payload import extend_released_retreat, retreat_contact_scene, split_finger_sweeps
from dimos.ar.manipulation.planner_worker import PlanningWorkerSpec
from dimos.ar.manipulation.protocol import ManipulationError
from dimos.ar.manipulation.runtime import RELEASE_START_TOLERANCE_RAD, ReleasedContact
from dimos.ar.manipulation.task import TaskContext
from dimos.ar.manipulation.task_coordinator import FencedExecutionPort, TaskOpenYamCoordinator
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.manipulation.manipulation_spec import PlanResult
from dimos.manipulation.planning.groups.models import PlanningGroup
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
from dimos.spec.utils import Spec
from openyam_coordinator_agentic.blueprints.bench import bench_ar
from openyam_coordinator_agentic.blueprints.grasp import make_openyam_grasp_graspgenx
from openyam_coordinator_agentic.config import (
    ArmJoints,
    OpenYamWorkspaceConfig,
    load_workspace_config,
)
from openyam_coordinator_agentic.dense_scene_registration import ReleasedFootprintEvidence
from openyam_coordinator_agentic.grasp_quality import pose_matrix
from openyam_coordinator_agentic.intent_module import ManipulationIntentModule
from openyam_coordinator_agentic.manipulation_intent import HeldObject, Matrix, rigid_matrix
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.placement_preview import (
    PlacementPath,
    plan_release_exit,
    preview_placement_path,
    released_box,
)
from openyam_coordinator_agentic.spatial_scan import SpatialScanModule
from openyam_coordinator_agentic.task_agent import ARTaskGuardedAgent
from openyam_coordinator_agentic.task_workflow import (
    RESET_OPEN_MIN,
    TaskBoundPickAndPlaceModule,
    WorkflowGateway,
)
from openyam_coordinator_agentic.workspace_geometry import WorkspaceBoxConfig
from openyam_coordinator_agentic.workspace_module import (
    WorkspaceManipulationConfig,
    WorkspaceManipulationModule,
)

logger = logging.getLogger(__name__)


_JAW_HISTORY_LIMIT = 1024
_RESET_RELEASE_TIMEOUT_S = 30.0


@dataclass(frozen=True)
class CheckedWithdrawal:
    context: TaskContext
    obstacle: str
    target: PoseStamped
    evidence: tuple[PlanResult, JointState, bytes]


@dataclass(frozen=True)
class CheckedRest:
    context: TaskContext
    target: JointState
    speed_scale: float
    evidence: tuple[PlanResult, JointState, bytes]


class ResetWorkflowSpec(Spec, Protocol):
    def prepare_supported_reset(
        self, context: TaskContext, held: HeldObject | None, bench: WorkspaceBoxConfig,
        source: Matrix | None,
    ) -> tuple[WorkflowOutcome, str | None]: ...


class ResetAttachmentSpec(Spec, Protocol):
    def ar_spatial_quiescent(self) -> bool: ...
    def ar_reset_held_object(self) -> tuple[HeldObject | None, Matrix | None]: ...
    def ar_record_reset_release(self, held: HeldObject) -> None: ...
    def ar_confirm_commanded_reset_open(self, cutoff: float) -> None: ...


class ReleasedFootprintEvidenceSpec(Spec, Protocol):
    def recovery_scene_evidence(self) -> tuple[int, ...]: ...

    def source_support_clear(
        self, source: Any, size: tuple[float, float, float], lateral_margin_m: float,
        *, full_coverage_after: float | None = None,
    ) -> bool: ...

    def record_released_object(
        self, object_id: str, center: tuple[float, float, float],
        size: tuple[float, float, float], timestamp: float,
    ) -> None: ...

    def corroborate_released_footprints(
        self, proxies: list[tuple[str, Matrix, tuple[float, float, float], float]],
    ) -> list[ReleasedFootprintEvidence]: ...


class ARCheckedManipulationConfig(ARManipulationModuleConfig, WorkspaceManipulationConfig):
    gripper_feedback_travel: tuple[float, float]
    ready_joints: ArmJoints | None = None
    reset_withdrawal_m: float = 0.06


class OpenYamSceneAdapter(DimOSManipulationAdapter):
    def __init__(self, module: ARManipulationModule) -> None:
        super().__init__(module)
        self.scene_update_lock = threading.RLock()

    def scene_snapshot(self) -> bytes:
        with self.scene_update_lock:
            obstacles, payload = pickle.loads(super().scene_snapshot())
        if payload is not None:
            # The attached model represents the selected object while its source
            # footprint is kept for reconciliation if the attachment is lost.
            source = f"observed:{payload.object_id}"
            obstacles = [item for item in obstacles if item.name != source]
        return pickle.dumps((obstacles, payload), protocol=5)


class ARCheckedManipulationModule(ARManipulationModule, WorkspaceManipulationModule):
    """One native owner with passive bench feedback and configured AR workers."""

    config: ARCheckedManipulationConfig
    _control_coordinator: TaskOpenYamCoordinator
    _reset_workflow: ResetWorkflowSpec
    _reset_attachment: ResetAttachmentSpec
    _released_footprint_evidence: ReleasedFootprintEvidenceSpec
    gripper_feedback_joint_state: In[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # Native lifecycle and all RPCs use the same scene adapter.
        self._adapter = OpenYamSceneAdapter(self)
        self._runtime.adapter = self._adapter
        self._pickup_contact: tuple[TaskContext, Obstacle] | None = None
        self._jaw_feedback_lock = threading.Lock()
        self._reset_release_speed: tuple[TaskContext, float] | None = None
        self._checked_rest: CheckedRest | None = None
        self._checked_withdrawal: CheckedWithdrawal | None = None
        self._jaw_feedback: deque[tuple[float, float | None]] = deque(maxlen=_JAW_HISTORY_LIMIT)

    idle_return_group = "manipulator"
    priority_reset = True

    def _group_joint_presets(self, group: PlanningGroup) -> dict[str, JointState]:
        presets = super()._group_joint_presets(group)
        ready = self.config.ready_joints
        if ready is not None and group.id == self.idle_return_group:
            positions = dict(zip(self.config.model.joint_names, ready, strict=True))
            presets["ready"] = JointState(
                name=list(group.joint_names), position=[positions[name] for name in group.joint_names],
            )
        return presets

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(
            self.gripper_feedback_joint_state.subscribe(self._record_jaw_acquisition)
        ))

    def _record_jaw_acquisition(self, sample: JointState) -> None:
        # The connection publishes before the control coordinator merges and
        # restamps its cached state.
        if (
            not -0.1 <= time.time() - sample.ts <= self.config.feedback_max_age_s
            or len(sample.name) != len(sample.position)
            or sample.name.count(OPENYAM_GRIPPER_JOINT) != 1
        ):
            return
        position = float(sample.position[sample.name.index(OPENYAM_GRIPPER_JOINT)])
        closed, opened = self.config.gripper_feedback_travel
        opening = (position - closed) / (opened - closed)
        with self._jaw_feedback_lock:
            if not self._jaw_feedback or sample.ts > self._jaw_feedback[-1][0]:
                valid_opening = opening if math.isfinite(opening) and 0 <= opening <= 1 else None
                self._jaw_feedback.append((sample.ts, valid_opening))

    def _get_group_gripper_measurement(self, group: PlanningGroup) -> tuple[float, float | None]:
        if not self._group_gripper_task(group):
            return 0.0, None
        with self._jaw_feedback_lock:
            return self._jaw_feedback[-1] if self._jaw_feedback else (0.0, None)

    def _get_group_gripper_measurements_since(
        self, group: PlanningGroup, after_ts: float,
    ) -> list[tuple[float, float | None]]:
        if not self._group_gripper_task(group):
            return []
        with self._jaw_feedback_lock:
            return [sample for sample in self._jaw_feedback if sample[0] > after_ts]

    def _initialize_execution(self) -> None:
        super()._initialize_execution()
        self._execution_manager._coordinator = FencedExecutionPort(self._control_coordinator)

    def require_reset_release(self, group: str) -> None:
        feedback = self._runtime.fresh_gripper(group)
        if (
            self._adapter.payload is not None
            or feedback is None or feedback[1] is None or not RESET_OPEN_MIN <= feedback[1] <= 1
        ):
            raise ManipulationError(
                "supported_release_blocked", "Reset requires fresh open-gripper feedback and clear jaws",
            )

    @rpc
    def ar_reconcile_released_scene(self) -> None:
        """Replace release proxies only after the bench scan covers the same footprint."""
        snapshot = {
            obstacle.name: obstacle for obstacle in self._world_monitor.world.get_obstacles()
            if obstacle.name.startswith(("placed:", "observed:")) and len(obstacle.dimensions) == 3
        }
        if not snapshot:
            return
        confirmed = {
            proof.name: proof.observed
            for proof in self._released_footprint_evidence.corroborate_released_footprints([
                (name, rigid_matrix(pose_matrix(obstacle.pose)),
                 (obstacle.dimensions[0], obstacle.dimensions[1], obstacle.dimensions[2]),
                 obstacle.pose.ts)
                for name, obstacle in snapshot.items()
            ])
        }
        if not confirmed:
            return
        occurrences = Counter(
            item.object_id for item in confirmed.values() if item is not None
        )
        runtime = self._runtime
        with runtime.lock, self._adapter.scene_update_lock:
            if (
                runtime.tasks.current is not None or runtime.operation.id is not None
                or runtime.planning.locked() or runtime.session.token is not None
                or runtime.following_tail is not None or runtime._pending_native is not None
                or runtime._return_thread is not None or runtime._retreat_contact is not None
            ):
                return
            current = self._world_monitor.world.get_obstacles()
            names = {item.name for item in current}
            for obstacle in current:
                prior = snapshot.get(obstacle.name)
                if (
                    obstacle.name in confirmed and prior is not None
                    and obstacle.pose.ts == prior.pose.ts and obstacle == prior
                ):
                    observed = confirmed[obstacle.name]
                    if observed is None:
                        if self._world_monitor.remove_obstacle(obstacle.name):
                            names.discard(obstacle.name)
                    elif occurrences[observed.object_id] == 1:
                        replacement = released_box(
                            observed.object_id, observed.size, obstacle.pose.frame_id,
                            np.asarray(observed.pose),
                        )
                        replacement.name = f"observed:{observed.object_id}"
                        replacement.pose.ts = observed.timestamp
                        if replacement.name == obstacle.name:
                            self._world_monitor.update_obstacle(replacement)
                        elif replacement.name not in names and self._world_monitor.add_obstacle(replacement):
                            names.add(replacement.name)
                            if self._world_monitor.remove_obstacle(obstacle.name):
                                names.discard(obstacle.name)
                            elif self._world_monitor.remove_obstacle(replacement.name):
                                names.discard(replacement.name)

    def reset_recovery_ready(self) -> bool:
        return self._reset_attachment.ar_spatial_quiescent()

    def reset_recovery_evidence(self) -> tuple[int, ...]:
        return self._released_footprint_evidence.recovery_scene_evidence()

    def _recover_open_pickup_contact(self, context: TaskContext) -> None:
        """Transfer only confirmed finger contact from the interrupted pickup."""
        pickup = self._pickup_contact
        runtime = self._runtime
        if pickup is None or runtime._retreat_contact is not None or self._adapter.payload is not None:
            return
        previous, geometry = pickup
        if previous.group_id != context.group_id:
            return
        jaw = runtime.fresh_gripper(context.group_id)
        if jaw is None or jaw[1] is None or jaw[1] < RESET_OPEN_MIN:
            return
        model, fingers = split_finger_sweeps(self.config.model)
        if model is not self.config.model or not fingers:
            return
        original = self._adapter.scene_snapshot()
        joints = runtime.fresh(context.group_id).joints
        start = dict(zip(joints.name, joints.position, strict=True))
        worker = self._adapter._get_worker(advisory=False)
        if worker.call("check_configuration", joints, scene=original):
            self._pickup_contact = None
            return
        try:
            scoped = retreat_contact_scene(original, geometry.name, fingers, expected=geometry)
        except ValueError:
            return
        if not worker.call("check_configuration", joints, scene=scoped):
            return
        with runtime.lock:
            context = runtime.task_read(context, "task_context", {})
            latest = runtime.fresh(context.group_id).joints
            measured = dict(zip(latest.name, latest.position, strict=True))
            stable = measured.keys() == start.keys() and all(
                abs(measured[name] - angle) <= .005 for name, angle in start.items()
            )
            if (runtime._retreat_contact is None and original == self._adapter.scene_snapshot()
                    and stable and self._pickup_contact is pickup):
                runtime._retreat_contact = ReleasedContact(context, geometry, fingers)
                self._pickup_contact = None

    def _withdraw_commanded_reset_contact(self, context: TaskContext, obstacle: str) -> None:
        gateway = WorkflowGateway(self, context, None)
        if gateway.read("full_scene_clear_at_feedback"):
            return
        samples = self.measured_group_samples(context.group_id, time.time() - self._runtime.config.feedback_max_age_s)
        reached = samples[-1][1] if samples else None
        if reached is None or reached.frame_id != "world":
            raise ManipulationError("stale_feedback", "Fresh TCP pose unavailable for withdrawal")
        offset = Vector3(0, 0, self.config.reset_withdrawal_m)
        blocker = "No checked separation from the released object"
        for shift in (reached.orientation.rotate_vector(offset), offset):
            candidate = PoseStamped(
                frame_id=reached.frame_id, position=reached.position + shift, orientation=reached.orientation,
            )
            try:
                target = self.ar_check_release_exit(context, obstacle, candidate, reached, home_only=True)
            except (LookupError, RemoteError, RuntimeError, ValueError) as error:
                blocker = str(error)
                continue
            for extension in (False, True):
                result = gateway.move_to_contact(
                    extend_released_retreat(target) if extension else target,
                    context.group_id, retreat_obstacle=obstacle, retreat_extension=extension,
                )
                if not result.success:
                    raise ManipulationError("release_exit_blocked", result.message)
                if gateway.read("full_scene_clear_at_feedback"):
                    return
            raise ManipulationError("release_exit_blocked", "Withdrawal is not clear in the full scene")
        raise ManipulationError("release_exit_blocked", blocker)

    def prepare_commanded_zero(
        self, client_id: str, group: str, control_epoch: str | None,
        reset: Callable[[], dict[str, Any]], *, speed_scale: float,
    ) -> dict[str, Any]:
        """Open through the native recovery reservation before consulting the application."""
        runtime = self._runtime
        context = TaskContext(
            uuid4().hex, 0, client_id, group, control_epoch or "commanded-reset",
            time.monotonic() + _RESET_RELEASE_TIMEOUT_S,
        )
        runtime.reserve_task(context)
        self._reset_release_speed = (context, speed_scale)
        try:
            cutoff = time.monotonic()
            dispatched_at = time.time()
            opened = runtime.task_command(context, "set_gripper_position", {"value": 1.0})
            if opened.get("status") != "completed":
                raise ManipulationError("gripper_open_failed", opened.get("message", "Gripper open was rejected"))
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                context = runtime.task_read(context, "task_context", {})
                jaw = runtime.fresh_gripper(group)
                if jaw is not None and jaw[0] > dispatched_at and jaw[1] is not None and RESET_OPEN_MIN <= jaw[1] <= 1:
                    break
                time.sleep(0.025)
            else:
                raise ManipulationError("gripper_open_failed", "Fresh open-jaw feedback unavailable")
            self._publish_commanded_reset_open(cutoff)
            pending = runtime.task_command(context, "confirm_pending_release", {})
            if pending.get("status") != "completed" and self._adapter.payload is not None:
                cleared = runtime.task_command(context, "set_payload", {"payload": None})
                if cleared.get("status") != "completed":
                    raise ManipulationError("payload_clear_failed", "Native payload clearance unconfirmed")
            self._recover_open_pickup_contact(context)
            obstacle = runtime.task_read(context, "released_contact", {})
            if obstacle is not None:
                self._withdraw_commanded_reset_contact(context, obstacle)
        finally:
            self._reset_release_speed = None
            runtime.retire_task(context)
        result = reset()
        if result.get("status") == "completed":
            self.require_reset_release(group)
        return result

    def _publish_commanded_reset_open(self, cutoff: float) -> None:
        def publish() -> None:
            try:
                self._reset_attachment.ar_confirm_commanded_reset_open(cutoff)
            except (LookupError, RemoteError, RuntimeError, ValueError, OSError):
                logger.warning("Could not reconcile the application attachment after Reset opening", exc_info=True)

        threading.Thread(target=publish, name="openyam-reset-attachment", daemon=True).start()

    def prepare_routine_zero(
        self, client_id: str, group: str, control_epoch: str | None,
        reset: Callable[[], dict[str, Any]], *, speed_scale: float,
    ) -> dict[str, Any]:
        """Perform the OpenYAM release under the same ownership fence as tasks."""
        self._runtime.require_owner(client_id, group)
        bench = next(item for item in self.config.obstacles if item.name == "bench")
        if not self.reset_recovery_ready():
            raise ManipulationError("reset_workflow_retiring", "Placement is still retiring")
        context = TaskContext(
            uuid4().hex, 0, client_id, group, control_epoch or "routine-reset",
            time.monotonic() + _RESET_RELEASE_TIMEOUT_S,
        )
        self._runtime.reserve_task(context)
        self._reset_release_speed = (context, speed_scale)
        try:
            held, source = self._reset_attachment.ar_reset_held_object()
            payload = self._adapter.payload
            geometry = held
            if payload is not None and (
                held is None or (held.object_id, held.attachment_revision) != (
                    payload.object_id, payload.revision,
                )
            ):
                transform = np.eye(4)
                transform[:3, :3] = Rotation.from_euler("xyz", payload.rpy).as_matrix()
                transform[:3, 3] = payload.xyz
                geometry = HeldObject(
                    payload.object_id, 0, rigid_matrix(transform), payload.size, payload.revision,
                    state="uncertain",
                )
                source = None
            if geometry is None:
                self._recover_open_pickup_contact(context)
            outcome, released_name = self._reset_workflow.prepare_supported_reset(
                context, geometry, bench, source,
            )
            if geometry is not None and outcome.metadata.get("object_release_verified") is True:
                released = next((
                    item for item in self._world_monitor.world.get_obstacles()
                    if item.name == released_name
                ), None)
                if released is not None:
                    try:
                        self._released_footprint_evidence.record_released_object(
                            geometry.object_id, (released.pose.x, released.pose.y, released.pose.z),
                            geometry.box_size, time.time(),
                        )
                    except (LookupError, RemoteError, RuntimeError, ValueError, OSError):
                        logger.warning("Could not register the supported set-down observation", exc_info=True)
            if held is not None and (outcome.success or outcome.metadata.get("released_at_support")):
                self._reset_attachment.ar_record_reset_release(held)
            if not outcome.success:
                raise ManipulationError("supported_release_blocked", outcome.message)
        finally:
            self._reset_release_speed = None
            self._runtime.retire_task(context)
        result = reset()
        if result.get("status") == "completed" and not result.get("quiescent"):
            self.require_reset_release(group)
        return result

    def _placement_rest(self, group: str) -> JointState:
        state = self._adapter.get_state().groups.get(group)
        target = None if state is None else (
            state.joint_presets.get("ready") or state.joint_presets.get("home")
        )
        if target is None:
            raise ValueError("Configured placement return pose is unavailable")
        return target

    @rpc
    def ar_check_release_exit(
        self, context: TaskContext, obstacle: Obstacle | str, target: PoseStamped,
        release_pose: PoseStamped, *, home_only: bool = False, prepare: bool = False,
    ) -> PoseStamped:
        runtime = self._runtime
        runtime.task_read(context, "task_context", {})
        feedback = runtime.fresh(context.group_id).joints
        start = dict(zip(feedback.name, feedback.position, strict=True))
        scene = self._adapter.scene_snapshot()
        if isinstance(obstacle, str):
            if prepare:
                raise ValueError("The gripper has already released this object")
            name = obstacle
            obstacle = next((
                item for item in self._world_monitor.world.get_obstacles() if item.name == name
            ), None)
            if obstacle is None:
                raise ValueError(f"Released object proxy {name} is unavailable")
        checked: tuple[PlanResult, JointState, bytes] | None = None

        def retain(plan: PlanResult, start: JointState, planning_scene: bytes) -> None:
            nonlocal checked
            checked = plan, start, planning_scene

        rest = runtime.zero.target(context.group_id) if home_only else self._placement_rest(context.group_id)
        recovery = self._reset_release_speed if home_only else None
        speed_scale = (
            recovery[1] if recovery is not None and recovery[0].identity == context.identity
            else getattr(runtime.config, "default_speed_scale", 1.0)
        )
        checked_rest: tuple[PlanResult, JointState, bytes] | None = None

        def retain_return(plan: PlanResult, start: JointState, planning_scene: bytes) -> None:
            nonlocal checked_rest
            checked_rest = plan, start, planning_scene

        goal, _, _ = plan_release_exit(
            self._adapter._get_worker(advisory=False), self.config.model,
            feedback, context.group_id, obstacle, target, scene,
            release_pose=release_pose, rest=rest, retain=retain,
            retain_return=retain_return, return_speed_scale=speed_scale,
        )
        with runtime.lock:
            context = runtime.task_read(context, "task_context", {})
            if scene != self._adapter.scene_snapshot():
                raise ValueError("Planning scene changed during release verification")
            latest = runtime.fresh(context.group_id).joints
            measured = dict(zip(latest.name, latest.position, strict=True))
            if measured.keys() != start.keys() or any(
                not math.isfinite(measured[name] - angle) or abs(measured[name] - angle) > RELEASE_START_TOLERANCE_RAD
                for name, angle in start.items()
            ):
                raise ValueError("Arm moved during release verification")
            if prepare:
                result = runtime.task_command(
                    context, "prepare_payload_release", {"obstacle": obstacle, "release_start": start},
                )
                if result.get("status") != "completed":
                    raise ValueError("Native release intent was not recorded")
            if checked is None:
                raise RuntimeError("Withdrawal planner did not provide checked evidence")
            self._checked_withdrawal = CheckedWithdrawal(context, obstacle.name, goal, checked)
            self._checked_rest = (
                None if checked_rest is None else CheckedRest(context, rest, speed_scale, checked_rest)
            )
        return goal

    def _retire_observed_source(self, context: TaskContext, after: float) -> None:
        pickup = self._pickup_contact
        payload = self._adapter.payload
        if pickup is None or pickup[0].identity != context.identity or payload is None:
            return
        obstacle = pickup[1]
        if obstacle.name != f"observed:{payload.object_id}":
            return
        x, y, z = obstacle.dimensions
        if not self._released_footprint_evidence.source_support_clear(
            rigid_matrix(pose_matrix(obstacle.pose)), (x, y, z), 0.0,
            full_coverage_after=max(after, obstacle.pose.ts),
        ):
            return
        runtime = self._runtime
        with runtime.lock, self._adapter.scene_update_lock:
            runtime.task_read(context, "task_context", {})
            if self._adapter.payload is not payload:
                return
            current = self._world_monitor.world.get_obstacles()
            if any(item == obstacle and item.pose.ts == obstacle.pose.ts for item in current):
                if self._world_monitor.remove_obstacle(obstacle.name):
                    self._pickup_contact = None

    @rpc
    def ar_task_command(self, context: TaskContext, action: str, body: dict[str, Any]) -> Any:
        if action == "retire_observed_source":
            self._retire_observed_source(context, body["after_ts"])
            return {"status": "completed"}
        if action in {"plan_grasp_transit", "plan_absolute_cartesian"}:
            pickup = self._pickup_contact
            if (pickup is not None and pickup[0].identity == context.identity
                    and self._adapter.payload is None):
                return self._runtime.task_command(context, action, body, pickup_geometry=pickup[1])
        if action == "plan_to_joints":
            runtime = self._runtime
            with runtime.lock:
                rest = self._checked_rest
                if rest is not None and rest.context.identity == context.identity:
                    self._checked_rest = None
                else:
                    rest = None
            if rest is not None and (
                body.get("joints") == dict(zip(rest.target.name, rest.target.position, strict=True))
                and body.get("speed_scale", getattr(runtime.config, "default_speed_scale", 1.0)) == rest.speed_scale
            ):
                return runtime.task_command(context, action, body, checked_transit=lambda: rest.evidence)
        if action != "plan_retreat_after_release" or body.get("retreat_extension"):
            return super().ar_task_command(context, action, body)
        runtime = self._runtime
        with runtime.lock:
            checked = self._checked_withdrawal
            if checked is not None and checked.context.identity == context.identity:
                self._checked_withdrawal = None
            else:
                checked = None
        if (
            checked is None or checked.obstacle != body.get("obstacle")
            or checked.target.position.to_list() != body.get("position")
            or checked.target.orientation.to_list() != body.get("orientation")
        ):
            return super().ar_task_command(context, action, body)
        return runtime.task_command(context, action, body, checked_transit=lambda: checked.evidence)

    @rpc
    def ar_preview_placement(
        self, group: str, paths: list[PlacementPath], *, fast_pregrasp: bool = False,
    ) -> dict[str, Any]:
        return preview_placement_path(
            self._adapter, group, paths, fast_pregrasp=fast_pregrasp,
            rest=self._placement_rest(group) if any(path.place is not None for path in paths) else None,
        )

    @rpc
    def ar_check_pick_from_contact(self, group: str, path: PlacementPath) -> None:
        if not path.starts_at_contact:
            raise ValueError("A measured contact path is required")
        preview_placement_path(
            self._adapter, group, [path],
            rest=self._placement_rest(group) if path.place is not None else None,
        )

    @rpc
    def ar_prepare_pick_transit(self, context: Any, path: PlacementPath) -> dict[str, Any]:
        if path.pregrasp is None or path.grasp is None or path.attachment_revision is not None:
            raise ValueError("Pickup transit requires an unladen grasp candidate")

        source = pose_matrix(path.grasp) @ path.tcp_from_object
        observed = next((
            item for item in self._world_monitor.world.get_obstacles()
            if item.name == f"observed:{path.object_id}"
        ), None)
        if observed is not None and np.linalg.norm(
            source[:3, 3] - np.asarray(observed.pose.position.to_list())
        ) > .035:
            raise ValueError("Selected pickup geometry changed")
        self._pickup_contact = None

        offered_pickup_id = None
        offered_joined = False

        def checked_transit():
            checked = None

            def retain(plan, feedback, scene, joined):
                nonlocal checked, offered_pickup_id, offered_joined
                checked = plan, feedback, scene
                offered_pickup_id = plan.plan.plan_id
                offered_joined = joined

            # An advisory plan uses the native module's default speed. Always
            # compare the resulting start and scene in the execution owner.
            preview_placement_path(
                self._adapter, context.group_id, [path], retain_pickup=retain,
                rest=self._placement_rest(context.group_id) if path.place is not None else None,
            )
            return checked

        def wire(pose):
            return {"position": pose.position.to_list(), "orientation": pose.orientation.to_list()}

        result = dict(self._runtime.task_command(
            context, "plan_grasp_transit",
            {"pregrasp": wire(path.pregrasp), "grasp": wire(path.grasp)},
            checked_transit=checked_transit, pickup_geometry=observed,
        ))
        if observed is not None:
            self._pickup_contact = context, observed
        reused = offered_pickup_id is not None and result.get("plan_id") == offered_pickup_id
        result["_pickup_path_reused"] = reused
        result["_pickup_contact_joined"] = reused and offered_joined
        return result


def make_openyam_ar_grasp_agent(config: OpenYamWorkspaceConfig) -> Blueprint:
    worker_configuration: dict[str, Any] = config.approach_planning.model_dump()
    worker = PlanningWorkerSpec(
        module_class="openyam_coordinator_agentic.checked_motion:CheckedPlanningModule",
        configuration=worker_configuration,
        execution_payload_overlay=True,
    )
    asset_model = make_ar_openyam_model().model
    # The GLB stores link-local mesh geometry. Its existing signature identifies
    # that asset, while the descriptor revision identifies calibrated kinematics.
    asset_signature = describe_model(asset_model.load().xml, None)["visual_signature"]
    stack = make_openyam_grasp_graspgenx(
        config,
        include_skills=False,
        coordinator_cls=TaskOpenYamCoordinator,
        manipulation_cls=ARCheckedManipulationModule,
        workflow_cls=TaskBoundPickAndPlaceModule,
        following=True,
        manipulation_options={
            "planning_worker_spec": worker,
            "display_model": config.calibrated_joint_origins(asset_model),
            "model_visual_profile": "openyam",
            "model_asset_url": "/models/openyam.glb",
            "model_asset_signature": asset_signature,
            "gripper_joint_names": [OPENYAM_GRIPPER_JOINT],
            "joint_arrival_tolerance_rad": 0.05,
            "ready_joints": config.ready_joints,
            "reset_withdrawal_m": config.grasp_execution.pregrasp_offset,
        },
    ).remappings([(ARCheckedManipulationModule, "gripper_feedback_joint_state", "joint_state")])
    return autoconnect(
        stack,
        ManipulationIntentModule.blueprint(),
        SpatialScanModule.blueprint(),
        bench_ar(config, agent=True),
        McpServer.blueprint(),
        ARTaskGuardedAgent.blueprint(
            model=os.environ.get("OPENYAM_LLM_MODEL", AgentConfig().model),
            system_prompt=(
                "Direct requests to reset the arm to the WebXR Reset control. For requests "
                "to stop the arm or open or close the gripper, call ar_arm_command. "
                "For requested horizontal displacement, use scan_manipulation_scene to get "
                "the object instance and preview_object_displacement to check the destination. "
                "The preview is advisory. "
                "Execute accepted spatial_task references with execute_manipulation_task(task_id). "
                "The immutable reference owns the object and full destination pose. Never invent "
                "a destination, substitute an object, or retry a terminal failed task. Report the "
                "measured outcome. A new user attempt needs a newly staged target revision."
            ),
        ),
    ).global_config(n_workers=10)


openyam_ar_intent_agentic = make_openyam_ar_grasp_agent(load_workspace_config())
