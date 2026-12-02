from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace
import inspect
import logging
import pickle
import threading
import time
from typing import TYPE_CHECKING, Any, cast

from dimos.ar.manipulation.payload import retreat_contact_scene
from dimos.ar.manipulation.planner_worker import PlanningWorker
from dimos.ar.manipulation.protocol import (
    ExecutionNotStartedError,
    ManipulationError,
    spatial_error_code,
)
from dimos.control.tasks.pose_target_ik import PinkPoseTargetSolver, PoseTargetIKTaskConfig
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSnapshot,
    OperationStatus,
    PlanningGroupInfo,
    PlanningGroupState,
    PlanResult,
)
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.manipulation.visualization.operator import TargetEvaluationResult
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState

logger = logging.getLogger(__name__)


def _scene_difference(before: bytes, after: bytes) -> dict[str, Any]:
    """Describe why checked evidence cannot be reused without changing its checks."""
    try:
        old_obstacles, old_payload = pickle.loads(before)
        new_obstacles, new_payload = pickle.loads(after)
        old = {item.name: pickle.dumps(item, protocol=5) for item in old_obstacles}
        new = {item.name: pickle.dumps(item, protocol=5) for item in new_obstacles}
        return {
            "added": sorted(new.keys() - old.keys()),
            "removed": sorted(old.keys() - new.keys()),
            "changed": sorted(name for name in old.keys() & new.keys() if old[name] != new[name]),
            "payload_changed": pickle.dumps(old_payload, protocol=5) != pickle.dumps(new_payload, protocol=5),
        }
    except Exception:  # noqa: BLE001 - diagnostics must never alter planning
        # Diagnostics must not change planning or recovery behavior.
        return {"unavailable": True}

if TYPE_CHECKING:
    from dimos.ar.manipulation.module import ARManipulationModuleConfig


class _QuiescedExecution:
    """Local teardown after parking already confirmed cancellation remotely.

    dimOS stops module RPC services concurrently. Its default teardown would issue
    another cancellation into a coordinator that may already have closed its RPC.
    Only a completed shutdown handshake may use this local cancellation receipt.
    """

    def __init__(self, delegate: Any) -> None:
        self._delegate = delegate

    def __getattr__(self, name: str) -> Any:
        return getattr(self._delegate, name)

    def cancel(self, *args: Any, **kwargs: Any) -> Any:
        return ExecutionResult(ExecutionStatus.NO_EXECUTION, "Shutdown motion already stopped")

    def close(self) -> None:
        self._delegate.close()


class DimOSManipulationAdapter:
    def __init__(self, module: Any) -> None:
        self.module = module
        self.config: ARManipulationModuleConfig = module.config
        self.feedback: JointState | None = None
        self.gripper_positions: dict[str, float | None] = {}
        self.gripper_measurements: dict[str, tuple[float, float | None]] = {}
        self.gripper_target: float | None = None
        self.following_status: dict[str, Any] = {}
        self.following_status_at = 0.0
        self.endpoint_status = (False, 0.0)
        self.protection: dict[str, Any] = {"state": "normal", "effective_speed_scale": 1.0}
        self._feedback_lock = threading.Lock()
        self._protection_lock = threading.Lock()
        self._feedback_fk: Any = None
        self.worker: PlanningWorker | None = None
        self.evaluation_worker: PlanningWorker | None = None
        self._workers_lock = threading.Lock()
        self._workers_closed = False
        self._execution_overlay_failed = False
        self._worker_builds: dict[bool, threading.Event] = {}
        self._planning_generation = 0
        self._plan_scene: bytes | None = None
        self._adopted_start: tuple[str, dict[str, float]] | None = None
        self.payload: Any = None

    def prepare_feedback(self) -> None:
        try:
            self._get_worker(advisory=False)
            self._get_worker(advisory=True)
        except BaseException:
            self.close_workers()
            raise
        model = self.config.model
        frames = tuple(g.tip_link for g in model.planning_groups if g.tip_link)
        self._feedback_fk = PinkPoseTargetSolver(
            PoseTargetIKTaskConfig(
                joint_names=tuple(model.joint_names),
                robot_model=model,
                target_frames=frames,
            )
        )
        # Warm the separate FK context before the runtime accepts clients.
        self._feedback_fk.frame_poses(
            JointState(
                name=list(model.joint_names),
                position=list(model.home_joints or [0.0] * len(model.joint_names)),
            ),
            frames,
        )

    def require_workers_open(self) -> None:
        with self._workers_lock:
            if self._workers_closed:
                raise RuntimeError("Manipulation planning workers are closed; restart the process")

    def _get_worker(self, *, advisory: bool) -> PlanningWorker:
        while True:
            with self._workers_lock:
                if self._workers_closed:
                    raise RuntimeError("Planning workers are closed")
                worker = self.evaluation_worker if advisory else self.worker
                if worker is not None and not worker.closed:
                    return worker
                if not advisory and worker is not None and worker.payload_overlay_failed is True:
                    self._execution_overlay_failed = True
                pending = self._worker_builds.get(advisory)
                if pending is None:
                    pending = threading.Event()
                    self._worker_builds[advisory] = pending
                    break
            pending.wait()
        replacement: PlanningWorker | None = None
        try:
            # Payload is selected from the authoritative scene for each request.
            config = self.config.model_copy(deep=True) if advisory else self.config
            if not advisory and self._execution_overlay_failed:
                # The failed request stays retired. A new request gets a clean
                # baked world and supplies its own scene and joint feedback.
                spec = config.planning_worker_spec
                if spec is not None:
                    config = config.model_copy(update={
                        "planning_worker_spec": replace(spec, execution_payload_overlay=False),
                    })
            replacement = PlanningWorker(config, advisory=advisory)
            with self._workers_lock:
                if not self._workers_closed:
                    if advisory:
                        self.evaluation_worker = replacement
                    else:
                        self.worker = replacement
                    return replacement
            replacement.close()
            raise RuntimeError("Planning workers closed during startup")
        finally:
            with self._workers_lock:
                if self._worker_builds.get(advisory) is pending:
                    self._worker_builds.pop(advisory)
                pending.set()

    def interrupt_execution_planning(self) -> None:
        """Wake a retired execution planner without closing future planning."""
        with self._workers_lock:
            worker = self.worker
            if worker is None or worker.closed or not worker.lock.locked():
                return
            self._planning_generation += 1
        worker.close()

    def close_workers(self) -> None:
        with self._workers_lock:
            if self._workers_closed:
                return
            self._workers_closed = True
            self._planning_generation += 1
            workers = (self.worker, self.evaluation_worker)
            self.worker = self.evaluation_worker = None
            for pending in self._worker_builds.values():
                pending.set()
            self._worker_builds.clear()
        for worker in workers:
            if worker is not None:
                worker.close()

    def refresh_auxiliary(self) -> None:
        with self._protection_lock:
            self.protection = self.module._control_coordinator.protection_status()
        self.following_status = {
            group: self.task_invoke(task, "get_tracking_status")
            for group, task in self.config.following_tasks.items()
        }
        self.following_status_at = time.monotonic()
        self.module._refresh_execution_status()
        observed_at = time.monotonic()
        self.endpoint_status = (
            bool(self.task_invoke("joint_trajectory", "get_endpoint_status").get("holding_endpoint")),
            observed_at,
        )
        self.gripper_measurements = {
            group.id: self.module._get_group_gripper_measurement(group)
            for group in self.module._world_monitor.planning_groups.list()
        }
        self.gripper_positions = {
            group: value for group, (_, value) in self.gripper_measurements.items()
        }

    @staticmethod
    def check_compatibility() -> None:
        if "plan_id" not in inspect.signature(
            ManipulationModule.execute
        ).parameters or not callable(getattr(ManipulationModule, "inverse_kinematics", None)):
            raise RuntimeError("AR manipulation requires execute-by-plan-ID and nonmoving IK")

    def configure_rpc(self) -> None:
        backend = getattr(self.module._control_coordinator, "rpc", None)
        if backend is not None and isinstance(getattr(backend, "rpc_timeouts", None), dict):
            for method in (
                "task_invoke",
                "set_estop",
                "get_joint_positions",
                "protection_status",
                "protection_resume",
            ):
                backend.rpc_timeouts[method] = 0.5

    @property
    def ready(self) -> bool:
        return hasattr(self.module, "_execution_manager") and self.module._world_monitor is not None

    def get_state(self) -> ManipulationSnapshot:
        # Never enter the planning world or call the coordinator while publishing
        # observations. Full IK holds the planning world's lock for whole solves.
        feedback = self.feedback
        groups = self.list_planning_groups()
        frames = tuple(g.tip_frame for g in groups if g.tip_frame)
        with self._feedback_lock:
            poses = self._feedback_fk.frame_poses(feedback, frames) if feedback else {}
        values = dict(zip(feedback.name, feedback.position, strict=True)) if feedback else {}
        velocities = (
            dict(zip(feedback.name, feedback.velocity, strict=True))
            if feedback and getattr(feedback, "velocity", None)
            else {}
        )
        return ManipulationSnapshot(
            timestamp=time.time(),
            operation_status=OperationStatus[self.module._state.name],
            error=self.module._error_message or None,
            has_pending_plan=self.module.has_planned_path(),
            execution_status=self.module._execution_manager.status,
            groups={
                g.id: PlanningGroupState(
                    joints=JointState(
                        ts=feedback.ts,
                        name=list(g.joint_names),
                        position=[values[n] for n in g.joint_names],
                        velocity=[velocities.get(n, 0.0) for n in g.joint_names]
                        if getattr(feedback, "velocity", None)
                        else [],
                    )
                    if feedback
                    else None,
                    end_effector_pose=poses.get(g.tip_frame),
                    gripper_position=self.gripper_positions.get(g.id),
                    joint_presets=self.module._group_joint_presets(g),
                )
                for g in groups
            },
        )

    def evaluate(self, group: str, pose: PoseStamped) -> TargetEvaluationResult:
        try:
            worker = self._get_worker(advisory=True)
            result = worker.call(
                "evaluate",
                self.feedback,
                group,
                pose,
                seed_context=self._planning_generation,
                scene=self.scene_snapshot(),
            )
            if not isinstance(result, TargetEvaluationResult):
                raise TypeError("Planning worker returned an invalid evaluation result")
            if self._workers_closed:
                raise RuntimeError("Planning workers are closed")
            return result
        except Exception as exc:
            code = self.error_code(str(exc))
            if code in {"ik_failed", "joint_limit", "collision"}:
                joint = getattr(exc, "joint_name", None)
                raise ManipulationError(
                    code, str(exc), [joint] if isinstance(joint, str) else None
                ) from exc
            raise

    def task_invoke(self, task: str, method: str, args: dict[str, Any] | None = None) -> Any:
        if args is None:
            return self.module._control_coordinator.task_invoke(task, method)
        return self.module._control_coordinator.task_invoke(task, method, args)

    def set_estop(self, value: bool) -> bool:
        if value:
            self.gripper_target = None
        return bool(self.module._control_coordinator.set_estop(value))

    def quiesce(self) -> None:
        self.module._execution_manager.close()

    def prepare_teardown(self) -> None:
        self.module._execution_manager = _QuiescedExecution(self.module._execution_manager)

    def clear_planned_path(self) -> None:
        self._planning_generation += 1
        self._adopted_start = None
        self.module.clear_planned_path()

    def set_gripper_position(self, value: float, *, planning_group: str) -> CommandResult:
        result = self.module.set_gripper_position(value, planning_group=planning_group)
        if result.succeeded:
            self.gripper_target = value
        return cast("CommandResult", result)

    def cancel(self) -> ExecutionResult:
        self._planning_generation += 1
        return cast("ExecutionResult", self.module.cancel())

    def reset(self) -> CommandResult:
        with self._protection_lock:
            if not self.module._control_coordinator.protection_resume():
                raise ManipulationError(
                    "protection",
                    "Arm protection has not recovered; reconnect after a hardware fault",
                )
            # Publish recovery before runtime clears its stopped flag. Serialize
            # with polling so an older paused response cannot relatch the stop.
            self.protection = self.module._control_coordinator.protection_status()
        # dimOS main returns to IDLE on a confirmed cancel. Its EXECUTING state
        # stays latched for uncertain outcomes, including a cancellation timeout.
        stopped = self.cancel()
        confirmed = stopped.status in {
            ExecutionStatus.IDLE,
            ExecutionStatus.NO_EXECUTION,
            ExecutionStatus.COMPLETED,
            ExecutionStatus.ABORTED,
        }
        status = CommandStatus.SUCCEEDED if confirmed else CommandStatus.FAILED
        return CommandResult(status, stopped.message)

    def execute(self, *, blocking: bool, plan_id: str) -> ExecutionResult:
        if self._plan_scene is None or self._plan_scene != self.scene_snapshot():
            self.clear_planned_path()
            raise ExecutionNotStartedError(
                "retired", "Planning scene changed; request a new checked plan"
            )
        adopted = self._adopted_start
        if adopted is not None and adopted[0] == plan_id:
            with self.module._command_lock:
                if self._plan_scene != self.scene_snapshot():
                    self.clear_planned_path()
                    raise ExecutionNotStartedError(
                        "retired", "Planning scene changed; request a new checked plan"
                    )
                if not blocking:
                    return cast("ExecutionResult", self.module.execute(blocking=False, plan_id=plan_id))
        return cast("ExecutionResult", self.module.execute(blocking=blocking, plan_id=plan_id))

    def replace_payload(self, payload: Any) -> None:
        with self.module._command_lock:
            self.payload = payload
            self._planning_generation += 1
            self.module.clear_planned_path()

    def scene_snapshot(self) -> bytes:
        return pickle.dumps(
            (self.module._world_monitor.world.get_obstacles(), self.payload), protocol=5
        )

    def plan_to_poses(self, poses: dict[str, PoseStamped], *, speed_scale: float) -> PlanResult:
        try:
            result = self._plan("plan_to_poses", poses, speed_scale=speed_scale)
        except Exception as exc:
            code = self.error_code(str(exc))
            if code in {"ik_failed", "joint_limit", "collision"}:
                raise ManipulationError(code, str(exc)) from exc
            raise
        if not result.succeeded:
            raise ManipulationError(self.error_code(result.message), result.message)
        return result

    def endpoint_pose(self, group: str, joints: dict[str, float]) -> PoseStamped:
        if self.feedback is None:
            raise ManipulationError(
                "stale_feedback", "Cannot project an endpoint without model state"
            )
        values = dict(zip(self.feedback.name, self.feedback.position, strict=True))
        values.update(joints)
        state = JointState(name=list(values), position=list(values.values()))
        return cast("PoseStamped", self.module._world_monitor.get_group_ee_pose(group, state))

    def plan_to_joints(self, joints: dict[str, JointState], *, speed_scale: float) -> PlanResult:
        return self._plan("plan_to_joints", joints, speed_scale=speed_scale)

    def _plan(
        self,
        action: str,
        targets: Any,
        *,
        retreat_contact: tuple[str, tuple[str, ...]] | None = None,
        retreat_geometry: Obstacle | None = None,
        checked_transit: Callable[[], tuple[PlanResult, JointState, bytes] | None] | None = None,
        **kwargs: Any,
    ) -> PlanResult:
        generation = self._planning_generation
        worker = self._get_worker(advisory=False)
        with self.module._command_lock:
            if self._workers_closed or generation != self._planning_generation:
                raise ManipulationError("retired", "Planning request retired")
            scene = self.scene_snapshot()
            planning_scene = (
                retreat_contact_scene(scene, *retreat_contact, expected=retreat_geometry)
                if retreat_contact else scene
            )
            epoch = self.module._begin(OperationStatus.PLANNING)
        if epoch is None:
            raise ManipulationError("busy", "The native planner cannot accept another request")
        try:
            checked = checked_transit() if checked_transit is not None else None
            if checked is not None:
                result, sample, checked_scene = checked
                if checked_scene != planning_scene:
                    logger.info(
                        "Checked trajectory scene changed before adoption: action=%s details=%s",
                        action, _scene_difference(checked_scene, planning_scene),
                    )
                with self.module._command_lock, self._feedback_lock:
                    start = dict(zip(sample.name, sample.position, strict=True))
                    trajectory = result.plan.trajectory if result.plan is not None else None
                    if (
                        checked_scene == planning_scene
                        and result.succeeded and result.plan is not None and trajectory is not None
                        and trajectory.points
                    ):
                        self._store_plan(epoch, generation, scene, result)
                        self._adopted_start = result.plan.plan_id, start
                        return result
            result = worker.call(action, self.feedback, targets, scene=planning_scene, **kwargs)
            with self.module._command_lock:
                self._store_plan(epoch, generation, scene, result)
        except Exception as exc:
            self.module._finish(epoch, message=str(exc))
            raise
        return result

    def _store_plan(self, epoch: int, generation: int, scene: bytes, result: PlanResult) -> None:
        if not isinstance(result, PlanResult):
            raise TypeError("Planning worker returned an invalid plan result")
        if (
            self._workers_closed
            or generation != self._planning_generation
            or scene != self.scene_snapshot()
            or not self.module._finish(
                epoch,
                message="" if result.succeeded else result.message,
                plan=result.plan if result.succeeded else None,
            )
        ):
            raise ManipulationError("retired", "Planning result retired")
        self._adopted_start = None
        if result.succeeded:
            self._plan_scene = scene

    def list_planning_groups(self) -> tuple[PlanningGroupInfo, ...]:
        return cast("tuple[PlanningGroupInfo, ...]", self.module.list_planning_groups())

    @staticmethod
    def evaluation_code(evaluation: TargetEvaluationResult) -> str:
        return DimOSManipulationAdapter.error_code(evaluation.message, default="ik_failed")

    @staticmethod
    def error_code(message: str | None, default: str = "rejected") -> str:
        return spatial_error_code(message, default)
