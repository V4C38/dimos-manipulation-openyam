"""Task-only pick/place engine and native runtime facade.

The engine has no agent movement skills. Every plan, execution and jaw effect
passes through the fork's task reservation and final dispatch fence.
"""

from __future__ import annotations

from dataclasses import replace
import time
from typing import Any, Protocol

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    PlanResult,
    PlanStatus,
)
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.spec.utils import Spec
from openyam_coordinator_agentic.intent_module import TaskRuntimeSpec
from openyam_coordinator_agentic.manipulation_intent import (
    AcceptedIntent,
    HeldObject,
    TaskManipulationGateway,
    rigid_matrix,
)
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.pick_and_place_module import OpenYamPickAndPlaceModule


class TaskPresentationSpec(Spec, Protocol):
    def ar_present_retained_plan(
        self, task_id: str, plan: dict[str, Any], references: dict[str, Any] | None = None
    ) -> bool: ...
    def ar_record_held_object(self, task_id: str, held: HeldObject | None) -> None: ...
    def ar_publish_observed_scene(self) -> None: ...


def pose_matrix(pose: PoseStamped) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(pose.orientation.to_list()).as_matrix()
    result[:3, 3] = pose.position.to_list()
    return result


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
        if self._plan is None:
            return ExecutionResult(ExecutionStatus.NO_PLAN, "No task plan retained")
        plan = self._plan
        self._plan = None
        try:
            if not self.presentation.ar_present_retained_plan(self.context.task_id, plan):
                return ExecutionResult(ExecutionStatus.ABORTED, "Exact preview did not complete")
            self.command("execute_retained_plan", plan_id=plan["plan_id"])
            if not blocking:
                return ExecutionResult(ExecutionStatus.ACCEPTED)
            while self.current():
                status = self.read("operation_status")
                if status["execution"] == "completed":
                    return ExecutionResult(ExecutionStatus.COMPLETED)
                if status["execution"] in {"aborted", "failed", "fault", "uncertain", "timed_out"}:
                    return ExecutionResult(
                        ExecutionStatus.ABORTED, status.get("message") or "Stopped"
                    )
                time.sleep(0.025)
            return ExecutionResult(ExecutionStatus.ABORTED, "Task retired during motion")
        except Exception as exc:
            return ExecutionResult(ExecutionStatus.ABORTED, str(exc))

    def move_to_contact(self, target: PoseStamped, group: str) -> WorkflowOutcome:
        if group != self.context.group_id:
            return WorkflowOutcome.fail("INVALID_TARGET", "task group cannot be substituted")
        plan = self._plan_result("plan_absolute_cartesian", self._wire(target))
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
        advisory = self.read(
            "check_grasp_path", pregrasp=pregrasp, grasp=grasp, planning_group=group
        )
        if not advisory.success:
            return advisory
        # Only the final transit is retained and previewed. Insertion is newly
        # materialized from measured feedback after transit arrival.
        plan = self.plan_to_poses({group: pregrasp})
        if not plan.succeeded:
            return WorkflowOutcome.fail("PLANNING_FAILED", plan.message)
        return WorkflowOutcome.ok("Grasp transit retained", plan_id=self._plan["plan_id"])

    def execute_grasp_transit(self, plan_id: str, group: str) -> WorkflowOutcome:
        if self._plan is None or self._plan["plan_id"] != plan_id or group != self.context.group_id:
            return WorkflowOutcome.fail("STALE_PLAN", "Grasp transit was replaced")
        result = self.execute()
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
    ):
        # Capture evidence immediately before a closure RPC. If transport loses
        # its reply after dispatch, the object must survive as uncertain.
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
            return super()._command_and_settle(position, planning_group, arrival_tolerance)
        except Exception:
            if closing and measured is not None:
                self._held_context = replace(
                    HeldObject.after_closure(self._accepted_intent, pose_matrix(measured), 1),
                    state="uncertain",
                )
                self._holding_object = True
                self._record_uncertain()
            raise

    def _close_stationary_and_verify(self, group: str, contact_pose: PoseStamped):
        if not self._manipulation.current():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before closure")
        failure = super()._close_stationary_and_verify(group, contact_pose)
        if failure is None:
            state = self._manipulation.get_state().groups[group]
            if state.end_effector_pose is None:
                raise RuntimeError("No measured TCP after verified closure")
            previous_revision = (
                0 if self._held_context is None else self._held_context.attachment_revision
            )
            self._held_context = HeldObject.after_closure(
                self._accepted_intent, pose_matrix(state.end_effector_pose), previous_revision + 1
            )
            # Persist before lift, so interruption cannot erase a verified hold.
            self._task_presentation.ar_record_held_object(
                self._accepted_intent.task_id, self._held_context
            )
            self._attach_payload(group)
            self._scene.forget(self._accepted_intent.object_id)
            self._task_presentation.ar_publish_observed_scene()
        elif (
            failure.error_code == "GRASP_VERIFICATION_FAILED"
            and "nothing in the jaws" in failure.message
        ):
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

    def _attach_payload(self, group: str) -> None:
        from dimos.ar.manipulation.payload import PayloadBox

        held = self._held_context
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
        self._manipulation.command("set_payload", payload=payload)

    def _record_uncertain(self) -> None:
        if self._held_context is not None:
            self._held_context = replace(self._held_context, state="uncertain")
            self._task_presentation.ar_record_held_object(
                self._accepted_intent.task_id, self._held_context
            )
            self._scene.set_object_state(self._accepted_intent.object_id, "uncertain")
            self._task_presentation.ar_publish_observed_scene()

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
                self._holding_object = False
                result = self.pick_workflow(intent.object_id, intent.group_id)
                if not result.success:
                    if self._holding_object:
                        self._record_uncertain()
                    return result, self._held_context
            elif held.object_id != intent.object_id or held.state != "held":
                return WorkflowOutcome.fail("HOLD_UNCERTAIN", "Resolve held context first"), held
            else:
                self._holding_object = True
                self._attach_payload(intent.group_id)
            if self._held_context is None:
                return WorkflowOutcome.fail(
                    "NO_PAYLOAD", "Verified closure context unavailable"
                ), None
            place = matrix_pose(
                self._held_context.placement_tcp(intent), self.config.planning_frame
            )
            preplace = self._offset_pose(place, self.config.pregrasp_offset)
            failure = self._move(preplace, intent.group_id) or self._servo(
                preplace, place, intent.group_id
            )
            if failure is not None:
                return failure, self._held_context
            if failure := self._await_pose(place, intent.group_id, position_tolerance_m=0.002):
                return failure, self._held_context
            if failure := self._open_gripper(intent.group_id, "at exact object target"):
                self._record_uncertain()
                return failure, self._held_context
            # Only acknowledged measured release clears the held proxy.
            self._manipulation.command("set_payload", payload=None)
            self._holding_object = False
            self._held_context = None
            self._scene.retire_released_object(intent.object_id)
            self._task_presentation.ar_publish_observed_scene()
            self._task_presentation.ar_record_held_object(intent.task_id, None)
            if failure := self._servo(place, preplace, intent.group_id):
                return failure, None
            return WorkflowOutcome.ok(
                "Placed at exact accepted object pose", task_id=intent.task_id
            ), None
        except Exception:
            self._record_uncertain()
            raise
