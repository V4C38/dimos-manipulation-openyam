"""OpenYAM pick/place execution with contact, clearance, and feedback checks."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from itertools import count, islice
from pathlib import Path
import time
from typing import Any, Literal

import numpy as np
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.manipulation.grasp_verification import grasp_failure, open_failure
from dimos.manipulation.grasping.grasp_gen_x.module import RigidTransform, SweepVolumeGripperConfig
from dimos.manipulation.pick_and_place_module import PickAndPlaceModule, PickAndPlaceModuleConfig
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
from dimos.utils.logging_config import setup_logger
from openyam_coordinator_agentic.checked_motion import CheckedManipulationSpec, pose_error
from openyam_coordinator_agentic.dense_scene_registration import DenseObjectSceneRegistrationModule
from openyam_coordinator_agentic.grasp_quality import (
    SHELL_PREFERRED_BITE_DEPTH_M,
    GraspQualityConfig,
    GraspQualityFilter,
    RoundShell,
    fit_round_shell,
    level_closing_axis,
    pose_matrix,
)
from openyam_coordinator_agentic.grasping.grasp_gen_x.module import BudgetedGraspGenSpec
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.placement_preview import (
    grasp_path_unreachable,
    start_pose_in_collision,
)

logger = setup_logger()
PlanningOption = tuple[int, GraspCandidate, PoseStamped, float, str]
ProposalBatch = tuple[GraspCandidateArray, dict[str, Any], Iterator[PlanningOption]]


def confirmed_empty_close(failure: WorkflowOutcome) -> bool:
    """Identify a measured empty close followed by a verified reopen."""
    return (
        failure.error_code == "GRASP_VERIFICATION_FAILED"
        and failure.metadata.get("verified_empty_close") is True
    )


class GraspExecutionConfig(PickAndPlaceModuleConfig):
    """Execution policy, independent of a particular camera or bench profile."""

    max_grasp_attempts: int = Field(default=20, gt=0)
    initial_grasp_samples: int | None = Field(default=None, ge=40, le=2000)
    yaw_policy: Literal["generated"] = "generated"
    max_pick_attempts: int = Field(default=3, ge=1)
    max_detection_attempts: int = Field(default=5, ge=1)
    max_quality_rescans: int = Field(default=1, ge=0)
    retry_frame_settle_s: float = Field(default=0.5, gt=0)
    contact_position_tolerance_m: float = Field(default=0.025, gt=0, le=0.025)
    contact_orientation_tolerance_deg: float = Field(default=8.0, gt=0, le=8.0)
    transit_position_tolerance_m: float = Field(default=0.025, gt=0, le=0.025)
    settle_timeout_s: float = Field(default=3.0, gt=0)
    max_joint_state_age_s: float = Field(default=0.5, gt=0)
    lift_distance_m: float = Field(default=0.10, gt=0)
    hold_verification_s: float = Field(default=1.0, gt=0)
    max_hold_aperture_change: float = Field(default=0.05, gt=0)
    home_joint_tolerance_rad: float = Field(default=0.04, gt=0)
    fitted_shell_standoff_m: float = Field(default=0.04, gt=0, le=0.1)
    pregrasp_fallback_offset_m: float = Field(default=0.06, gt=0, le=0.1)
    stationary_interval_s: float = Field(default=0.2, gt=0)
    max_feedback_gap_s: float = Field(default=0.05, gt=0)
    max_stationary_step_rad: float = Field(default=0.004, gt=0)
    max_stationary_velocity_rad_s: float = Field(default=0.04, gt=0)

class OpenYamPickAndPlaceConfig(GraspExecutionConfig):
    collision_model: Path
    gripper: SweepVolumeGripperConfig
    grasp_frame_to_tcp: RigidTransform
    support_plane_z_m: float
    camera_position_m: tuple[float, float, float] | None = None
    max_scene_skew_s: float = Field(default=0.03, gt=0)
    quality: GraspQualityConfig = Field(default_factory=GraspQualityConfig)


class OpenYamPickAndPlaceModule(PickAndPlaceModule):
    _grasp_generator: BudgetedGraspGenSpec
    """Use the URDF tip's -Z approach axis for approach and retreat."""

    config: OpenYamPickAndPlaceConfig
    _manipulation: CheckedManipulationSpec
    _scene: DenseObjectSceneRegistrationModule
    _rejected_contacts_per_observation = 2

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._last_grasp_leg: tuple[PoseStamped, PoseStamped, str] | None = None
        geometry = GripperGeometry(self.config.collision_model, self.config.grasp_verification)
        gripper = self.config.gripper.model_dump()
        geometry.validate_capture(gripper, self.config.grasp_frame_to_tcp)
        self._grasp_quality = GraspQualityFilter(
            gripper, self.config.grasp_frame_to_tcp, self.config.quality, geometry
        )
        self._last_grasp_quality: dict[str, Any] = {}
        self._failed_grasps: list[np.ndarray] = []
        self._minimum_observation_ts = 0.0
        self._last_object_center: np.ndarray | None = None
        self._objects: dict[str, dict[str, Any]] = {}
        self._task_current = lambda: True

    @staticmethod
    def _offset_pose(pose: PoseStamped, offset: float) -> PoseStamped:
        return PoseStamped(
            ts=pose.ts,
            frame_id=pose.frame_id,
            position=pose.position + pose.orientation.rotate_vector(Vector3(0, 0, offset)),
            orientation=pose.orientation,
        )

    def _servo(
        self, start: PoseStamped, end: PoseStamped, planning_group: str, *,
        position_tolerance_m: float | None = None, **options: Any,
    ) -> WorkflowOutcome | None:
        """Reach an absolute pose with collision checking and encoder settling."""
        self._log_reached_pose("linear_start", start, planning_group)
        motion_started = time.time()
        result = self._manipulation.move_to_contact(end, planning_group, **options)
        failure = None if result.success else result
        if failure is None:
            end = result.metadata.get("planned_target", end)
            failure = self._await_pose(
                end, planning_group, position_tolerance_m=position_tolerance_m,
                motion_started=motion_started,
            )
        self._log_reached_pose("linear_end", end, planning_group)
        return failure

    def _move(self, pose: PoseStamped, planning_group: str) -> WorkflowOutcome | None:
        plan = self._manipulation.plan_to_poses({planning_group: pose})
        if not plan.succeeded:
            return WorkflowOutcome.fail("PLANNING_FAILED", plan.message)
        motion_started = time.time()
        execution = self._manipulation.execute(blocking=True)
        failure = (
            None
            if execution.succeeded
            else WorkflowOutcome.fail("EXECUTION_FAILED", execution.message)
        )
        if failure is None:
            failure = self._await_pose(
                pose, planning_group, position_tolerance_m=self.config.transit_position_tolerance_m,
                motion_started=motion_started,
            )
        self._log_reached_pose("pregrasp_move_end", pose, planning_group)
        return failure

    def _move_checked_pregrasp(
        self, pose: PoseStamped, group: str, plan_id: str
    ) -> WorkflowOutcome | None:
        """Execute the retained pickup move and settle its final endpoint."""
        motion_started = time.time()
        execution = self._manipulation.execute_grasp_transit(plan_id, group)
        contact = getattr(self._manipulation, "pickup_contact_pose", None)
        endpoint = contact if contact is not None else pose
        failure = execution
        if execution.success:
            failure = self._await_pose(
                endpoint, group, position_tolerance_m=(
                    float("inf") if contact is not None else self.config.transit_position_tolerance_m
                ),
                motion_started=motion_started,
            )
        self._log_reached_pose("linear_end" if contact is not None else "pregrasp_move_end", endpoint, group)
        if failure is not None:
            failure.metadata["phase"] = "contact" if contact is not None else "pregrasp"
        return failure

    def _await_pose(
        self, target: PoseStamped, group: str, *, position_tolerance_m: float | None = None,
        motion_started: float | None = None,
    ) -> WorkflowOutcome | None:
        """Require a continuous interval of fresh, stationary motor feedback."""
        tolerance = (
            self.config.contact_position_tolerance_m
            if position_tolerance_m is None
            else position_tolerance_m
        )
        deadline = time.monotonic() + self.config.settle_timeout_s
        started = time.time()
        previous_ts = started if motion_started is None else max(
            motion_started, started - self.config.max_joint_state_age_s,
        )
        previous_positions: list[float] | None = None
        stable_since: float | None = None
        stable_lower: np.ndarray | None = None
        stable_upper: np.ndarray | None = None
        distance, angle = float("inf"), float("inf")
        first_error: tuple[float, float] | None = None
        best_distance = float("inf")
        samples = 0
        longest_stationary_s = 0.0
        outside_tolerance = moving = missing_velocity = feedback_gaps = 0
        last_joints = None
        minimum_positions: np.ndarray | None = None
        maximum_positions: np.ndarray | None = None
        stationary_miss = False
        while time.monotonic() < deadline:
            if not getattr(self, "_task_current", lambda: True)():
                return WorkflowOutcome.fail("CANCELLED", "Task retired during feedback wait")
            observations = self._manipulation.measured_group_samples(group, previous_ts)
            for joints, reached in observations:
                age = time.time() - joints.ts
                if (
                    not np.isfinite(joints.ts)
                    or joints.ts <= previous_ts
                    or not -0.1 <= age <= self.config.max_joint_state_age_s
                ):
                    stable_since = None
                    continue
                gap = joints.ts - previous_ts
                previous_ts = joints.ts
                last_joints = joints
                positions = np.asarray(joints.position)
                if minimum_positions is None or maximum_positions is None:
                    minimum_positions = positions.copy()
                    maximum_positions = positions.copy()
                else:
                    np.minimum(minimum_positions, positions, out=minimum_positions)
                    np.maximum(maximum_positions, positions, out=maximum_positions)
                distance, angle = pose_error(reached, target)
                if first_error is None:
                    first_error = (distance, angle)
                best_distance = min(best_distance, distance)
                samples += 1
                velocities = joints.velocity
                step = (
                    max(abs(a - b) for a, b in zip(joints.position, previous_positions))
                    if previous_positions is not None
                    else 0.0
                )
                previous_positions = joints.position
                velocity_valid = (
                    len(velocities) == len(joints.position)
                    and bool(velocities)
                    and np.isfinite(velocities).all()
                )
                at_target = (
                    np.isfinite(distance) and distance <= tolerance
                    and angle <= self.config.contact_orientation_tolerance_deg
                )
                step_limit = self.config.max_stationary_step_rad
                # Encoder movement across the window determines stationarity.
                # Motor-reported velocity can fluctuate while positions remain stable.
                slow = step <= step_limit
                outside_tolerance += int(not at_target)
                missing_velocity += int(not velocity_valid)
                moving += int(velocity_valid and not slow)
                feedback_gaps += int(gap > self.config.max_feedback_gap_s)
                if (at_target or motion_started is not None) and slow and gap <= self.config.max_feedback_gap_s:
                    if stable_since is None:
                        stable_since = joints.ts
                        stable_lower = positions.copy()
                        stable_upper = positions.copy()
                    assert stable_lower is not None and stable_upper is not None
                    np.minimum(stable_lower, positions, out=stable_lower)
                    np.maximum(stable_upper, positions, out=stable_upper)
                    if np.max(stable_upper - stable_lower) > step_limit:
                        stable_since = None
                    else:
                        longest_stationary_s = max(longest_stationary_s, joints.ts - stable_since)
                else:
                    stable_since = None
            if (
                stable_since is not None
                and previous_ts - stable_since >= self.config.stationary_interval_s
                and previous_ts >= started
                and time.time() - previous_ts <= self.config.max_feedback_gap_s
            ):
                if distance <= tolerance and angle <= self.config.contact_orientation_tolerance_deg:
                    return None
                # The controller already completed this leg and the measured
                # arm is stationary. Replan from where it stopped immediately.
                stationary_miss = motion_started is not None
                break
            # Transport delay can deliver several contiguous samples together.
            # The sample timestamps detect a gap, and the check above still
            # requires current feedback before allowing the next action.
            time.sleep(0.03)
        try:
            self._manipulation.report_tracking_failure(f"{group} settling failed")
        except Exception as exc:
            logger.warning("OpenYAM motor trace unavailable", error=str(exc))
        # A completed native motion is already fenced. Keep its task alive
        # for a checked retry from fresh feedback, or for terminal recovery.
        if motion_started is None:
            self._manipulation.cancel()
        logger.warning(
            "OpenYAM settling failed",
            planning_group=group,
            fresh_samples=samples,
            settle_timeout_s=self.config.settle_timeout_s,
            position_tolerance_m=tolerance,
            first_position_error_m=None if first_error is None else first_error[0],
            first_orientation_error_deg=None if first_error is None else first_error[1],
            best_position_error_m=best_distance if np.isfinite(best_distance) else None,
            final_position_error_m=distance if np.isfinite(distance) else None,
            final_orientation_error_deg=angle if np.isfinite(angle) else None,
            final_joint_names=None if last_joints is None else last_joints.name,
            final_joint_positions_rad=None if last_joints is None else last_joints.position,
            final_joint_velocities_rad_s=None if last_joints is None else last_joints.velocity,
            measured_joint_span_rad=(maximum_positions - minimum_positions).tolist()
            if maximum_positions is not None and minimum_positions is not None else None,
            out_of_tolerance_samples=outside_tolerance,
            moving_samples=moving,
            missing_velocity_samples=missing_velocity,
            feedback_gaps=feedback_gaps,
            longest_stationary_s=longest_stationary_s,
        )
        if not samples or time.time() - previous_ts > self.config.max_joint_state_age_s:
            reason = "Arm feedback unavailable"
        elif distance > tolerance or angle > self.config.contact_orientation_tolerance_deg:
            reason = f"Arm missed target by {distance * 1000:.1f} mm, {angle:.1f}°"
        else:
            reason = "Arm did not settle at target"
        failure = WorkflowOutcome.fail("EXECUTION_FAILED", reason)
        if stationary_miss:
            failure.metadata["stationary_arrival_miss"] = True
        return failure

    def _fresh_group_pose(self, group: str) -> PoseStamped | None:
        observations = self._manipulation.measured_group_samples(
            group, time.time() - self.config.max_feedback_gap_s
        )
        if observations:
            joints, reached = observations[-1]
            if -0.1 <= time.time() - joints.ts <= self.config.max_feedback_gap_s:
                return reached
        return None

    def _approach_supported_contact(
        self,
        pregrasp: PoseStamped,
        target: PoseStamped,
        group: str,
        cloud: PointCloud2,
        scene: PointCloud2,
        raw_score: float,
        *,
        historical_fallback: bool = False,
        round_shell: RoundShell | None = None,
    ) -> tuple[PoseStamped | None, WorkflowOutcome | None]:
        """Use the settled pose's physical contact geometry to decide whether to close."""
        if getattr(self._manipulation, "pickup_contact_pose", None) is None:
            self._log_reached_pose("linear_start", pregrasp, group)
            motion_started = time.time()
            result = self._manipulation.move_to_contact(target, group)
            failure = None if result.success else result
            if failure is None:
                # The native trajectory already owns arrival. A second Cartesian
                # position cutoff cannot tell whether the measured jaws fit the object.
                failure = self._await_pose(
                    target, group, position_tolerance_m=float("inf"), motion_started=motion_started,
                )
            self._log_reached_pose("linear_end", target, group)
            if failure is not None:
                failure.metadata["phase"] = "contact"
                return None, failure
        # Validate the newest measured pose immediately after the contiguous
        # stationary interval. The jaws still need support and clearance.
        return self._validate_attained_contact(
            target, group, cloud, scene, raw_score,
            historical_fallback=historical_fallback, stage="preclose",
            round_shell=round_shell,
        )

    def _validate_attained_contact(
        self,
        target: PoseStamped,
        group: str,
        cloud: PointCloud2,
        scene: PointCloud2,
        raw_score: float,
        *,
        historical_fallback: bool = False,
        stage: str = "arrival",
        round_shell: RoundShell | None = None,
    ) -> tuple[PoseStamped | None, WorkflowOutcome | None]:
        if failure := self._observation_failure(cloud):
            return None, failure
        reached = self._fresh_group_pose(group)
        if reached is None:
            return None, WorkflowOutcome.fail(
                "EXECUTION_FAILED", "Fresh contact feedback unavailable"
            )
        distance, angle = pose_error(reached, target)
        if not np.isfinite(distance) or angle > self.config.contact_orientation_tolerance_deg:
            return None, WorkflowOutcome.fail(
                "EXECUTION_FAILED", "Measured contact orientation changed"
            )
        # Keep the generator's raw confidence for the single-pose geometry check;
        # the quality-weighted display score is not a new model confidence.
        actual = GraspCandidate(
            Pose(position=reached.position, orientation=reached.orientation), score=raw_score
        )
        supported, report = self._grasp_quality.filter(
            GraspCandidateArray(Header(cloud.ts, cloud.frame_id), [actual]),
            cloud,
            scene,
            support_z=self.config.support_plane_z_m,
            approach_distance=0.0,
            historical_fallback=historical_fallback,
            stationary_close=stage in {"preclose", "corrected_preclose"},
        )
        self._last_grasp_quality["attained_contact"] = report
        logger.info(
            "OpenYAM attained contact",
            stage=stage,
            position_error_m=distance,
            orientation_error_deg=angle,
            supported=bool(supported.candidates),
            quality=report,
        )
        if not supported.candidates:
            failure = WorkflowOutcome.fail(
                "CONTACT_NOT_SUPPORTED",
                "Reached pose does not retain object support/clearance; jaws kept open",
            )
            failure.metadata["contact_quality"] = report
            shift = report.get("closing_fit", {}).get("recoverable_shift_m")
            capture_missed = bool(report.get("capture_blocked")) and not (
                report.get("collision_blocked") or report.get("sweep_blocked")
            )
            if capture_missed:
                failure.metadata["capture_missed"] = True
            if round_shell is not None and (shift is not None or capture_missed):
                failure.metadata["shell_contact_correction"] = True
                failure.metadata["shell_closing_fit_shift_m"] = shift
                failure.metadata["shell_capture_missed"] = capture_missed
            return reached, failure
        if round_shell is not None:
            usable, depth, balance = self._grasp_quality.shell_bite(pose_matrix(actual), round_shell)
            report["shell_bite_depth_m"] = depth
            report["shell_pad_travel_difference_m"] = balance
            logger.info("OpenYAM measured round-shell bite", depth_m=depth, pad_travel_difference_m=balance)
            if report.get("closing_fit", {}).get("fits_physical_aperture") and balance is not None:
                # The physical aperture can admit a fallback close even when
                # predicted uneven pad travel favors recentering first.
                report["shell_contact_correction_preferred"] = not usable
                return reached, None
            if not usable:
                failure = WorkflowOutcome.fail(
                    "CONTACT_NOT_SUPPORTED", "Round shell needs a deeper, balanced grip",
                )
                failure.metadata["shell_contact_correction"] = True
                # Equal modeled travel makes a better grasp, but both pads
                # can still reach a slightly off-center object on the bench.
                # The attained clearance check above still has to pass.
                if depth <= 0.046 and balance is not None and balance <= 0.014:
                    failure.metadata["shell_recoverable_imbalance_m"] = balance
                return reached, failure
        return reached, None

    def _correct_capture_contact(
        self, object_id: str, attained: PoseStamped, requested: PoseStamped, pregrasp: PoseStamped, group: str,
        cloud: PointCloud2, scene: PointCloud2, *, raw_score: float,
        historical_fallback: bool, original_failure: WorkflowOutcome,
        round_shell: RoundShell | None = None,
    ) -> tuple[PoseStamped | None, WorkflowOutcome | None, PoseStamped | None]:
        """Try the original checked contact from the measured pose, then remeasure."""
        if failure := self._observation_failure(cloud) or self._before_pick_effect(object_id):
            return attained, self._retreat_changed_pickup(failure, attained, pregrasp, group), None
        distance, angle = pose_error(attained, requested)
        if (not np.isfinite(distance) or distance > self.config.transit_position_tolerance_m
                or angle > self.config.contact_orientation_tolerance_deg):
            return attained, original_failure, None
        candidate = GraspCandidate(
            Pose(position=requested.position, orientation=requested.orientation), score=raw_score,
        )
        supported, _ = self._grasp_quality.filter(
            GraspCandidateArray(Header(cloud.ts, cloud.frame_id), [candidate]), cloud, scene,
            support_z=self.config.support_plane_z_m, approach_distance=0.0,
            historical_fallback=historical_fallback, stationary_close=True,
        )
        if not supported.candidates:
            return attained, original_failure, None
        if not self._task_current():
            return attained, WorkflowOutcome.fail("CANCELLED", "Task retired before correction"), None
        logger.info("OpenYAM checked capture correction", distance_m=distance, orientation_error_deg=angle)
        failure = self._servo(attained, requested, group, position_tolerance_m=float("inf"))
        if failure is not None:
            if failure.error_code == "PLANNING_FAILED":
                return attained, original_failure, None
            return attained, failure, None
        reached, failure = self._validate_attained_contact(
            requested, group, cloud, scene, raw_score, historical_fallback=historical_fallback,
            stage="corrected_preclose", round_shell=round_shell,
        )
        if failure is not None and failure.error_code in {"STALE_OBSERVATION", "PERCEPTION_FAILED"}:
            latest = reached or self._fresh_group_pose(group)
            if latest is not None:
                failure = self._retreat_changed_pickup(failure, latest, pregrasp, group)
        return reached, failure, requested

    def _correct_shell_contact(
        self, object_id: str, attained: PoseStamped, requested: PoseStamped, pregrasp: PoseStamped, group: str,
        cloud: PointCloud2, scene: PointCloud2, shell: RoundShell, *, raw_score: float,
        historical_fallback: bool, original_failure: WorkflowOutcome | None,
    ) -> tuple[PoseStamped | None, WorkflowOutcome | None, PoseStamped | None]:
        """Recenter the open jaws once from a clear, measured contact pose."""
        options = self._grasp_quality.shell_contact_corrections(
            pose_matrix(attained), shell, cloud, scene, support_z=self.config.support_plane_z_m,
            raw_score=raw_score, historical_fallback=historical_fallback,
            requested=pose_matrix(requested),
            capture_missed=bool(original_failure and original_failure.metadata.get("shell_capture_missed")),
            closing_fit_shift_m=(
                original_failure.metadata.get("shell_closing_fit_shift_m")
                if original_failure is not None else None
            ),
        )
        for correction in options:
            if failure := self._observation_failure(cloud) or self._before_pick_effect(object_id):
                return attained, self._retreat_changed_pickup(failure, attained, pregrasp, group), None
            target = PoseStamped(
                frame_id=attained.frame_id, position=Vector3(*correction[:3, 3]),
                orientation=Quaternion(*Rotation.from_matrix(correction[:3, :3]).as_quat()),
            )
            logger.info("OpenYAM round-shell contact correction", target=self._pose_record(target))
            failure = self._servo(attained, target, group, position_tolerance_m=float("inf"))
            if failure is not None:
                if failure.error_code == "PLANNING_FAILED":
                    continue
                return None, failure, None
            reached, failure = self._validate_attained_contact(
                target, group, cloud, scene, raw_score, historical_fallback=historical_fallback,
                stage="corrected_preclose", round_shell=shell,
            )
            if failure is not None and failure.error_code in {"STALE_OBSERVATION", "PERCEPTION_FAILED"}:
                latest = reached or self._fresh_group_pose(group)
                if latest is not None:
                    failure = self._retreat_changed_pickup(failure, latest, pregrasp, group)
            return reached, failure, target
        return attained, original_failure, None

    def _close_stationary_and_verify(
        self, planning_group: str, contact_pose: PoseStamped
    ) -> WorkflowOutcome | None:
        """Command closure after the caller verifies stationary contact geometry."""
        if not getattr(self, "_task_current", lambda: True)():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before closure")
        logger.info(
            "OpenYAM close requested",
            planning_group=planning_group,
            contact=self._pose_record(contact_pose),
        )
        settle = self._command_and_settle(
            self.config.grasp_verification.closed_position, planning_group
        )
        reason = grasp_failure(settle, self.config.grasp_verification)
        failure = (
            None if reason is None else WorkflowOutcome.fail("GRASP_VERIFICATION_FAILED", reason)
        )
        if failure is not None and failure.message.startswith("nothing in the jaws"):
            reopened = self._open_gripper(planning_group, "after empty close")
            if reopened is None:
                failure.metadata["verified_empty_close"] = True
            else:
                failure = reopened
        logger.info(
            "OpenYAM close completed",
            planning_group=planning_group,
            readback_after=settle.position,
            settle_s=settle.elapsed,
            success=failure is None,
            failure=None if failure is None else failure.message,
        )
        return failure

    def _hold_feedback(self, group: str) -> tuple[float, float | None] | None:
        state = self._manipulation.get_state().groups.get(group)
        if state is None or state.joints is None:
            return None
        return state.joints.ts, state.gripper_position

    def _lift_jaw_history(self, group: str, after_ts: float) -> list[tuple[float, float | None]]:
        return []

    def _verify_lift(
        self, group: str, closed_reading: float | None, *,
        lift_started: float | None = None, attained_at: float | None = None,
    ) -> WorkflowOutcome | None:
        """Check sustained jaw obstruction through the checked lift and its endpoint."""
        cfg = self.config.grasp_verification
        samples = 0
        post_arrival_samples = 0
        previous_ts = 0.0
        continuous_since: float | None = None
        last_held_reading = None
        aperture_excursion_seen = False
        task_current = getattr(self, "_task_current", lambda: True)

        def record(ts: float, reading: float | None) -> WorkflowOutcome | None:
            nonlocal samples, post_arrival_samples, previous_ts, continuous_since
            nonlocal last_held_reading, aperture_excursion_seen
            if reading is None or not np.isfinite(reading):
                continuous_since = None
                return None
            age = time.time() - ts
            # The live endpoint poll runs every 100 ms. Allow transport
            # jitter while requiring continuous samples across the join.
            if ts - previous_ts > 0.15:
                continuous_since = None
            previous_ts = ts
            aperture_change = (
                abs(reading - closed_reading) if closed_reading is not None else float("inf")
            )
            outside_hold_tolerance = aperture_change > self.config.max_hold_aperture_change
            if (
                not cfg.held_low < reading < cfg.held_high
                or not np.isfinite(aperture_change)
                or (aperture_excursion_seen and outside_hold_tolerance)
            ):
                logger.warning(
                    "OpenYAM lift hold rejected",
                    planning_group=group, closed_readback=closed_reading, jaw_readback=reading,
                    feedback_age_s=age, fresh=age <= self.config.max_joint_state_age_s,
                    distinct_samples=samples, held_low=cfg.held_low, held_high=cfg.held_high,
                    max_aperture_change=self.config.max_hold_aperture_change,
                )
                return WorkflowOutcome.fail(
                    "HOLD_VERIFICATION_FAILED",
                    "Jaw feedback did not confirm a sustained hold after lift",
                )
            if outside_hold_tolerance:
                # Allow one still-obstructed excursion only if distinct fresh
                # readings re-establish the hold before the original deadline.
                aperture_excursion_seen = True
                samples = 0
                post_arrival_samples = 0
                continuous_since = None
            else:
                last_held_reading = reading
                samples += 1
                if continuous_since is None:
                    continuous_since = ts
                if attained_at is None or ts >= attained_at:
                    post_arrival_samples += 1
            return None

        def overlaps_lift() -> bool:
            return (
                attained_at is not None and post_arrival_samples > 0
                and samples >= 3 and continuous_since is not None
                and previous_ts - continuous_since >= self.config.hold_verification_s
                and time.time() - previous_ts <= self.config.max_joint_state_age_s
            )

        if not task_current():
            return WorkflowOutcome.fail("CANCELLED", "Task retired during feedback wait")
        if lift_started is not None and attained_at is not None:
            for ts, reading in self._lift_jaw_history(group, lift_started):
                if max(lift_started, previous_ts) < ts <= time.time() + 0.1:
                    if failure := record(ts, reading):
                        return failure

        deadline = time.monotonic() + self.config.hold_verification_s
        while not overlaps_lift() and time.monotonic() < deadline:
            if not task_current():
                return WorkflowOutcome.fail("CANCELLED", "Task retired during feedback wait")
            feedback = self._hold_feedback(group)
            if feedback is not None:
                ts, reading = feedback
                age = time.time() - ts
                if ts > previous_ts and -0.1 <= age <= self.config.max_joint_state_age_s:
                    if failure := record(ts, reading):
                        return failure
                    if overlaps_lift():
                        break
            time.sleep(0.1)
        if not task_current():
            return WorkflowOutcome.fail("CANCELLED", "Task retired during feedback wait")
        overlapped = overlaps_lift()
        if not overlapped and (
            post_arrival_samples < 3 or time.time() - previous_ts > self.config.max_joint_state_age_s
        ):
            return WorkflowOutcome.fail(
                "HOLD_VERIFICATION_FAILED", "Insufficient distinct jaw feedback samples after lift"
            )
        logger.info(
            "OpenYAM grasp hold verified",
            planning_group=group, readback=last_held_reading, samples=samples,
            aperture_excursion_seen=aperture_excursion_seen, overlapped_lift=overlapped,
        )
        return None

    def _await_home(
        self, target: JointState, group: str, *, pose_name: Literal["Home", "Ready"] = "Home",
    ) -> WorkflowOutcome | None:
        deadline = time.monotonic() + self.config.settle_timeout_s
        previous_ts = time.time()
        stable = 0
        errors: list[float] = []
        while time.monotonic() < deadline:
            if not getattr(self, "_task_current", lambda: True)():
                return WorkflowOutcome.fail("CANCELLED", "Task retired during feedback wait")
            state = self._manipulation.get_state().groups.get(group)
            joints = None if state is None else state.joints
            if (
                joints is not None
                and joints.ts > previous_ts
                and -0.1 <= time.time() - joints.ts <= self.config.max_joint_state_age_s
            ):
                previous_ts = joints.ts
                actual = dict(zip(joints.name, joints.position))
                errors = [
                    abs(actual.get(name, float("inf")) - value)
                    for name, value in zip(target.name, target.position)
                ]
                stable = (
                    stable + 1
                    if (
                        errors
                        and np.all(np.isfinite(errors))
                        and max(errors) <= self.config.home_joint_tolerance_rad
                    )
                    else 0
                )
                if stable >= 3:
                    return None
            elif (
                joints is None
                or not -0.1 <= time.time() - joints.ts <= self.config.max_joint_state_age_s
            ):
                stable = 0
            time.sleep(0.1)
        self._manipulation.cancel()
        failure = WorkflowOutcome.fail(
            "EXECUTION_FAILED", f"{pose_name} position did not settle"
        )
        failure.metadata.update(
            phase="retry_home" if pose_name == "Home" else "ready",
            joint_names=list(target.name), absolute_joint_errors_rad=errors,
            tolerance_rad=self.config.home_joint_tolerance_rad,
        )
        logger.info("OpenYAM joint preset settling failed", preset=pose_name, **failure.metadata)
        return failure

    @staticmethod
    def _pose_record(pose: PoseStamped) -> dict[str, Any]:
        return {
            "frame_id": pose.frame_id,
            "position_m": pose.position.to_list(),
            "quaternion_xyzw": pose.orientation.to_list(),
        }

    def _log_reached_pose(self, phase: str, target: PoseStamped, group: str) -> None:
        """Record encoder-derived FK; this is not an independent physical measurement."""
        try:
            snapshot = self._manipulation.get_state()
            state = snapshot.groups.get(group)
            reached = None if state is None else state.end_effector_pose
            error = None
            if reached is not None and reached.frame_id == target.frame_id:
                error = (reached.position - target.position).to_list()
            logger.info(
                "OpenYAM grasp tracking",
                phase=phase,
                planning_group=str(group),
                snapshot_timestamp=snapshot.timestamp,
                target=self._pose_record(target),
                reached_fk=None if reached is None else self._pose_record(reached),
                reached_minus_target_m=error,
                joints=None
                if state is None or state.joints is None
                else {
                    "names": state.joints.name,
                    "positions": state.joints.position,
                    "velocities": state.joints.velocity,
                    "efforts": state.joints.effort,
                },
            )
        except Exception as exc:
            # Diagnostic availability must not change motion or retry behavior.
            logger.warning("OpenYAM grasp tracking unavailable", phase=phase, error=str(exc))

    def _back_off_after_failed_grasp(self) -> WorkflowOutcome | None:
        """Retreat, then clear the fixed camera's view before rescanning."""
        if self._last_grasp_leg is None:
            return WorkflowOutcome.fail(
                "RETRY_BACKOFF_FAILED", "No completed grasp approach to reverse"
            )
        pregrasp, grasp, group = self._last_grasp_leg
        reverse_failure = self._servo(
            grasp, pregrasp, group, position_tolerance_m=self.config.transit_position_tolerance_m,
        )
        if reverse_failure is not None:
            return reverse_failure
        if failure := self._return_home(group, settle_for_scan=True):
            return failure
        self._last_grasp_leg = None
        self._minimum_observation_ts = time.time()
        return None

    def _return_home(self, group: str, *, settle_for_scan: bool = False) -> WorkflowOutcome | None:
        """Use the configured reset preset and the current checked planning scene."""
        error_code = "RETRY_BACKOFF_FAILED" if settle_for_scan else "RESET_FAILED"
        if not getattr(self, "_task_current", lambda: True)():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before return to reset")
        state = self._manipulation.get_state().groups.get(group)
        target = None if state is None else state.joint_presets.get("home")
        if target is None:
            return WorkflowOutcome.fail(error_code, "Configured home pose is unavailable")
        plan = self._manipulation.plan_to_joints({group: target})
        if not plan.succeeded:
            return WorkflowOutcome.fail(error_code, f"Could not plan return to reset: {plan.message}")
        execution = self._manipulation.execute(blocking=True)
        if not execution.succeeded:
            return WorkflowOutcome.fail(error_code, f"Could not return to reset: {execution.message}")
        if settle_for_scan:
            return self._await_home(target, group)
        return None

    @rpc
    def get_grasp_quality_report(self) -> dict[str, Any]:
        """Return diagnostics from the most recent proposal-quality evaluation."""
        return self._last_grasp_quality

    def _observation_failure(self, cloud: PointCloud2) -> WorkflowOutcome | None:
        if not getattr(self, "_task_current", lambda: True)():
            return WorkflowOutcome.fail("CANCELLED", "Task retired")
        if (
            not np.isfinite(cloud.ts)
            or cloud.ts <= self._minimum_observation_ts
            or cloud.ts > time.time() + 0.1
        ):
            return WorkflowOutcome.fail(
                "STALE_OBSERVATION", "Fresh capture needed; detect again"
            )
        return None

    def _retry_object(self, matches: list[dict[str, Any]]) -> str | None:
        """Associate a retry with nearby observed geometry, including duplicate labels."""
        if self._last_object_center is None:
            return None
        nearby = []
        for item in matches:
            cloud = self._scene.get_object_pointcloud_by_object_id(str(item["object_id"]))
            if cloud is None or self._observation_failure(cloud) is not None:
                continue
            points = cloud.points_f32()
            if len(points) and np.all(np.isfinite(points)):
                distance = float(np.linalg.norm(points.mean(axis=0) - self._last_object_center))
                nearby.append((distance, str(item["object_id"])))
        nearby.sort()
        if not nearby or nearby[0][0] > 0.12:
            return None
        if len(nearby) > 1 and nearby[1][0] - nearby[0][0] < 0.02:
            return None
        return nearby[0][1]

    def _planning_options(
        self,
        candidates: GraspCandidateArray,
        cloud: PointCloud2,
        scene: PointCloud2,
        quality: dict[str, Any],
        *,
        failed_grasps: list[np.ndarray] | None = None,
        closing_center: np.ndarray | None = None,
    ) -> Iterator[PlanningOption]:
        """Try different grasp lines before spending the budget on nearby variants."""
        distances = [self.config.pregrasp_offset]
        if self.config.pregrasp_fallback_offset_m < self.config.pregrasp_offset:
            distances.append(self.config.pregrasp_fallback_offset_m)

        def pose(candidate, rotation=None):
            return PoseStamped(
                ts=candidates.header.timestamp,
                frame_id=candidates.header.frame_id,
                position=candidate.pose.position,
                orientation=(candidate.pose.orientation if rotation is None else
                             Quaternion.from_rotation_matrix(rotation)),
            )

        def supported(rank, proposed, distance, variant):
            metrics = quality["retained"][rank]
            candidate = GraspCandidate(
                Pose(proposed.position, proposed.orientation), metrics["raw_score"],
            )
            filtered, report = self._grasp_quality.filter(
                GraspCandidateArray(candidates.header, [candidate]), cloud, scene,
                support_z=self.config.support_plane_z_m, approach_distance=distance,
                historical_fallback=metrics.get("historical_fallback", False),
                failed_grasps=failed_grasps,
            )
            logger.info(
                "OpenYAM grasp variant checked", rank=rank, variant=variant,
                standoff_m=distance, supported=bool(filtered.candidates),
                rejected=report["rejected"],
            )
            return bool(filtered.candidates)

        def points_outward(proposed, distance):
            # The fixed OpenYAM base is at the world origin. A strongly
            # outward tool X often exhausts wrist travel, while its symmetric
            # half-turn reaches the same contact and approach line.
            if proposed.frame_id != "world":
                return False
            rotation = proposed.orientation.to_rotation_matrix()
            xy = np.asarray(proposed.position.to_list()[:2]) + distance * rotation[:2, 2]
            return np.dot(rotation[:2, 0], xy) > 0.65 * np.linalg.norm(xy)

        for start in range(0, len(candidates.candidates), 4):
            batch = []
            for rank, candidate in enumerate(candidates.candidates[start:start + 4], start):
                checked = quality["retained"][rank].get("checked_standoff", distances[0])
                available = [distance for distance in distances if distance <= checked]
                if not available:
                    continue
                generated = pose(candidate)
                half_turn = pose(
                    candidate, candidate.pose.orientation.to_rotation_matrix() @
                    np.diag([-1.0, -1.0, 1.0]),
                )
                checked_half_turn = (
                    supported(rank, half_turn, available[0], "half_turn")
                    if points_outward(generated, available[0]) else None
                )
                batch.append((rank, candidate, available, generated, half_turn, checked_half_turn))
                primary = half_turn if checked_half_turn else generated
                if closing_center is not None:
                    axes = primary.orientation.to_rotation_matrix()
                    toward_center = closing_center - primary.position.to_numpy()
                    leveled = level_closing_axis(axes)
                    for variant, rotation in (("level_jaws", leveled), ("centered_jaws", axes)):
                        if rotation is None:
                            continue
                        lateral = float(np.clip(toward_center @ rotation[:, 1], -0.012, 0.012))
                        # The fingertips reach 26.8 mm past the TCP. Approach
                        # the body so the jaws do not pinch only the crown.
                        insertion = float(np.clip(toward_center @ rotation[:, 2] + 0.034, -0.012, 0.0))
                        if variant == "centered_jaws" and max(abs(lateral), abs(insertion)) < 0.003:
                            continue
                        delta = lateral * rotation[:, 1] + insertion * rotation[:, 2]
                        shifted = PoseStamped(
                            ts=primary.ts, frame_id=primary.frame_id,
                            position=Vector3(*(primary.position.to_numpy() + delta)),
                            orientation=Quaternion.from_rotation_matrix(rotation),
                        )
                        if supported(rank, shifted, available[0], variant):
                            yield rank, candidate, shifted, available[0], variant
                yield rank, candidate, primary, available[0], "half_turn" if checked_half_turn else "generated"

            half_turns = []
            for rank, candidate, available, generated, half_turn, checked_half_turn in batch:
                if checked_half_turn is None:
                    accepted = supported(rank, half_turn, available[0], "half_turn")
                    if accepted:
                        yield rank, candidate, half_turn, available[0], "half_turn"
                else:
                    accepted = checked_half_turn
                    if accepted:
                        yield rank, candidate, generated, available[0], "generated"
                half_turns.append(accepted)

            for option, accepted in zip(batch, half_turns, strict=True):
                rank, candidate, available, generated, half_turn, checked_half_turn = option
                for distance in available[1:]:
                    # The shorter approach is a subset of the checked clearance sweep.
                    if checked_half_turn:
                        yield rank, candidate, half_turn, distance, "half_turn"
                    yield rank, candidate, generated, distance, "generated"
                    if not checked_half_turn and (
                        accepted or supported(rank, half_turn, distance, "half_turn")
                    ):
                        yield rank, candidate, half_turn, distance, "half_turn"

            # A small checked tool-frame rotation adds diversity when the model
            # returns only a few useful proposals. It must still support the grasp.
            for rank, candidate, available, *_ in batch[:2]:
                distance = available[-1]
                base = candidate.pose.orientation.to_rotation_matrix()
                pitch_to_upright = float(np.degrees(np.arctan2(base[2, 0], base[2, 2])))
                if abs(pitch_to_upright) >= 18:
                    # Move toward vertical while keeping the candidate's contact point.
                    pitch = float(np.clip(pitch_to_upright, -24, 24))
                    rotation = base @ Rotation.from_euler("y", pitch, degrees=True).as_matrix()
                    adjusted = pose(candidate, rotation)
                    if supported(rank, adjusted, distance, "upright_pitch"):
                        yield rank, candidate, adjusted, distance, "upright_pitch"
                for axis, degrees in (("x", 12), ("x", -12), ("y", 12), ("y", -12),
                                      ("z", 20), ("z", -20)):
                    rotation = base @ Rotation.from_euler(axis, degrees, degrees=True).as_matrix()
                    adjusted = pose(candidate, rotation)
                    variant = f"tool_{axis}_{degrees}"
                    if supported(rank, adjusted, distance, variant):
                        yield rank, candidate, adjusted, distance, variant

    def _pickup_geometry(self, object_id: str) -> tuple[PointCloud2, PointCloud2]:
        cloud, scene = self._scene.get_live_pickup_snapshot(object_id)
        if cloud.frame_id != self.config.planning_frame or scene.frame_id != cloud.frame_id:
            raise ValueError("Object and scene must share the planning frame")
        if not abs(scene.ts - cloud.ts) <= self.config.max_scene_skew_s:
            raise ValueError("Matching scene geometry is unavailable")
        return cloud, scene

    def _fitted_shell_batch(
        self, cloud: PointCloud2, scene: PointCloud2, round_shell: RoundShell,
        failed_grasps: list[np.ndarray] | None, *, mixed_axes_only: bool = False,
    ) -> ProposalBatch:
        started = time.monotonic()
        seed, report = self._grasp_quality.shell_candidates(
            cloud, scene, support_z=self.config.support_plane_z_m,
            approach_distance=self.config.fitted_shell_standoff_m,
            failed_grasps=failed_grasps,
            fitted_shell=round_shell,
            mixed_axes_only=mixed_axes_only,
        )
        logger.info(
            "OpenYAM fitted shell grasps",
            elapsed_s=time.monotonic() - started, retained=len(seed.candidates),
            modeled_contacts=report.get("modeled_contacts", 0), rejected=report["rejected"],
            mixed_axes=mixed_axes_only,
        )
        exact = (
            (rank, candidate, PoseStamped(
                ts=seed.header.timestamp, frame_id=seed.header.frame_id,
                position=candidate.pose.position, orientation=candidate.pose.orientation,
            ), item["checked_standoff"], "round_shell")
            for rank, (candidate, item) in enumerate(zip(
                seed.candidates, report["retained"], strict=True,
            ))
        )
        return seed, report, exact

    def _proposal_batches(
        self, cloud: PointCloud2, scene: PointCloud2, *,
        may_repropose: Callable[[], bool], failed_grasps: list[np.ndarray] | None = None,
        preferred: ProposalBatch | None = None,
        rejected_contacts: list[PoseStamped] | None = None,
        closing_center: np.ndarray | None = None,
        round_shell: RoundShell | None = None,
        regular_shell_checked: bool = False,
    ) -> Iterator[ProposalBatch]:
        tried: list[tuple[PoseStamped, float]] = []

        def same_contact(pose: PoseStamped, previous: PoseStamped) -> bool:
            distance, angle = pose_error(pose, previous)
            return distance <= 0.002 and angle <= 3.0

        def distinct(options: Iterator[PlanningOption]) -> Iterator[PlanningOption]:
            for option in options:
                _, _, pose, standoff, _ = option
                # A different standoff can fix IK, but it does not change the
                # contact target after a measured rejection at that target.
                if any(same_contact(pose, previous) for previous in rejected_contacts or ()):
                    continue
                if any(
                    abs(standoff - previous_standoff) <= 0.001
                    and same_contact(pose, previous)
                    for previous, previous_standoff in tried
                ):
                    continue
                tried.append((pose, standoff))
                yield option

        if preferred is not None:
            candidates, quality, options = preferred
            yield candidates, quality, distinct(options)
            if not may_repropose():
                return
        if round_shell is not None and not regular_shell_checked:
            seed, report, exact = self._fitted_shell_batch(cloud, scene, round_shell, failed_grasps)
            if seed.candidates:
                yield seed, report, distinct(exact)
                if not may_repropose():
                    return
        initial_limit = self.config.max_grasp_attempts
        # A small fallback batch can already exhaust six slots with the
        # generated orientations and half turns. Leave room for checked
        # shorter approaches and tool rotations after those fail IK.
        for batch, limit in enumerate((initial_limit, min(12, initial_limit))):
            if batch:
                if not may_repropose():
                    return
                if round_shell is not None:
                    seed, report, exact = self._fitted_shell_batch(
                        cloud, scene, round_shell, failed_grasps, mixed_axes_only=True,
                    )
                    if seed.candidates:
                        yield seed, report, distinct(exact)
                        if not may_repropose():
                            return
                logger.info(
                    "OpenYAM grasp proposal retry", cloud_timestamp=cloud.ts,
                    previous_options=len(tried), retry_option_budget=limit,
                )
            started = time.monotonic()
            sample_limit = getattr(self.config, "initial_grasp_samples", None) if batch == 0 else None
            sampling = {"sample_limit": sample_limit} if sample_limit is not None else {}
            candidates, quality = self._prepare_candidates(
                cloud, scene, failed_grasps=failed_grasps, **sampling,
            )
            logger.info(
                "OpenYAM grasp batch prepared", batch=batch + 1,
                elapsed_s=time.monotonic() - started, retained=len(candidates.candidates),
            )
            options = self._planning_options(
                candidates, cloud, scene, quality, failed_grasps=failed_grasps,
                closing_center=closing_center,
            )
            yield candidates, quality, islice(distinct(options), limit)

    def _preferred_grasp_batch(
        self, object_id: str, planning_group: str | None, cloud: PointCloud2, scene: PointCloud2,
        failed_grasps: list[np.ndarray], *, round_shell: RoundShell | None = None,
    ) -> ProposalBatch | None:
        return None

    def _remember_verified_shell_grasp(
        self, group: str, shell: RoundShell, target: PoseStamped, standoff: float,
    ) -> None:
        """Allow the task engine to remember a fitted shell approach after verified lift."""

    def _propose_grasps(self, cloud: PointCloud2, sample_limit: int | None) -> GraspCandidateArray:
        if sample_limit is not None:
            return self._grasp_generator.propose_grasps_budgeted(cloud, sample_limit)
        return self._grasp_generator.propose_grasps(cloud)

    def _prepare_candidates(self, cloud, scene, *, failed_grasps=None, sample_limit=None):
        raw = self._propose_grasps(cloud, sample_limit)
        retained, report = self._grasp_quality.filter(
            raw, cloud, scene,
            support_z=self.config.support_plane_z_m,
            approach_distance=self.config.pregrasp_offset,
            failed_grasps=failed_grasps,
        )
        return retained, report

    def _before_pick_effect(self, object_id: str) -> WorkflowOutcome | None:
        return None

    def _retreat_changed_pickup(
        self, failure: WorkflowOutcome, grasp: PoseStamped, pregrasp: PoseStamped, group: str,
    ) -> WorkflowOutcome:
        """Clear a reached pickup before reacquiring a changed observation."""
        if not self._task_current():
            return failure
        retreat = self._servo(
            grasp, pregrasp, group,
            position_tolerance_m=self.config.transit_position_tolerance_m,
        )
        if retreat is not None:
            return retreat
        self._last_grasp_leg = None
        return failure

    def _check_pick_candidate(
        self, pregrasp: PoseStamped, grasp: PoseStamped, group: str,
    ) -> WorkflowOutcome | None:
        return None

    def _check_attained_pick_path(
        self, requested: PoseStamped, grasp: PoseStamped, group: str,
    ) -> WorkflowOutcome | None:
        """Allow the task engine to check the loaded continuation before closure."""
        return None

    def _pickup_lift_distance_m(self) -> float:
        return self.config.lift_distance_m

    def _execute_loaded_lift(
        self, start: PoseStamped, target: PoseStamped, group: str,
        closed_reading: float | None,
    ) -> WorkflowOutcome | None:
        """Retry a stationary lift miss from fresh feedback with the same target."""
        lift_axis = np.asarray(target.position.to_list()) - start.position.to_list()
        lift_length = float(np.linalg.norm(lift_axis))
        # Leave at least two thirds of the checked rise for sustained-grip
        # verification. Each subsequent transfer plans from measured joints.
        tolerance = min(self.config.transit_position_tolerance_m, lift_length / 3)
        lift_axis /= lift_length
        for attempt in range(1, 4):
            failure = self._servo(start, target, group, position_tolerance_m=tolerance)
            if failure is None:
                return None
            if (
                not failure.metadata.get("stationary_arrival_miss")
                or getattr(self._manipulation, "effect_uncertain", False)
                or not getattr(self, "_task_current", lambda: True)()
            ):
                return failure
            feedback = self._hold_feedback(group)
            reached = self._fresh_group_pose(group)
            if (
                reached is None or feedback is None or feedback[1] is None
                or not -0.1 <= time.time() - feedback[0] <= self.config.max_joint_state_age_s
            ):
                return failure
            reading = feedback[1]
            cfg = self.config.grasp_verification
            if (
                closed_reading is None or not np.isfinite(closed_reading)
                or not cfg.held_low < reading < cfg.held_high
                or abs(reading - closed_reading) > self.config.max_hold_aperture_change
            ):
                return WorkflowOutcome.fail(
                    "HOLD_VERIFICATION_FAILED", "Grip changed during the loaded lift",
                )
            error, angle = pose_error(reached, target)
            residual = np.asarray(target.position.to_list()) - reached.position.to_list()
            shortfall = float(residual @ lift_axis)
            if (
                error <= self.config.transit_position_tolerance_m
                and angle <= self.config.contact_orientation_tolerance_deg
                and shortfall <= tolerance
            ):
                logger.info(
                    "OpenYAM verified loaded lift clearance at attained pose",
                    planning_group=group, position_error_m=error, lift_shortfall_m=shortfall,
                )
                return None
            if attempt == 3:
                return failure
            logger.info(
                "OpenYAM retrying loaded lift", planning_group=group,
                lift_retry=attempt, reason=failure.message,
            )
            start = reached
        raise AssertionError("Loaded lift retry budget exhausted")

    def _pick_once(self, object_id: str, planning_group: str | None) -> WorkflowOutcome:
        """Generate, gate, and execute one grasp for the selected observation."""
        self._clear_selection()
        self._objects = {str(item["object_id"]): item for item in self._scene.get_objects()}
        if object_id not in self._objects:
            return WorkflowOutcome.fail("OBJECT_NOT_DETECTED", f"Unknown object_id: {object_id}")
        previous_ts = 0.0
        for snapshot_attempt in range(2):
            try:
                cloud, pickup_scene = self._pickup_geometry(object_id)
                if failure := self._observation_failure(cloud):
                    return failure
            except RemoteError as exc:
                logger.info("OpenYAM object verification failed", object_id=object_id, detail=str(exc))
                message = str(exc.args[0]).partition("\n")[0].strip() if exc.args else ""
                if not message or len(message) > 96 or message.startswith(("RPC call ", "[Remote ")):
                    message = "Object could not be verified"
                return WorkflowOutcome.fail("PERCEPTION_FAILED", message)
            except (LookupError, RuntimeError, ValueError) as exc:
                return WorkflowOutcome.fail("PERCEPTION_FAILED", str(exc))
            if snapshot_attempt and cloud.ts <= previous_ts:
                break
            pointcloud, scene = cloud, pickup_scene
            points = pointcloud.points_f32()
            self._last_object_center = points.mean(axis=0) if len(points) else None
            failed_world = []
            if self._last_object_center is not None:
                for relative in self._failed_grasps:
                    world = relative.copy()
                    world[:3, 3] += self._last_object_center
                    failed_world.append(world)
            round_shell = fit_round_shell(pointcloud, self.config.support_plane_z_m)
            preferred = self._preferred_grasp_batch(
                object_id, planning_group, pointcloud, scene, failed_world, round_shell=round_shell,
            )
            if round_shell is None or preferred is not None:
                fitted_checked = False
                break
            fitted_checked = True
            try:
                fitted = self._fitted_shell_batch(pointcloud, scene, round_shell, failed_world)
            except (RuntimeError, ValueError, RemoteError) as exc:
                return WorkflowOutcome.fail("GRASP_GENERATION_FAILED", str(exc))
            if fitted[0].candidates:
                preferred = fitted
                break
            if snapshot_attempt or fitted[1]["rejected"].keys() != {"scene_insertion_collision"}:
                break
            if getattr(self._manipulation, "effect_uncertain", False):
                break
            if failure := self._observation_failure(pointcloud) or self._before_pick_effect(object_id):
                return failure
            previous_ts = pointcloud.ts
            logger.info("OpenYAM retrying fitted shell grasps with fresh depth", depth_ts=previous_ts)
        group = None
        unreachable: WorkflowOutcome | None = None
        retry_blocker: WorkflowOutcome | None = None
        motion_started = False
        correction_attempted = False
        rejected_contacts: list[PoseStamped] = []
        planning: list[dict[str, Any]] = []

        def may_repropose() -> bool:
            nonlocal retry_blocker
            if (unreachable is None or motion_started
                    or getattr(self._manipulation, "effect_uncertain", False)):
                return False
            retry_blocker = (
                self._observation_failure(pointcloud) or self._before_pick_effect(object_id)
            )
            return retry_blocker is None

        closing_center = round_shell[0] if round_shell is not None else None
        batches = self._proposal_batches(
            pointcloud, scene, may_repropose=may_repropose, failed_grasps=failed_world,
            preferred=preferred, rejected_contacts=rejected_contacts, closing_center=closing_center,
            round_shell=round_shell, regular_shell_checked=fitted_checked,
        )
        for batch in count(1):
            try:
                candidates, quality, options = next(batches)
            except StopIteration:
                break
            except (RuntimeError, ValueError, RemoteError) as exc:
                return WorkflowOutcome.fail("GRASP_GENERATION_FAILED", str(exc))
            self._last_grasp_quality = quality
            quality["planning"] = planning
            logger.info(
                "OpenYAM grasp perception",
                object_id=object_id, batch=batch,
                frame_id=pointcloud.frame_id,
                cloud_timestamp=pointcloud.ts,
                point_count=len(points),
                centroid_m=points.mean(axis=0).tolist() if len(points) else None,
                bounds_min_m=points.min(axis=0).tolist() if len(points) else None,
                bounds_max_m=points.max(axis=0).tolist() if len(points) else None,
                grasp_quality=self._last_grasp_quality,
            )
            self._grasp_candidates = candidates
            self._manipulation.show_grasp_proposals(candidates)
            if candidates.header.frame_id != self.config.planning_frame:
                return WorkflowOutcome.fail(
                    "GRASP_FRAME_MISMATCH",
                    f"Expected {self.config.planning_frame}, got {candidates.header.frame_id}",
                )
            if not candidates.candidates:
                if unreachable is not None:
                    continue
                failure = WorkflowOutcome.fail("INSUFFICIENT_GRASP_QUALITY", "No clear grasp found")
                failure.metadata["grasp_quality"] = self._last_grasp_quality
                unreachable = failure
                continue
            if group is None:
                group = self._gripper_group(planning_group)
                if group is None:
                    return WorkflowOutcome.fail(
                        "ROBOT_NOT_FOUND", "Gripper-capable planning group is missing or ambiguous"
                    )
                if failure := self._observation_failure(pointcloud) or self._before_pick_effect(object_id):
                    return failure
                if failure := self._open_gripper(group, "pre-grasp open"):
                    return failure
            for attempt, (rank, candidate, grasp, standoff, variant) in enumerate(options):
                if failure := self._observation_failure(pointcloud):
                    return failure
                metrics = quality["retained"][rank]
                contact_shell = round_shell if metrics.get("proposal_source") == "round_shell" else None
                pregrasp = self._offset_pose(grasp, standoff)
                logger.info(
                    "OpenYAM grasp target",
                    object_id=object_id,
                    rank=rank,
                    score=float(candidate.score),
                    grasp=self._pose_record(grasp),
                    pregrasp=self._pose_record(pregrasp),
                    variant=variant,
                    standoff_m=standoff,
                    planning_attempt=attempt,
                )
                feasibility = self._check_pick_candidate(pregrasp, grasp, group)
                if feasibility is None:
                    if failure := self._observation_failure(pointcloud) or self._before_pick_effect(object_id):
                        return failure
                    feasibility = self._manipulation.check_grasp_path(pregrasp, grasp, group)
                self._last_grasp_quality["planning"].append(
                    {
                        "batch": batch,
                        "rank": rank,
                        "variant": variant,
                        "standoff_m": standoff,
                        "success": feasibility.success,
                        "reason": feasibility.message,
                    }
                )
                if not feasibility.success:
                    logger.info(
                        "OpenYAM grasp path rejected",
                        object_id=object_id,
                        rank=rank,
                        reason=feasibility.message,
                    )
                    if start_pose_in_collision(feasibility.message):
                        return WorkflowOutcome.fail("PLANNING_FAILED", "Arm starts in collision")
                    if not grasp_path_unreachable(feasibility.message):
                        return feasibility
                    if unreachable is None or feasibility.metadata.get(
                        "completed_pick_legs", -1
                    ) >= unreachable.metadata.get("completed_pick_legs", -1):
                        unreachable = feasibility
                    continue
                if failure := self._observation_failure(pointcloud) or self._before_pick_effect(object_id):
                    self._manipulation.clear_planned_path()
                    return failure
                motion_started = True
                failure = self._move_checked_pregrasp(pregrasp, group, feasibility.metadata["plan_id"])
                attained = None
                corrected_target = None
                if failure is None:
                    attained, failure = self._approach_supported_contact(
                        pregrasp,
                        grasp,
                        group,
                        pointcloud,
                        scene,
                        raw_score=metrics["raw_score"],
                        historical_fallback=metrics.get("historical_fallback", False),
                        round_shell=contact_shell,
                    )
                    attained_quality = self._last_grasp_quality.get("attained_contact", {})
                    if (attained is not None and failure is not None
                            and failure.metadata.get("capture_missed") and not correction_attempted):
                        correction_attempted = True
                        attained, failure, corrected_target = self._correct_capture_contact(
                            object_id, attained, grasp, pregrasp, group, pointcloud, scene,
                            raw_score=metrics["raw_score"],
                            historical_fallback=metrics.get("historical_fallback", False),
                            original_failure=failure, round_shell=contact_shell,
                        )
                    correction_requested = (
                        failure.metadata.get("shell_contact_correction")
                        if failure is not None else
                        attained_quality.get("shell_contact_correction_preferred")
                        or attained_quality.get("shell_bite_depth_m", 0.0) > SHELL_PREFERRED_BITE_DEPTH_M
                    )
                    if (attained is not None and contact_shell is not None
                            and correction_requested and not correction_attempted):
                        correction_attempted = True
                        attained, failure, corrected_target = self._correct_shell_contact(
                            object_id, attained, grasp, pregrasp, group, pointcloud, scene, contact_shell,
                            raw_score=metrics["raw_score"],
                            historical_fallback=metrics.get("historical_fallback", False),
                            original_failure=failure,
                        )
                    if attained is not None and failure is not None and (
                        imbalance := failure.metadata.get("shell_recoverable_imbalance_m")
                    ) is not None:
                        logger.info("OpenYAM attempting off-center object grip", imbalance_m=imbalance)
                        failure = None
                if attained is not None and failure is None:
                    failure = self._check_attained_pick_path(grasp, attained, group)
                if failure is not None:
                    if attained is not None and (
                        failure.error_code == "CONTACT_NOT_SUPPORTED"
                        or "completed_pick_legs" in failure.metadata
                    ):
                        # Back out toward the already checked pregrasp. The
                        # planner still validates the reverse leg from feedback.
                        if retreat_failure := self._servo(
                            attained, pregrasp, group,
                            position_tolerance_m=self.config.transit_position_tolerance_m,
                        ):
                            return retreat_failure
                        self._last_grasp_leg = (pregrasp, attained, group)
                        rejected_contacts.append(grasp)
                        if len(rejected_contacts) >= self._rejected_contacts_per_observation:
                            return failure
                        unreachable = failure
                        motion_started = False
                        continue
                    if failure.error_code != "PLANNING_FAILED":
                        return failure
                    unreachable = failure
                    continue
                assert attained is not None
                target_grasp = grasp
                grasp = attained
                self._last_grasp_leg = (pregrasp, grasp, group)
                if failure := self._observation_failure(pointcloud) or self._before_pick_effect(object_id):
                    # The source can change while reaching contact. Clear the
                    # checked approach before the workflow scans and retries.
                    return self._retreat_changed_pickup(failure, grasp, pregrasp, group)
                if failure := self._close_stationary_and_verify(group, grasp):
                    if failure.error_code == "CANCELLED":
                        return failure
                    relative = pose_matrix(target_grasp)
                    relative[:3, 3] -= self._last_object_center
                    self._failed_grasps.append(relative)
                    # Only a confirmed empty close may trigger another automatic pick.
                    if not confirmed_empty_close(failure):
                        self._selected_object_id = object_id
                        self._selected_grasp = grasp
                        self._holding_object = True
                    return failure
                self._selected_object_id = object_id
                self._selected_grasp = grasp
                self._holding_object = True
                closed_feedback = self._hold_feedback(group)
                closed_reading = closed_feedback[1] if closed_feedback is not None else None
                lift_distance = self._pickup_lift_distance_m()
                lift = PoseStamped(
                    frame_id=grasp.frame_id,
                    position=grasp.position + Vector3(0, 0, lift_distance),
                    orientation=grasp.orientation,
                )
                lift_started = time.time()
                if failure := self._execute_loaded_lift(
                    grasp, lift, group, closed_reading,
                ):
                    return failure
                if failure := self._verify_lift(
                    group, closed_reading, lift_started=lift_started, attained_at=time.time(),
                ):
                    relative = pose_matrix(target_grasp)
                    relative[:3, 3] -= self._last_object_center
                    self._failed_grasps.append(relative)
                    return failure
                if contact_shell is not None:
                    # Remember the commanded correction whose attained
                    # contact was checked and whose grip survived the lift.
                    seed_pose = corrected_target if corrected_target is not None else target_grasp
                    self._remember_verified_shell_grasp(group, contact_shell, seed_pose, standoff)
                return WorkflowOutcome.ok(
                    "Pick complete",
                    object_id=object_id,
                    rank=rank,
                    score=candidate.score,
                    candidates=len(candidates.candidates),
                    grasp_quality=self._last_grasp_quality,
                    verification="encoder_pose_and_sustained_jaw_obstruction",
                    variant=variant,
                    standoff_m=standoff,
                )
        failure = retry_blocker or unreachable or WorkflowOutcome.fail(
            "PLANNING_FAILED", "No grasp candidate was reachable"
        )
        failure.metadata["planning"] = self._last_grasp_quality["planning"]
        return failure

    def pick_workflow(self, object_id: str, planning_group: str | None = None) -> WorkflowOutcome:
        """Pick with fresh, spatially associated retries after confirmed empty closes."""
        if self._holding_object:
            return WorkflowOutcome.fail(
                "ALREADY_HOLDING_OBJECT",
                "Resolve the held or uncertain object before starting another pick",
            )
        attempted_ids = [object_id]
        self._last_grasp_leg = None
        self._failed_grasps = []
        self._minimum_observation_ts = 0.0
        self._last_object_center = None
        quality_rescans = 0
        result = self._pick_once(object_id, planning_group)
        for _attempt in range(1, self.config.max_pick_attempts):
            if (
                self._holding_object
                or result.success
                or result.error_code
                not in {"GRASP_VERIFICATION_FAILED", "INSUFFICIENT_GRASP_QUALITY"}
            ):
                break
            if result.error_code == "GRASP_VERIFICATION_FAILED":
                back_off = self._back_off_after_failed_grasp()
                if back_off is not None:
                    back_off.metadata["original_failure"] = result.message
                    result = back_off
                    break
            else:
                quality_rescans += 1
                if quality_rescans > self.config.max_quality_rescans:
                    break
                self._minimum_observation_ts = time.time()
            # scan_objects processes the latest aligned RGB-D frame. Wait for
            # frames acquired after the arm has cleared the object, rather than
            # reusing the pre-grasp image that drove the failed attempt.
            object_name = self._objects.get(object_id, {}).get("name")
            if not object_name:
                result.metadata["retry_scan"] = "object label unavailable"
                break
            matches: list[dict[str, Any]] = []
            scan: WorkflowOutcome | None = None
            for _scan_attempt in range(self.config.max_detection_attempts):
                time.sleep(self.config.retry_frame_settle_s)
                scan = self.scan_workflow([object_name])
                matches = (
                    [
                        item
                        for item in scan.metadata.get("objects", [])
                        if item.get("name") == object_name and item.get("object_id")
                    ]
                    if scan.success
                    else []
                )
                if matches:
                    break
            if not matches:
                result.metadata["retry_scan"] = (
                    f"no {object_name} in {self.config.max_detection_attempts} fresh scans"
                    if scan is not None and scan.success
                    else "fresh scan failed"
                    if scan is None
                    else scan.message
                )
                break
            retry_id = self._retry_object(matches)
            if retry_id is None:
                result.metadata["retry_scan"] = (
                    "No unambiguous nearby match for the original object"
                )
                break
            object_id = retry_id
            attempted_ids.append(object_id)
            self._last_grasp_leg = None
            result = self._pick_once(object_id, planning_group)

        if result.success:
            result.metadata["grasp_attempts"] = len(attempted_ids)
            return result

        result.metadata["grasp_attempts"] = len(attempted_ids)
        result.metadata["attempted_object_ids"] = attempted_ids

        if self._holding_object or result.error_code != "GRASP_VERIFICATION_FAILED":
            return result

        # Exhausted empty closes still retreat along the completed insertion.
        if self._last_grasp_leg is not None:
            back_off = self._back_off_after_failed_grasp()
            result.metadata["folded_return"] = "completed" if back_off is None else back_off.message
            return result

        return result

    @skill(uses=[CAP_MOVEMENT])
    def pick_object(self, object_id: str, planning_group: str | None = None) -> SkillResult:
        """Pick using bounded package retries and measured contact checks."""
        return self.pick_workflow(object_id, planning_group).to_skill_result()

    @skill
    def scan_objects(self, names: list[str]) -> SkillResult:
        """Observe a fresh synchronized snapshot for the requested labels."""
        return self.scan_workflow(names).to_skill_result()

    def scan_workflow(self, names: list[str]) -> WorkflowOutcome:
        try:
            objects = self._scene.scan(names)
        except (LookupError, RuntimeError, ValueError) as exc:
            return WorkflowOutcome.fail("PERCEPTION_FAILED", str(exc))
        self._objects = {str(item["object_id"]): item for item in self._scene.get_objects()}
        return WorkflowOutcome.ok("Snapshot observed", objects=objects)

    def _open_gripper(self, planning_group: str, step: str) -> WorkflowOutcome | None:
        if not getattr(self, "_task_current", lambda: True)():
            return WorkflowOutcome.fail("CANCELLED", "Task retired before gripper effect")
        cfg = self.config.grasp_verification
        settle = self._command_and_settle(
            cfg.open_position, planning_group, arrival_tolerance=cfg.open_tolerance
        )
        reason = open_failure(settle, cfg)
        return None if reason is None else WorkflowOutcome.fail("GRIPPER_OPEN_FAILED", reason)
