"""Independent execution, session, following-tail, and safe-zero lifecycles."""

from __future__ import annotations

from collections import OrderedDict
from collections.abc import Callable, Sequence
from copy import copy
from dataclasses import dataclass, field
import math
import time
from typing import TYPE_CHECKING, Any, Literal, NamedTuple, TypedDict
import xml.etree.ElementTree as ET

from dimos.ar.manipulation.model import pose_error
from dimos.ar.manipulation.ports import ManipulationBackend
from dimos.ar.manipulation.protocol import ManipulationError
from dimos.ar.numeric import measurement_is_fresh, wrapped_angle
from dimos.manipulation.manipulation_spec import CommandResult
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.ar.manipulation.runtime import ManipulationRuntime

logger = setup_logger()

_TASK_ENDPOINT_HOLD_GRACE_S = 1.5
_TASK_ENDPOINT_SAMPLE_INTERVAL_S = 0.2
_TASK_ENDPOINT_SAMPLE_MAX_GAP_S = 0.05
_TASK_STATIONARY_ENDPOINT_RADIUS_M = 0.025
_TASK_STATIONARY_ENDPOINT_ANGLE_RAD = math.radians(8)


class EndpointSamplesUnavailableError(RuntimeError):
    """The optional early endpoint check could not obtain authoritative history."""


def _stationary_endpoint_failure(
    samples: Sequence[tuple[JointState, PoseStamped]], target: PoseStamped, now: float,
    feedback_max_age_s: float, after: float,
) -> str | None:
    """Explain a rejected encoder window from the current final-command hold."""
    if not samples:
        return "no samples"
    reason = "stationary window too short"
    settled_at = None
    previous: JointState | None = None
    lower: list[float] = []
    upper: list[float] = []
    for joints, pose in samples:
        if previous is not None and joints.ts <= previous.ts:
            if joints.ts < previous.ts:
                settled_at = previous = None
                reason = "out-of-order samples"
            continue
        distance, angle = pose_error(pose, target)
        invalid = None
        if joints.ts <= after or not measurement_is_fresh(joints.ts, now, feedback_max_age_s):
            invalid = "sample outside feedback window"
        elif not (
            distance <= _TASK_STATIONARY_ENDPOINT_RADIUS_M
            and angle <= _TASK_STATIONARY_ENDPOINT_ANGLE_RAD
        ):
            invalid = "sample outside endpoint range"
        elif not (
            joints.name and len(joints.name) == len(joints.position) == len(joints.velocity)
            and all(math.isfinite(value) for value in (*joints.position, *joints.velocity))
        ):
            invalid = "joint feedback incomplete"
        elif any(abs(value) > 0.04 for value in joints.velocity):
            invalid = "joint velocity too high"
        if invalid is not None:
            reason = invalid
            settled_at = None
        else:
            if settled_at is not None and previous is not None:
                if (
                    previous.name != joints.name
                    or joints.ts - previous.ts > _TASK_ENDPOINT_SAMPLE_MAX_GAP_S
                ):
                    reason = "feedback gap"
                    settled_at = None
                else:
                    lower = [min(a, b) for a, b in zip(lower, joints.position, strict=True)]
                    upper = [max(a, b) for a, b in zip(upper, joints.position, strict=True)]
                    if any(high - low > 0.004 for low, high in zip(lower, upper, strict=True)):
                        reason = "joint position span too large"
                        settled_at = None
            if settled_at is None:
                settled_at = joints.ts
                lower = list(joints.position)
                upper = list(joints.position)
        previous = joints
    if previous is not None and not measurement_is_fresh(
        previous.ts, now, _TASK_ENDPOINT_SAMPLE_MAX_GAP_S,
    ):
        return "latest sample too old"
    if previous is not None and settled_at is not None and (
        previous.ts - settled_at >= _TASK_ENDPOINT_SAMPLE_INTERVAL_S
    ):
        return None
    return reason


@dataclass(frozen=True)
class OperationOutcome:
    id: str
    status: Literal["completed", "failed"]
    phase: str
    message: str | None = None
    endpoint_hold_wall_since: float | None = None
    task_id: str | None = None
    task_generation: int | None = None
    group: str | None = None


class TrajectorySample(TypedDict):
    time: float
    positions: list[float]


class PlanPreview(TypedDict, total=False):
    task_id: str
    task_generation: int
    scene_revision: int
    attachment_revision: int
    model_signature: str
    status: str
    group_id: str
    target_revision: int
    plan_id: str
    joint_names: list[str]
    trajectory: list[TrajectorySample]
    duration: float
    pose: dict[str, Any] | None
    final_gripper: float


class DeferredGripper(NamedTuple):
    group: str
    value: float
    endpoint: dict[str, float]


class FollowingTarget(NamedTuple):
    group: str
    body: dict[str, Any]
    joints: dict[str, float] | None
    target_revision: int


@dataclass(frozen=True)
class CachedEvaluation:
    group_id: str
    target_revision: int
    joints: dict[str, float]
    pose: dict[str, Any] | None

    def wire(self) -> dict[str, Any]:
        return {
            "group_id": self.group_id,
            "target_revision": self.target_revision,
            "joints": self.joints,
            "pose": self.pose,
        }


class NativeAdmission(NamedTuple):
    action: str
    generation: int


class TargetRetirement(NamedTuple):
    epoch: str
    revision: int


@dataclass
class ActiveOperation:
    id: str
    kind: Literal["executing", "resetting", "parking"] | None = None
    admitting: bool = False
    final_gripper: DeferredGripper | None = None
    gripper_completion_at: float | None = None
    phase: str = "motion"
    endpoint_pose: Any = None
    group: str | None = None
    started_at: float | None = None
    settled_at: float | None = None
    stalled_at: float | None = None
    progress_pose: tuple[float, float] | None = None
    last_measurement_ts: float | None = None
    last_diagnostic_at: float = 0.0
    endpoint_hold_since: float | None = None
    endpoint_hold_wall_since: float | None = None
    last_endpoint_observed_at: float | None = None
    stationary_failure: str = "no eligible endpoint check"
    stationary_read_ms: float | None = None


@dataclass
class ManipulationOperation:
    """One optional active lifecycle, independent of its plan and terminal outcome."""

    active: ActiveOperation | None = None
    plan: PlanPreview | None = None
    outcome: OperationOutcome | None = None

    @property
    def id(self) -> str | None:
        return self.active.id if self.active else None

    @property
    def kind(self) -> Literal["executing", "resetting", "parking"] | None:
        return self.active.kind if self.active else None

    @property
    def admitting(self) -> bool:
        return self.active.admitting if self.active else False

    @property
    def phase(self) -> str | None:
        return self.active.phase if self.active else None

    def begin(
        self,
        operation_id: str,
        kind: Literal["executing", "resetting", "parking"] | None = None,
        *,
        admitting: bool = False,
    ) -> ActiveOperation:
        self.active = ActiveOperation(operation_id, kind, admitting)
        return self.active

    def confirm_execution(
        self, group: str, endpoint_pose: Any, endpoint: dict[str, float], *, now: float
    ) -> None:
        assert self.active is not None
        self.outcome = None
        self.active = ActiveOperation(
            self.active.id,
            "executing",
            group=group,
            endpoint_pose=endpoint_pose,
            started_at=now,
            final_gripper=DeferredGripper(group, self.plan["final_gripper"], endpoint)
            if self.plan is not None and "final_gripper" in self.plan
            else None,
        )

    def reject_execution(self) -> None:
        plan = self.plan
        self.clear()
        self.plan = plan

    def clear(self) -> None:
        self.active = None
        self.plan = None
        self.outcome = None

    def copy_for_observation(self) -> ManipulationOperation:
        # Native readback can block. Progress is committed by the runtime only
        # when its generation and operation identity still match.
        return ManipulationOperation(copy(self.active), self.plan, self.outcome)

    @property
    def published_phase(self) -> str | None:
        return self.phase if self.id is not None else self.outcome.phase if self.outcome else None

    @property
    def completed_id(self) -> str | None:
        return self.outcome.id if self.outcome and self.outcome.status == "completed" else None

    @property
    def failed_id(self) -> str | None:
        return self.outcome.id if self.outcome and self.outcome.status == "failed" else None

    @property
    def gripper_error(self) -> str | None:
        return self.outcome.message if self.outcome else None

    def finish(self, status: Literal["completed", "failed"], message: str | None = None) -> bool:
        assert self.active is not None
        outcome = OperationOutcome(
            self.active.id, status, self.active.phase, message,
            self.active.endpoint_hold_wall_since,
            self.plan.get("task_id") if self.plan else None,
            self.plan.get("task_generation") if self.plan else None,
            self.active.group,
        )
        self.clear()
        self.outcome = outcome
        logger.info(
            "Arm operation finished",
            operation_id=outcome.id,
            status=status,
            phase=outcome.phase,
            message=message,
        )
        return True

    def advance(
        self, backend: ManipulationBackend, *, stopped: bool, feedback_max_age_s: float,
        task_endpoint_samples: Callable[
            [str, float], Sequence[tuple[JointState, PoseStamped]]
        ] | None = None,
        gripper_effect: Callable[[str, float], CommandResult] | None = None,
    ) -> bool:
        operation = self.active
        if operation is None or operation.admitting or operation.kind in {"resetting", "parking"}:
            return False
        state = backend.get_state()
        execution = state.execution_status.name
        task_motion = bool(self.plan and self.plan.get("task_id"))
        if execution == "UNCERTAIN" or (task_motion and execution == "FAULT"):
            return False
        active = execution in {"ACCEPTED", "EXECUTING"}
        now = time.monotonic()
        duration = 0.0 if self.plan is None else self.plan.get("duration", 0.0)
        elapsed = None if operation.started_at is None else now - operation.started_at
        # Allow a full trajectory at the supported 50% thermal derate,
        # plus endpoint holding and observation slack.
        task_timed_out = (
            task_motion and not stopped and elapsed is not None
            and elapsed >= 2 * duration + _TASK_ENDPOINT_HOLD_GRACE_S + 1.0
        )
        if execution == "IDLE" or (task_motion and execution == "NO_EXECUTION"):
            if task_timed_out and operation.phase == "motion":
                return self.finish("failed", "Native trajectory stopped without completion")
            return False
        endpoint_holding, endpoint_observed_at = backend.endpoint_status
        if task_motion:
            endpoint_holding = (
                endpoint_holding
                and operation.started_at is not None
                and operation.started_at <= endpoint_observed_at
                and 0 <= now - endpoint_observed_at <= feedback_max_age_s
            )
            if endpoint_holding:
                last_endpoint = operation.last_endpoint_observed_at
                if last_endpoint is None or endpoint_observed_at - last_endpoint > feedback_max_age_s:
                    operation.endpoint_hold_since = endpoint_observed_at
                    operation.endpoint_hold_wall_since = time.time() - (now - endpoint_observed_at)
                operation.last_endpoint_observed_at = endpoint_observed_at
            elif execution != "COMPLETED":
                operation.endpoint_hold_since = None
                operation.endpoint_hold_wall_since = None
                operation.last_endpoint_observed_at = None
        observed = state.groups.get(operation.group) if operation.group else None
        pose = observed.end_effector_pose if observed else None
        target = operation.endpoint_pose
        near = False
        distance = angle = None
        if (
            observed is not None
            and target is not None
            and pose is not None
            and observed.joints is not None
            and measurement_is_fresh(observed.joints.ts, time.time(), feedback_max_age_s)
        ):
            distance, angle = pose_error(pose, target)
            near = distance <= 0.030 and angle <= math.radians(8)
        eligible = (
            near
            and not stopped
            and elapsed is not None
            and elapsed >= duration * 0.95
        )
        operation.settled_at = (
            (operation.settled_at if operation.settled_at is not None else now)
            if eligible
            else None
        )
        measurement_ts = observed.joints.ts if observed and observed.joints else None
        new_measurement = measurement_ts is not None and (
            operation.last_measurement_ts is None or measurement_ts > operation.last_measurement_ts
        )
        operation.last_measurement_ts = measurement_ts
        if now - operation.last_diagnostic_at >= 1:
            operation.last_diagnostic_at = now
            logger.debug(
                "Arm completion check",
                operation_id=operation.id,
                distance_m=distance,
                orientation_rad=angle,
                settled_at=operation.settled_at,
                measurement_ts=measurement_ts,
                execution=execution,
            )

        pose_settled = (
            new_measurement
            and operation.settled_at is not None
            and now - operation.settled_at >= 0.5
        )
        completed = execution == "COMPLETED"
        stationary_endpoint = False
        hold_since = operation.endpoint_hold_since
        hold_age = None if hold_since is None else now - hold_since
        within_endpoint_range = (
            distance is not None and distance <= _TASK_STATIONARY_ENDPOINT_RADIUS_M
            and angle is not None and angle <= _TASK_STATIONARY_ENDPOINT_ANGLE_RAD
        )
        if (
            task_motion and operation.phase == "motion" and eligible and new_measurement
            and (active or completed) and hold_age is not None
            and hold_age >= _TASK_ENDPOINT_SAMPLE_INTERVAL_S
            and operation.group is not None and target is not None
            and within_endpoint_range and task_endpoint_samples is not None
        ):
            wall_now = time.time()
            after = wall_now - min(hold_age, feedback_max_age_s)
            read_started = time.monotonic()
            try:
                samples = task_endpoint_samples(operation.group, after)
                operation.stationary_read_ms = (time.monotonic() - read_started) * 1000
                failure = _stationary_endpoint_failure(
                    samples, target, time.time(), feedback_max_age_s, after,
                )
            except EndpointSamplesUnavailableError as exc:
                failure = str(exc)
            except (AttributeError, TypeError, ValueError, RuntimeError, OSError):
                # Native completion and its watchdog remain available.
                failure = "invalid measured history"
            stationary_endpoint = failure is None
            if failure is not None:
                operation.stationary_failure = failure
        elif task_motion and hold_age is not None and pose_settled and not within_endpoint_range:
            operation.stationary_failure = "endpoint outside range"

        arrived = stationary_endpoint or pose_settled
        if task_timed_out and operation.phase == "motion" and completed and not arrived:
            return self.finish("failed", "Endpoint feedback did not confirm arrival")

        final_phase = endpoint_holding or completed
        if (
            final_phase
            and new_measurement
            and distance is not None
            and angle is not None
            and not near
        ):
            previous = operation.progress_pose
            if (
                previous is None
                or previous[0] - distance >= 0.002
                or previous[1] - angle >= math.radians(0.5)
            ):
                operation.progress_pose = (distance, angle)
                operation.stalled_at = now
            elif operation.stalled_at is not None and now - operation.stalled_at >= 2:
                if task_motion and completed:
                    return self.finish("failed", "Target not reached")
                receipt = backend.cancel()
                if receipt.status.name not in {"UNCERTAIN", "FAULT"}:
                    return self.finish("failed", "Target not reached")
        if (
            operation.phase == "motion"
            and not active
            and execution in {"ABORTED", "FAULT", "FAILED", "CANCELLED"}
        ):
            return self.finish("failed", "Target not reached")
        if (
            operation.phase == "motion"
            and completed
            and (target is not None or task_motion)
            and not arrived
        ):
            return False
        if operation.phase == "motion":
            if active:
                if task_motion:
                    near_pose_fallback = stationary_endpoint or (
                        pose_settled
                        and hold_age is not None
                        and hold_age >= _TASK_ENDPOINT_HOLD_GRACE_S
                    )
                    if stopped or (not near_pose_fallback and not task_timed_out):
                        return False
                    receipt = backend.cancel()
                    status = receipt.status.name
                    if stationary_endpoint and status != "COMPLETED":
                        operation.stationary_failure = f"native receipt {status.lower()}"
                    if status not in {"COMPLETED", "ABORTED", "NO_EXECUTION", "IDLE"}:
                        return False
                    if not near_pose_fallback or status != "COMPLETED":
                        return self.finish("failed", "Trajectory completion timed out")
                    logger.warning(
                        "Arm task completed by near-pose fallback",
                        operation_id=operation.id,
                        hold_age_s=hold_age,
                        distance_m=distance,
                        orientation_rad=angle,
                        stationary_feedback=stationary_endpoint,
                        stationary_failure=None if stationary_endpoint else operation.stationary_failure,
                        stationary_read_ms=operation.stationary_read_ms,
                    )
                else:
                    if not pose_settled:
                        return False
                    receipt = backend.cancel()
                    if receipt.status.name in {"UNCERTAIN", "FAULT"}:
                        return False
                completed = True
            if not completed or stopped:
                return False
            if operation.final_gripper is None:
                return self.finish("completed")
            operation.phase = "gripper"
            operation.gripper_completion_at = now
        deferred = operation.final_gripper
        if deferred is None or stopped:
            return False
        group, value, endpoint = deferred
        observed = state.groups.get(group)
        if (
            observed
            and observed.joints
            and measurement_is_fresh(observed.joints.ts, time.time(), feedback_max_age_s)
        ):
            actual = dict(zip(observed.joints.name, observed.joints.position, strict=True))
            confirmed = (
                near
                if target is not None
                else all(abs(actual.get(j, float("inf")) - q) <= 0.02 for j, q in endpoint.items())
            )
            if confirmed:
                # Command acknowledgement is the gripper outcome. Closing on an object
                # cannot require measured opening to reach zero. Retire before calling
                # the bridge so repeated polling cannot send the action twice.
                operation.final_gripper = None
                accepted = backend.gripper_target
                current = (
                    accepted
                    if isinstance(accepted, (int, float))
                    else getattr(observed, "gripper_position", None)
                )
                if not isinstance(current, (int, float)) or abs(current - value) > 0.02:
                    try:
                        command = (
                            gripper_effect(group, value) if gripper_effect is not None
                            else backend.set_gripper_position(value, planning_group=group)
                        )
                    except Exception as exc:  # noqa: BLE001 — uncertain hardware RPCs must not be retried
                        return self.finish("failed", f"Gripper acknowledgement failed: {exc}")
                    if command.status.name != "SUCCEEDED":
                        return self.finish("failed", command.message or "Gripper command rejected")
                return self.finish("completed")
        if (
            operation.gripper_completion_at is not None
            and now - operation.gripper_completion_at >= 2
        ):
            return self.finish("failed", "Gripper action skipped: endpoint not confirmed")
        return False


@dataclass
class ManipulationSession:
    owner: str | None = None
    group_id: str | None = None
    token: str | None = None
    sequence: int = -1
    updated_at: float = 0.0
    target_key: tuple[float, ...] | None = None
    rejected_key: tuple[float, ...] | None = None
    generation: int = 0
    retired: OrderedDict[str, None] = field(default_factory=OrderedDict)
    cancelling: bool = False
    stopped: bool = False
    stop_confirmed: bool = True
    shutdown: bool = False
    quiesced: bool = False

    def claim(self, client_id: str, group: str) -> None:
        self.owner, self.group_id = client_id, group

    def acquire_following(self, client_id: str, group: str, token: str, *, now: float) -> None:
        self.claim(client_id, group)
        self.token = token
        self.sequence = -1
        self.updated_at = now

    def accept_sample(self, sequence: int, target_key: tuple[float, ...], *, now: float) -> None:
        self.sequence = sequence
        self.updated_at = now
        self.target_key = target_key

    def latch_stop(self, *, confirmed: bool = False) -> None:
        self.stopped = True
        self.stop_confirmed = confirmed

    def begin_cancel(self) -> bool:
        was_stopped = self.stopped
        self.latch_stop()
        self.cancelling = True
        return was_stopped

    def finish_cancel(self, generation: int, *, was_stopped: bool, confirmed: bool) -> bool:
        if generation != self.generation:
            return False
        self.stop_confirmed = confirmed
        self.stopped = was_stopped or not confirmed
        return True

    def request_shutdown(self) -> None:
        self.shutdown = True

    def confirm_quiesced(self, generation: int) -> bool:
        if generation != self.generation:
            return False
        self.quiesced = True
        return True

    def confirm_stop(self, generation: int, *, confirmed: bool) -> bool:
        if generation != self.generation:
            return False
        self.stop_confirmed = confirmed
        return True

    def resume(self) -> None:
        self.stopped = False

    def release_owner(self) -> None:
        self.owner = None
        self.group_id = None

    def retire_client(self, client_id: str) -> None:
        self.retired[client_id] = None
        self.retired.move_to_end(client_id)
        # The native authority fence rejects old queued envelopes independently.
        while len(self.retired) > 256:
            self.retired.popitem(last=False)

    def retire(self) -> None:
        self.generation += 1
        self.target_key = self.rejected_key = None
        self.token = None
        self.owner = None
        self.group_id = None


@dataclass
class FollowingTail:
    generation: int
    group_id: str
    target_revision: int
    epoch: str
    body: dict[str, Any]
    joints: dict[str, float] | None
    started_at: float
    refreshed_at: float = float("-inf")
    joint_tolerance: float = 0.02
    settled_at: float | None = None
    last_measurement: float | None = None
    target_pose: Any = None
    continuous_joints: frozenset[str] = frozenset()
    last_joints: dict[str, float] | None = None
    stalled_at: float | None = None
    progress_error: tuple[float, float] | None = None

    def wire(self) -> dict[str, Any]:
        return {
            "generation": self.generation,
            "group_id": self.group_id,
            "target_revision": self.target_revision,
            "status": "finishing",
            "position": list(self.body["position"]),
            "orientation": list(self.body["orientation"]),
            "speed_scale": self.body["speed_scale"],
            **({"joints": dict(self.joints)} if self.joints is not None else {}),
        }

    def arrived(self, observation: Any, *, now: float) -> bool:
        stamp = float(observation.joints.ts)
        if self.last_measurement is not None and stamp <= self.last_measurement:
            return False
        previous_stamp = self.last_measurement
        previous_joints = self.last_joints
        self.last_measurement = stamp
        actual = dict(zip(observation.joints.name, observation.joints.position, strict=True))
        self.last_joints = actual
        velocities = getattr(observation.joints, "velocity", None)
        if velocities and len(velocities) == len(actual):
            stationary = all(math.isfinite(v) and abs(v) <= 0.05 for v in velocities)
        else:
            stationary = (
                previous_stamp is not None
                and previous_joints is not None
                and all(
                    name in previous_joints
                    and math.isfinite(value)
                    and abs(self.joint_delta(name, value, previous_joints[name]))
                    / (stamp - previous_stamp)
                    <= 0.05
                    for name, value in actual.items()
                )
            )
        stationary = bool(actual) and all(math.isfinite(v) for v in actual.values()) and stationary
        pose = getattr(observation, "end_effector_pose", None)
        if pose is not None and self.target_pose is not None:
            distance, angle = pose_error(pose, self.target_pose)
            close = distance <= 0.025 and angle <= math.radians(8)
            error = (distance, angle)
        else:
            delta = max(
                (
                    abs(self.joint_delta(name, actual.get(name, float("inf")), value))
                    for name, value in (self.joints or {}).items()
                ),
                default=float("inf"),
            )
            close = math.isfinite(delta) and delta <= self.joint_tolerance
            error = (delta, 0.0)
        if stationary and not close:
            previous_error = self.progress_error
            if (
                self.stalled_at is None
                or previous_error is None
                or previous_error[0] - error[0] >= 0.002
                or previous_error[1] - error[1] >= math.radians(0.5)
            ):
                self.stalled_at = now
                self.progress_error = error
        else:
            self.stalled_at = None
            self.progress_error = None
        self.settled_at = (
            (self.settled_at if self.settled_at is not None else now)
            if close and stationary
            else None
        )
        return self.settled_at is not None and now - self.settled_at >= 0.5

    def stalled(self, *, now: float) -> bool:
        return self.stalled_at is not None and now - self.stalled_at >= 2

    def joint_delta(self, name: str, current: float, expected: float) -> float:
        delta = current - expected
        if name in self.continuous_joints and math.isfinite(delta):
            return wrapped_angle(delta)
        return delta


def limit_clamped_zero_target(model_xml: str, joints: list[str]) -> JointState:
    bounds = {
        j.attrib["name"]: dict(limit.attrib)
        for j in ET.fromstring(model_xml).findall("joint")
        if (limit := j.find("limit")) is not None
    }
    positions = [
        max(
            float(bounds[n]["lower"]) + math.radians(3),
            min(0.0, float(bounds[n]["upper"]) - math.radians(3)),
        )
        if bounds.get(n) is not None
        else 0.0
        for n in joints
    ]
    return JointState(name=joints, position=positions)


class StationaryJointWindow:
    """Continuous, distinct acquisitions with bounded travel for every encoder."""

    def __init__(self) -> None:
        self.first = self.latest = -math.inf
        self.names: tuple[str, ...] = ()
        self.lower: list[float] = []
        self.upper: list[float] = []
        self.min_speeds: list[float] = []
        self.max_speeds: list[float] = []

    def observe(self, sample: JointState, *, check_velocity: bool = False) -> bool:
        names = tuple(sample.name)
        positions = sample.position
        speeds = sample.velocity if check_velocity else []
        if (
            not names or len(positions) != len(names)
            or (check_velocity and len(speeds) != len(names))
            or not math.isfinite(sample.ts)
            or not all(math.isfinite(value) for value in (*positions, *speeds))
        ):
            self.names = ()
            return False
        if names == self.names and sample.ts == self.latest:
            return False
        if names == self.names and 0 < sample.ts - self.latest <= .1:
            self.lower = list(map(min, self.lower, positions))
            self.upper = list(map(max, self.upper, positions))
            self.min_speeds = list(map(min, self.min_speeds, speeds))
            self.max_speeds = list(map(max, self.max_speeds, speeds))
            self.latest = sample.ts
            if all(high - low <= .004 for low, high in zip(self.lower, self.upper, strict=True)):
                # A wrist holding one encoder band can report alternating rates.
                # Sustained one-way speed remains evidence of actual motion.
                return sample.ts - self.first >= .2 and all(
                    low < .04 and high > -.04
                    for low, high in zip(self.min_speeds, self.max_speeds, strict=True)
                )
        self.names = names
        self.first = self.latest = sample.ts
        self.lower = list(positions)
        self.upper = list(positions)
        self.min_speeds = list(speeds)
        self.max_speeds = list(speeds)
        return False


class JointZeroOperation:
    def __init__(self, runtime: ManipulationRuntime) -> None:
        self.runtime = runtime

    def target(self, group: str) -> JointState:
        runtime = self.runtime
        definition = next(g for g in runtime.adapter.list_planning_groups() if g.id == group)
        joints = list(definition.joint_names)
        return limit_clamped_zero_target(runtime.config.model.model.load().xml, joints)

    def stop_at_supported_reset(self, client_id: str, group: str) -> dict[str, Any]:
        """Quiesce a supported arm in place. WebXR Reset owns recovery motion."""
        runtime = self.runtime
        if runtime.quiesced:
            return {"status": "completed", "message": "Arm already quiescent", "quiescent": True}
        target = self.target(group)
        expected = dict(zip(target.name, target.position, strict=True))
        generation = runtime.begin_zero(client_id, group, True)
        try:
            started = time.monotonic()
            window = StationaryJointWindow()
            while time.monotonic() - started < 1:
                runtime.require_zero_current(generation)
                protection = runtime.adapter.protection
                if protection.get("state") in {"paused", "fault"}:
                    raise ManipulationError(
                        "protection", str(protection.get("reason") or "Controller protection active"),
                    )
                state = runtime.adapter.get_state()
                observed = runtime.fresh(group, state=state).joints
                assert observed is not None
                runtime.adapter.module.require_reset_release(group)
                positions = dict(zip(observed.name, observed.position, strict=True))
                if (
                    state.execution_status.name not in {
                        "IDLE", "COMPLETED", "ABORTED", "REJECTED", "NO_PLAN", "NO_EXECUTION",
                    }
                    or not all(
                        abs(positions.get(name, float("inf")) - angle)
                        <= runtime.config.joint_arrival_tolerance_rad
                        for name, angle in expected.items()
                    )
                ):
                    break
                if window.observe(observed, check_velocity=True):
                    with runtime._effect_dispatch:
                        runtime.quiesce_zero(generation)
                    return {
                        "status": "completed", "message": "Arm quiescent at supported Reset",
                        "quiescent": True,
                    }
                time.sleep(0.025)
            raise ManipulationError("reset_required", "Command WebXR Reset before launcher Stop")
        finally:
            runtime.finish_zero(generation)

    def run(self, client_id: str, group: str, speed: float, shutdown: bool) -> dict[str, Any]:
        runtime = self.runtime
        tolerance = runtime.config.joint_arrival_tolerance_rad
        skipped = runtime.skip_zero(shutdown)
        if skipped is not None:
            return skipped
        epoch = runtime.begin_zero(client_id, group, shutdown)

        def require_current() -> None:
            runtime.require_zero_current(epoch)

        operation_deadline = time.monotonic() + 55
        try:
            require_current()
            runtime.clear_following()
            require_current()
            ready = runtime.adapter.reset()
            runtime.confirm_zero_reset(epoch, ready)
            target = self.target(group)
            joints = target.name
            positions = target.position
            expected = dict(zip(joints, positions, strict=True))
            logger.info("Safe zero target", joints=expected)
            # An arm already at zero needs only new settled observations, no new trajectory.
            observed = runtime.fresh(group)
            actual = dict(zip(observed.joints.name, observed.joints.position, strict=True))
            already_zero = all(
                abs(actual.get(name, float("inf")) - expected[name]) <= tolerance for name in joints
            )
            planned = (
                None
                if already_zero
                else runtime.adapter.plan_to_joints(
                    {group: target}, speed_scale=min(speed, 0.2) if shutdown else speed
                )
            )
            require_current()
            if planned is not None and (not planned.succeeded or planned.plan is None):
                raise ValueError(planned.message)
            if planned is not None:
                plan_id = planned.plan.plan_id
                result = runtime.dispatch_motion(
                    epoch, lambda: runtime.adapter.execute(blocking=False, plan_id=plan_id),
                )
                require_current()
                if result.status.name not in {"ACCEPTED", "COMPLETED", "SUCCEEDED"}:
                    raise ValueError(result.message)
            started = time.monotonic()
            nominal_end = started + (planned.plan.trajectory.duration if planned is not None else 0)
            deadline = min(operation_deadline, nominal_end + 3.0)
            settled: float | None = None
            last_measurement = float("-inf")
            last_log = float("-inf")
            while time.monotonic() < deadline:
                require_current()
                observed = runtime.fresh(group)
                actual = dict(zip(observed.joints.name, observed.joints.position, strict=True))
                now = time.monotonic()
                if now - last_log >= 0.5:
                    worst = max(
                        joints,
                        key=lambda name: abs(actual.get(name, float("inf")) - expected[name]),
                    )
                    logger.info(
                        "Arm settling",
                        operation=runtime.operation.kind,
                        elapsed_s=round(now - started, 2),
                        joint=worst,
                        error_rad=round(abs(actual.get(worst, float("inf")) - expected[worst]), 4),
                        feedback_age_s=round(time.time() - observed.joints.ts, 3),
                    )
                    last_log = now
                if not already_zero and runtime.adapter.get_state().execution_status.name in {
                    "FAULT",
                    "UNCERTAIN",
                    "ABORTED",
                    "REJECTED",
                }:
                    raise ManipulationError("rejected", "Zero trajectory failed")
                # Repeated publication of one cached sample must not establish settling.
                if observed.joints.ts > last_measurement:
                    last_measurement = observed.joints.ts
                    if now >= nominal_end and all(
                        abs(actual.get(name, float("inf")) - expected[name]) <= tolerance
                        for name in joints
                    ):
                        if settled is None:
                            settled = now
                        if now - settled >= 0.5:
                            require_current()
                            ready = runtime.adapter.reset()
                            runtime.confirm_zero_reset(epoch, ready)
                            if shutdown:
                                runtime.quiesce_zero(epoch)
                            else:
                                runtime.record_reset(epoch, group, expected)
                            return {
                                "status": "completed",
                                "message": "Zero pose confirmed",
                                "quiescent": runtime.session.quiesced,
                            }
                    else:
                        settled = None
                time.sleep(0.05)
            worst = max(
                joints, key=lambda name: abs(actual.get(name, float("inf")) - expected[name])
            )
            raise ValueError(
                f"Zero pose not confirmed: {worst} error "
                f"{abs(actual.get(worst, float('inf')) - expected[worst]):.4f} rad "
                f"(tolerance {tolerance:.4f} rad); settling deadline reached"
            )
        except Exception:
            runtime.fail_zero(epoch)
            raise
        finally:
            runtime.finish_zero(epoch)
