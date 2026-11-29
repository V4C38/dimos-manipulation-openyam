"""Robot-wide interaction authority and exact shared navigation facts.

All methods belong to ARModule's event loop. Rendering prediction/interpolation
never enters this owner. The injected clock is a monotonic sample timeline, not
robot odometry or headset exposure time.
"""

from __future__ import annotations

from collections import OrderedDict
from collections.abc import Callable
from dataclasses import dataclass, replace
import math
import time
from typing import Any, Literal, cast
from uuid import uuid4

from dimos.ar.manipulation.protocol import ManipulationRequest
from dimos.ar.numeric import (
    finite_number,
    finite_vector,
    nonnegative_integer,
    quaternion_yaw,
    required_identifier,
    wrapped_angle,
)
from dimos.ar.spatial import Matrix, transform_pose

LEASE_DURATION_S = 0.5
MAX_REQUESTS_PER_CLIENT = 128
NAV_PREVIEW_POSITION_TOLERANCE_M = 0.2
NAV_PREVIEW_YAW_TOLERANCE_RAD = math.radians(15)
InteractionKind = Literal[
    "live",
    "navigation_planning",
    "joystick",
    "manipulation_planning",
    "manipulation_following",
    "object_placement",
]
InteractionMode = Literal["manual", "agent"]
InteractionAction = Literal[
    "acquire",
    "takeover",
    "renew",
    "update",
    "release",
    "confirm",
    "cancel",
    "cancel_acquire",
    "cancel_navigation",
    "snapshot",
    "mode",
]


NAVIGATION_MAP_SOURCE = "navigation-map"


@dataclass(frozen=True)
class NavigationMapTarget:
    position: tuple[float, float]
    odom_reference_id: str
    source_generation: int


@dataclass(frozen=True)
class InteractionRequest:
    request_id: str
    action: InteractionAction
    epoch: str | None = None
    acquisition_id: str | None = None
    lease_id: str | None = None
    sequence: int | None = None
    kind: InteractionKind | None = None
    source_id: str | None = None
    position: tuple[float, float, float] | None = None
    orientation: tuple[float, float, float, float] | None = None
    mode: InteractionMode | None = None
    group_id: str | None = None
    speed_scale: float | None = None
    gripper: float | None = None
    goal_ts: float | None = None
    map_target: NavigationMapTarget | None = None
    object_id: str | None = None


@dataclass(frozen=True)
class Authority:
    client_id: str
    source_id: str
    acquisition_id: str
    lease_id: str
    kind: InteractionKind
    held: bool
    expires_at: float
    sequence: int = -1
    group_id: str | None = None
    object_id: str | None = None

    def wire(self) -> dict[str, Any]:
        return dict(self.__dict__)


@dataclass(frozen=True)
class SharedTarget:
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    revision: int
    phase: Literal["draft", "live", "committed", "staged"]
    sample_ts: float
    sequence: int
    domain: Literal["navigation", "manipulation", "object"] = "navigation"
    group_id: str | None = None
    speed_scale: float = 0.5
    gripper: float | None = None
    object_id: str | None = None

    def wire(self) -> dict[str, Any]:
        return {
            **{key: value for key, value in self.__dict__.items() if value is not None},
            "position": list(self.position),
            "orientation": list(self.orientation),
        }


@dataclass(frozen=True)
class InteractionResult:
    request_id: str
    status: Literal["accepted", "busy", "stale", "rejected"]
    code: str
    epoch: str
    revision: int
    lease_id: str | None = None

    def wire(self) -> dict[str, Any]:
        body = {"type": "interaction_result", **self.__dict__}
        if self.lease_id is None:
            del body["lease_id"]
        return body


class InteractionCoordinator:
    def __init__(
        self,
        *,
        clock: Callable[[], float] = time.monotonic,
        lease_duration_s: float = LEASE_DURATION_S,
    ) -> None:
        if not math.isfinite(lease_duration_s) or lease_duration_s <= 0:
            raise ValueError("lease duration must be finite and positive")
        self._clock = clock
        self._lease_duration = lease_duration_s
        self.epoch = uuid4().hex
        self._revision = 0
        self._mode: InteractionMode = "manual"
        self._authority: Authority | None = None
        self._spatial_authority: Authority | None = None
        self._targets: dict[tuple[str, str | None], SharedTarget] = {}
        self._active_target_key: tuple[str, str | None] | None = None
        self.preview: dict[str, Any] | None = None
        self._preview_aim: tuple[float, float, float, float] | None = None
        self.active_goal: dict[str, Any] | None = None
        self._pending_arm_motion: dict[str, tuple[str, int]] = {}
        self._arm_uncertain = False
        self._arm_stop_pending: tuple[str, int] | None = None
        self._arm_native_busy = False
        self._arm_retired_motion: tuple[str, int] | None = None
        self._agent_busy = False
        self._takeover: tuple[str, InteractionRequest] | None = None
        self.following_tail: dict[str, Any] | None = None
        self._tail_floor = 0
        self._clients: set[str] = set()
        self._requests: dict[str, OrderedDict[str, InteractionResult]] = {}
        self._cancelled: dict[str, OrderedDict[str, None]] = {}
        self._acquisitions: dict[str, OrderedDict[str, str]] = {}
        self._retired: list[tuple[Authority, str]] = []
        self._staged_objects: dict[str, tuple[str, SharedTarget, str]] = {}
        # Consumed revisions are independent of the bounded transport request cache.
        self._consumed_objects: dict[tuple[str, str, int], str] = {}
        self._object_admissions: dict[tuple[str, str, int], tuple[str, dict[str, Any]]] = {}

    @property
    def target(self) -> SharedTarget | None:
        return self._targets.get(self._active_target_key) if self._active_target_key else None

    def target_for(self, domain: str, group_id: str | None = None) -> SharedTarget | None:
        return self._targets.get((domain, group_id))

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def mode(self) -> InteractionMode:
        return self._mode

    @property
    def agent_busy(self) -> bool:
        return self._agent_busy

    @property
    def motion_busy(self) -> bool:
        return (
            bool(self._pending_arm_motion)
            or self._arm_native_busy
            or self._arm_uncertain
            or self._arm_stop_pending is not None
        )

    @property
    def authority(self) -> Authority | None:
        return self._authority

    @property
    def spatial_authority(self) -> Authority | None:
        return self._spatial_authority

    @property
    def mode_change_available(self) -> bool:
        return not (
            self._authority is not None
            or self._takeover is not None
            or self._agent_busy
            or self.motion_busy
            or self.following_tail is not None
        )

    def connect(self, client_id: str) -> None:
        self._clients.add(client_id)
        self._requests.setdefault(client_id, OrderedDict())
        self._cancelled.setdefault(client_id, OrderedDict())
        self._acquisitions.setdefault(client_id, OrderedDict())

    def disconnect(self, client_id: str) -> None:
        self._clients.discard(client_id)
        if self._takeover is not None and self._takeover[0] == client_id:
            self._takeover = None
        for authority in (self._authority, self._spatial_authority):
            if authority is not None and authority.client_id == client_id:
                self._retire("disconnect", spatial=authority.kind == "object_placement")
        self._requests.pop(client_id, None)
        self._cancelled.pop(client_id, None)
        self._acquisitions.pop(client_id, None)

    def snapshot(self) -> dict[str, Any]:
        # Return fresh containers: transport consumers cannot mutate authoritative facts.
        import copy

        return {
            "type": "interaction_state",
            "epoch": self.epoch,
            "revision": self._revision,
            "motion_busy": self.motion_busy or self._agent_busy,
            "arm_takeover_available": (
                self._mode == "agent" and self._agent_busy and not self.motion_busy
                and self._authority is None and self.following_tail is None
            ),
            "following_tail": copy.deepcopy(self.following_tail),
            "mode": self._mode,
            "authority": self._authority.wire() if self._authority is not None else None,
            "spatial_authority": (
                self._spatial_authority.wire() if self._spatial_authority is not None else None
            ),
            "targets": [target.wire() for target in self._targets.values()],
            "preview": copy.deepcopy(self.preview),
            "active_goal": copy.deepcopy(self.active_goal),
        }

    def poll(self) -> bool:
        revision = self._revision
        for authority in (self._authority, self._spatial_authority):
            if authority is not None and self._clock() >= authority.expires_at:
                self._retire("expired", spatial=authority.kind == "object_placement")
        return revision != self._revision

    def drain_retirements(self) -> tuple[tuple[Authority, str], ...]:
        retired = tuple(self._retired)
        self._retired.clear()
        return retired

    def stop(self, reason: str = "stop") -> None:
        self._takeover = None
        self._retire(reason)
        self.preview = None
        self.active_goal = None
        self.following_tail = None
        self._revision += 1
        self._tail_floor = self._revision

    def invalidate_preview(self) -> None:
        if self.preview is not None:
            self._revision += 1
        self.preview = None
        self._preview_aim = None

    def rebase_shared_frame(self, matrix: Matrix, *, shared_frame_id: str) -> None:
        """Re-express retained facts, preserving authority and native action identities."""
        for key, target in self._targets.items():
            position, orientation = transform_pose(matrix, target.position, target.orientation)
            self._targets[key] = replace(target, position=position, orientation=orientation)
        for object_id, (actor, _target, acquisition) in self._staged_objects.items():
            updated = self._targets.get(("object", object_id))
            if updated is not None:
                self._staged_objects[object_id] = (actor, updated, acquisition)
        self.preview = None
        self._preview_aim = None
        if self.active_goal is not None:
            goal = dict(self.active_goal)

            def project(raw: Any) -> list[float] | None:
                if raw is None:
                    return None
                yaw = float(raw[3])
                position, orientation = transform_pose(
                    matrix, raw[:3], (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))
                )
                return [*position, quaternion_yaw(orientation)]

            goal["pose"] = project(goal.get("pose"))
            goal["path_poses"] = []
            goal.pop("path_ref", None)
            goal["shared_frame_id"] = shared_frame_id
            self.active_goal = goal
        if self.following_tail is not None:
            tail = dict(self.following_tail)
            if "position" in tail and "orientation" in tail:
                position, orientation = transform_pose(
                    matrix, tail["position"], tail["orientation"]
                )
                tail.update(position=list(position), orientation=list(orientation))
            self.following_tail = tail
        self._revision += 1

    def reset(self) -> None:
        self._takeover = None
        self._retire("reference_reset")
        self._retire("reference_reset", spatial=True)
        self.epoch = uuid4().hex
        self._active_target_key = None
        self.following_tail = None
        self._targets.clear()
        self._staged_objects.clear()
        self.preview = self.active_goal = None
        self._requests = {client: OrderedDict() for client in self._clients}
        self._cancelled = {client: OrderedDict() for client in self._clients}
        self._acquisitions = {client: OrderedDict() for client in self._clients}
        self._revision += 1

    def _authority_for_lease(self, lease_id: str | None) -> Authority | None:
        for authority in (self._authority, self._spatial_authority):
            if authority is not None and authority.lease_id == lease_id:
                return authority
        return None

    def _set_authority(self, authority: Authority) -> None:
        if authority.kind == "object_placement":
            self._spatial_authority = authority
        else:
            self._authority = authority

    def authorized(
        self,
        client_id: str,
        epoch: str | None,
        lease_id: str | None,
        *,
        kind: InteractionKind | None = None,
    ) -> bool:
        self.poll()
        authority = self._authority_for_lease(lease_id)
        return bool(
            (
                self._mode == "manual"
                or (authority is not None and authority.kind in {
                    "object_placement", "manipulation_planning", "manipulation_following",
                })
            )
            and client_id in self._clients
            and epoch == self.epoch
            and authority is not None
            and authority.client_id == client_id
            and authority.lease_id == lease_id
            and (kind is None or authority.kind == kind)
        )

    def set_preview(
        self,
        frame: dict[str, Any],
        *,
        epoch: str,
        lease_id: str,
        target_revision: int,
        source_position: tuple[float, float, float] | None = None,
        source_orientation: tuple[float, float, float, float] | None = None,
    ) -> bool:
        self.poll()
        source_pose = (
            (*source_position, self._navigation_yaw(source_orientation))
            if source_position is not None and source_orientation is not None
            else None
        )
        if (
            epoch != self.epoch
            or self._authority is None
            or self._authority.lease_id != lease_id
            or self._authority.kind != "navigation_planning"
            or self.target is None
            or target_revision > self.target.revision
            or (
                self.target.revision != target_revision
                and not self._preview_matches_target(frame, source_pose=source_pose)
            )
        ):
            return False
        import copy

        self.preview = copy.deepcopy(frame)
        self._preview_aim = source_pose
        self._revision += 1
        return True

    @staticmethod
    def _navigation_yaw(orientation: tuple[float, float, float, float]) -> float:
        return quaternion_yaw(orientation)

    def _preview_matches_target(
        self,
        frame: dict[str, Any],
        *,
        source_pose: tuple[float, float, float, float] | None = None,
    ) -> bool:
        # Navigation paths are advisory. Tracking jitter must not invalidate
        # every in-flight result while canonical target revisions keep advancing.
        target = self.target
        # The native safe-goal endpoint can differ from the requested aim.
        # Compare against the canonical aim captured by this worker when known.
        pose = source_pose if source_pose is not None else frame.get("pose")
        if target is None or target.domain != "navigation":
            return False
        if not isinstance(pose, (tuple, list)) or len(pose) != 4:
            return False
        if not all(
            isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)
            for value in pose
        ):
            return False
        yaw = self._navigation_yaw(target.orientation)
        delta = yaw - pose[3]
        yaw_error = abs(wrapped_angle(delta))
        return bool(
            math.dist(target.position, pose[:3]) < NAV_PREVIEW_POSITION_TOLERANCE_M
            and yaw_error < NAV_PREVIEW_YAW_TOLERANCE_RAD
        )

    def set_following_tail(self, tail: dict[str, Any] | None) -> None:
        import copy

        if tail is not None and (
            self._authority is not None or tail.get("generation", -1) < self._tail_floor
        ):
            return
        if tail != self.following_tail:
            # Keep the parked target at the endpoint the server will actually
            # finish, including when the last local pointer sample was invalid.
            target = self.target
            if (
                tail is not None
                and target is not None
                and target.domain == "manipulation"
                and target.group_id == tail.get("group_id")
            ):
                position, orientation = tail.get("position"), tail.get("orientation")
                if (
                    isinstance(position, (list, tuple))
                    and len(position) == 3
                    and isinstance(orientation, (list, tuple))
                    and len(orientation) == 4
                    and all(
                        isinstance(v, (int, float)) and math.isfinite(v)
                        for v in (*position, *orientation)
                    )
                ):
                    p = (float(position[0]), float(position[1]), float(position[2]))
                    q = (
                        float(orientation[0]),
                        float(orientation[1]),
                        float(orientation[2]),
                        float(orientation[3]),
                    )
                    if p != target.position or q != target.orientation:
                        self._targets[(target.domain, target.group_id)] = replace(
                            target,
                            position=p,
                            orientation=q,
                            revision=target.revision + 1,
                            sample_ts=self._clock(),
                            phase="draft",
                        )
            self.following_tail = copy.deepcopy(tail)
            self._revision += 1

    def clear_manipulation_target(self, group_id: str) -> None:
        previous = self._targets.pop(("manipulation", group_id), None)
        if previous is not None:
            self._revision += 1

    def set_manipulation_gripper(self, group_id: str, value: float) -> None:
        key = ("manipulation", group_id)
        previous = self._targets.get(key)
        if previous is None or previous.gripper == value:
            return
        target = replace(
            previous, gripper=value, revision=previous.revision + 1, sample_ts=self._clock()
        )
        self._targets[key] = target
        self._revision += 1

    def observe_manipulation_snapshot(self, snapshot: dict[str, Any]) -> None:
        previous_busy = self.motion_busy
        if snapshot.get("available") is not True:
            return
        execution = snapshot.get("execution")
        self.set_following_tail(snapshot.get("following_tail"))
        self._arm_native_busy = snapshot.get("operation") in {
            "resetting",
            "parking",
        } or execution in {"accepted", "executing", "uncertain", "fault"}
        # Live following is scoped to the editing lease; a normal release must
        # allow immediate takeover while native handoff finishes asynchronously.
        # Accepted execution/reset/parking and unresolved stop outcomes retain
        # their independent robot-wide busy guards.
        # A transport timeout can leave native work running. Only an explicit,
        # confirmed stop resolves that uncertainty; missing observations cannot.
        stopped = (
            snapshot.get("stopped") is True
            and snapshot.get("stop_confirmed") is True
            and snapshot.get("following") is not True
            and not self._arm_native_busy
            and execution in {"idle", "completed", "aborted", "rejected"}
        )
        if stopped:
            pending_stop = self._arm_stop_pending
            if pending_stop is None:
                self._arm_uncertain = False
            elif snapshot.get("confirmed_estop") == pending_stop:
                self._retire_arm_motion(*pending_stop)
                self._arm_uncertain = False
                self._arm_stop_pending = None
        self._update_manipulation_busy(previous_busy)

    def observe_manipulation_result(
        self, request: ManipulationRequest, result: dict[str, Any]
    ) -> None:
        previous_busy = self.motion_busy
        if request.payload.get("authority_epoch", self.epoch) != self.epoch:
            self._pending_arm_motion.pop(request.request_id, None)
            self._update_manipulation_busy(previous_busy)
            return
        retired = self._arm_retired_motion
        revision = request.payload.get("authority_revision", -1)
        if (
            retired is not None
            and request.payload.get("authority_epoch") == retired[0]
            and revision <= retired[1]
        ):
            self._pending_arm_motion.pop(request.request_id, None)
            self._update_manipulation_busy(previous_busy)
            return
        if (
            request.action == "cancel"
            and request.request_id in self._pending_arm_motion
            and result.get("status")
            in {"cancelled", "completed", "aborted", "no_execution", "succeeded"}
        ):
            self._retire_arm_motion(self.epoch, revision)
            self._arm_native_busy = self._arm_uncertain = False
            self._update_manipulation_busy(previous_busy)
            return
        if request.action == "gripper" and result.get("status") == "completed":
            authority = self._authority
            if request.payload.get("authority_epoch") == self.epoch and (
                authority is None or authority.lease_id == request.payload.get("authority_lease")
            ):
                self.set_manipulation_gripper(request.group_id, request.payload["value"])
        if request.action in {"execute", "reset_joints", "prepare_shutdown", "cancel"}:
            self._pending_arm_motion.pop(request.request_id, None)
            if result.get("status") in {"uncertain", "fault"} or (
                request.action == "cancel"
                and result.get("status")
                not in {"cancelled", "completed", "aborted", "no_execution", "succeeded"}
            ):
                self._arm_uncertain = True
            if result.get("status") == "accepted":
                self._arm_native_busy = True
            self._update_manipulation_busy(previous_busy)

    def _retire_arm_motion(self, epoch: str, revision: int) -> None:
        self._pending_arm_motion = {
            request_id: admission
            for request_id, admission in self._pending_arm_motion.items()
            if admission[0] != epoch or admission[1] > revision
        }
        prior = self._arm_retired_motion
        if epoch == self.epoch and (prior is None or prior[0] != epoch or prior[1] < revision):
            self._arm_retired_motion = (epoch, revision)

    def _update_manipulation_busy(self, previous: bool) -> None:
        if previous != self.motion_busy:
            self._revision += 1

    def begin_manipulation_motion(self, request_id: str) -> None:
        if request_id in self._pending_arm_motion:
            return
        # A released lease is revoked through its last revision. Reserve a new
        # admission even if native busy facts have not changed since release.
        self._revision += 1
        self._pending_arm_motion[request_id] = (self.epoch, self._revision)

    def manipulation_motion_pending(self, request_id: str) -> bool:
        return request_id in self._pending_arm_motion

    @property
    def manipulation_stop_pending(self) -> bool:
        return self._arm_stop_pending is not None

    def request_manipulation_stop(self) -> int:
        self._revision += 1
        self._arm_stop_pending = (self.epoch, self._revision)
        return self._revision

    def reserve_manipulation_admission(self) -> int:
        # A new command for a released target must follow its lease tombstone
        # even when the target and robot-wide motion state have not changed.
        self._revision += 1
        return self._revision

    def takeover_pending(self, client_id: str, request_id: str) -> bool:
        return bool(
            self._takeover is not None
            and self._takeover[0] == client_id
            and self._takeover[1].request_id == request_id
        )

    def reserve_takeover(
        self, client_id: str, request: InteractionRequest
    ) -> InteractionResult | None:
        """Reserve one preemptive grab before native agent quiescence."""
        previous = self.preflight(client_id, request)
        if previous is not None:
            return previous
        acquisition = request.acquisition_id or request.request_id
        if acquisition in self._cancelled[client_id]:
            return self._result(request, "stale", "acquisition_cancelled")
        if request.kind not in {"live", "manipulation_planning", "manipulation_following"}:
            return self._result(request, "rejected", "invalid_kind")
        if (
            self._mode != "agent"
            or self._authority is not None
            or self.motion_busy
            or self.following_tail is not None
            or self._takeover is not None
        ):
            return self._result(request, "busy", "robot_busy")
        self._takeover = (client_id, request)
        return None

    def complete_takeover(self, client_id: str, request: InteractionRequest) -> InteractionResult:
        reserved = self._takeover == (client_id, request)
        self._takeover = None
        # Native pause is an observed fact even if the gesture or connection
        # retired. Pausing never implicitly resumes the previous agent goal.
        self.confirm_native_manual()
        self.set_agent_busy(False)
        if self.active_goal is not None or self.preview is not None:
            self.active_goal = self.preview = None
            self._revision += 1
        previous = self.preflight(client_id, request)
        if previous is not None:
            return previous
        if not reserved:
            return self._result(request, "stale", "acquisition_retired")
        result = self._acquire(client_id, request)
        self._remember(self._requests[client_id], request.request_id, result)
        return result

    def retire_takeover(self) -> None:
        self._takeover = None

    def set_agent_busy(self, busy: bool) -> None:
        if busy != self._agent_busy:
            self._agent_busy = busy
            self._revision += 1

    def confirm_native_mode(self, mode: InteractionMode) -> None:
        if self._mode != mode:
            self._mode = mode
            self._revision += 1

    def complete_native_mode(
        self, client_id: str, request: InteractionRequest
    ) -> InteractionResult:
        previous = self.preflight(client_id, request)
        if previous is not None:
            return previous
        result = self._result(request, "accepted", "mode_changed")
        self._remember(self._requests[client_id], request.request_id, result)
        return result

    def confirm_native_manual(self) -> None:
        self.confirm_native_mode("manual")

    def suspend(self, client_id: str, deadline: float) -> bool:
        if not math.isfinite(deadline):
            raise ValueError("suspension deadline must be finite")
        revision = self._revision
        for authority in (self._authority, self._spatial_authority):
            if authority is not None and authority.client_id == client_id:
                self._set_authority(replace(authority, expires_at=deadline))
                self._revision += 1
        return revision != self._revision

    def cancel_manipulation_target(self, group_id: str) -> None:
        self.clear_manipulation_target(group_id)
        # Cancellation must outrank revocation even when no draft remains.
        self._revision += 1

    def set_active_goal(self, frame: dict[str, Any] | None) -> None:
        import copy

        self.active_goal = copy.deepcopy(frame)
        self._revision += 1

    def preflight(self, client_id: str, request: InteractionRequest) -> InteractionResult | None:
        if client_id not in self._clients:
            return self._result(request, "rejected", "connection_retired")
        cache = self._requests[client_id]
        previous = cache.get(request.request_id)
        if previous is not None:
            # A replayed grant can report success only while that exact lease is live.
            if previous.lease_id is not None and (
                self._authority_for_lease(previous.lease_id) is None
            ):
                return self._result(request, "stale", "lease_retired")
            return replace(previous, revision=self._revision)
        if request.action != "snapshot" and request.epoch != self.epoch:
            return self._result(request, "stale", "epoch_changed")
        if request.action == "mode" and request.mode not in ("manual", "agent"):
            return self._result(request, "rejected", "invalid_mode")
        return None

    def handle(
        self,
        client_id: str,
        request: InteractionRequest,
        *,
        commit: Callable[[SharedTarget, InteractionKind], bool] | None = None,
        commit_map: Callable[[NavigationMapTarget], SharedTarget | None] | None = None,
    ) -> InteractionResult:
        self.poll()
        previous = self.preflight(client_id, request)
        if previous is not None:
            return previous
        cache = self._requests[client_id]
        if request.action == "snapshot":
            result = self._result(request, "accepted", "snapshot")
        elif request.action == "cancel_navigation":
            result = self._cancel_navigation(request)
        elif request.action == "cancel_acquire":
            acquisition = request.acquisition_id or request.request_id
            self._remember(self._cancelled[client_id], acquisition, None)
            for authority in (self._authority, self._spatial_authority):
                if (authority is not None and authority.client_id == client_id
                        and authority.acquisition_id == acquisition):
                    self._retire(
                        "cancelled_acquisition", spatial=authority.kind == "object_placement"
                    )
            for object_id, (actor, target, staged_acquisition) in tuple(self._staged_objects.items()):
                if actor == client_id and staged_acquisition == acquisition and request.epoch is not None:
                    self.reset_object_target(object_id, target.revision, client_id, request.epoch)
            result = self._result(request, "accepted", "acquisition_cancelled")
        elif request.action == "mode":
            result = self._change_mode(request)
        elif request.action == "acquire":
            result = self._acquire(client_id, request)
        elif not self.authorized(client_id, request.epoch, request.lease_id):
            busy = self._authority is not None or self._spatial_authority is not None
            result = self._result(request, "busy" if busy else "stale", "not_owner")
        else:
            result = self._owned(request, commit, commit_map)
        self._remember(cache, request.request_id, result)
        return result

    def _cancel_navigation(self, request: InteractionRequest) -> InteractionResult:
        if self._mode != "manual" or self._takeover is not None or self.motion_busy:
            return self._result(request, "busy", "robot_busy")
        if self._authority is not None and self._authority.kind.startswith("manipulation_"):
            return self._result(request, "busy", "robot_busy")
        if self.active_goal is None or self.active_goal.get("ts") != request.goal_ts:
            return self._result(request, "stale", "goal_changed")
        self._retire("navigation_cancelled")
        self._targets.pop(("navigation", None), None)
        if self._active_target_key == ("navigation", None):
            self._active_target_key = None
        self.preview = self.active_goal = None
        self._revision += 1
        return self._result(request, "accepted", "navigation_cancelled")

    def _change_mode(self, request: InteractionRequest) -> InteractionResult:
        if request.mode not in ("manual", "agent"):
            return self._result(request, "rejected", "invalid_mode")
        if not self.mode_change_available:
            return self._result(request, "busy", "robot_busy")
        if self._mode != request.mode:
            self._mode = request.mode
            self._revision += 1
        return self._result(request, "accepted", "mode_changed")

    def _acquire(self, client_id: str, request: InteractionRequest) -> InteractionResult:
        acquisition = request.acquisition_id or request.request_id
        if acquisition in self._cancelled[client_id]:
            return self._result(request, "stale", "acquisition_cancelled")
        known = self._acquisitions[client_id].get(acquisition)
        if known is not None:
            if self._authority_for_lease(known) is not None:
                return self._result(request, "accepted", "already_acquired", known)
            return self._result(request, "stale", "acquisition_retired")
        spatial = request.kind == "object_placement"
        if spatial and self._spatial_authority is not None:
            return self._result(request, "busy", "object_edit_busy")
        if not spatial and (
            (self._mode != "manual" and request.kind not in {
                "manipulation_planning", "manipulation_following",
            })
            or self._takeover is not None
            or self.motion_busy
            or self._agent_busy
            or self._authority is not None
        ):
            return self._result(request, "busy", "robot_busy")
        if request.kind not in (
            "live",
            "navigation_planning",
            "joystick",
            "manipulation_planning",
            "manipulation_following",
            "object_placement",
        ):
            return self._result(request, "rejected", "invalid_kind")
        if request.source_id == NAVIGATION_MAP_SOURCE and (
            request.kind != "navigation_planning"
            or request.position is not None
            or request.group_id is not None
        ):
            return self._result(request, "rejected", "invalid_map_acquisition")
        if request.kind == "object_placement" and (not request.object_id or request.group_id):
            return self._result(request, "rejected", "object_id_required")
        lease = uuid4().hex
        if not spatial:
            self.following_tail = None
        authority = Authority(
            client_id,
            request.source_id or "default",
            acquisition,
            lease,
            request.kind,
            True,
            self._clock() + self._lease_duration,
            group_id=request.group_id,
            object_id=request.object_id,
        )
        self._set_authority(authority)
        self._remember(self._acquisitions[client_id], acquisition, lease)
        self._revision += 1
        if request.position is not None and request.orientation is not None:
            self._update_target(request, authority, sequence=-1)
        elif not spatial and request.kind != "joystick" and request.source_id != NAVIGATION_MAP_SOURCE:
            domain = (
                "manipulation"
                if request.kind.startswith("manipulation_")
                else "navigation"
            )
            self._active_target_key = (
                domain,
                request.group_id,
            )
        if request.kind == "object_placement":
            self._staged_objects.pop(request.object_id or "", None)
            key = ("object", request.object_id)
            previous_target = self._targets.get(key)
            if previous_target is not None:
                self._targets[key] = replace(
                    previous_target, revision=previous_target.revision + 1, phase="draft"
                )
        if not spatial:
            self._tail_floor = self._revision
        return self._result(request, "accepted", "acquired", lease)

    def _owned(
        self,
        request: InteractionRequest,
        commit: Callable[[SharedTarget, InteractionKind], bool] | None,
        commit_map: Callable[[NavigationMapTarget], SharedTarget | None] | None,
    ) -> InteractionResult:
        authority = self._authority_for_lease(request.lease_id)
        assert authority is not None
        spatial = authority.kind == "object_placement"
        if request.action == "renew":
            self._set_authority(replace(authority, expires_at=self._clock() + self._lease_duration))
            self._revision += 1
            return self._result(request, "accepted", "renewed", authority.lease_id)
        if request.action == "cancel":
            if authority.kind == "object_placement":
                self._staged_objects.pop(authority.object_id or "", None)
            if (
                authority.kind == "navigation_planning"
                and authority.source_id != NAVIGATION_MAP_SOURCE
            ):
                self._targets.pop(("navigation", None), None)
                self._active_target_key = None
            self._retire("cancelled", spatial=spatial)
            return self._result(request, "accepted", "cancelled")
        if request.action not in ("update", "release", "confirm"):
            return self._result(request, "rejected", "invalid_action")
        if request.sequence is None or request.sequence <= authority.sequence:
            return self._result(request, "stale", "sequence_retired")
        if authority.source_id == NAVIGATION_MAP_SOURCE:
            if (
                authority.kind != "navigation_planning"
                or request.action != "confirm"
                or request.map_target is None
                or commit_map is None
            ):
                return self._result(request, "rejected", "invalid_map_confirmation")
            target = commit_map(request.map_target)
            self._retire("confirmed" if target is not None else "map_refused")
            if target is None:
                return self._result(request, "rejected", "map_goal_unavailable")
            self._active_target_key = ("navigation", None)
            self._targets[self._active_target_key] = replace(
                target,
                revision=self._revision,
                sequence=request.sequence,
            )
            return self._result(request, "accepted", "released")
        if request.map_target is not None:
            return self._result(request, "rejected", "invalid_map_acquisition")
        if request.action == "confirm" and authority.kind != "navigation_planning":
            return self._result(request, "rejected", "not_planning")
        if request.position is None or request.orientation is None:
            if authority.kind != "joystick" and not (
                authority.kind == "object_placement"
                and request.action == "release"
                and self.target_for("object", authority.object_id) is not None
            ):
                return self._result(request, "rejected", "pose_required")
        else:
            self._update_target(request, authority, sequence=request.sequence)
        self._set_authority(replace(
            authority, sequence=request.sequence, expires_at=self._clock() + self._lease_duration,
        ))
        self._revision += 1
        if request.action == "update":
            return self._result(request, "accepted", "updated", authority.lease_id)
        if request.action == "release" and authority.kind == "navigation_planning":
            self._authority = replace(self._authority, held=False)
            self._revision += 1
            return self._result(request, "accepted", "planning", authority.lease_id)
        target = self.target_for("object", authority.object_id) if spatial else self.target
        if spatial and target is not None:
            target = replace(target, phase="staged")
            self._targets[("object", authority.object_id)] = target
            self._staged_objects[authority.object_id or ""] = (
                authority.client_id, target, authority.acquisition_id
            )
        if authority.kind in {"live", "navigation_planning"} and target is not None:
            if commit is not None and not commit(target, authority.kind):
                return self._result(request, "rejected", "native_unavailable", authority.lease_id)
            self._targets[(target.domain, target.group_id)] = replace(target, phase="committed")
        self._retire("released" if request.action == "release" else "confirmed", spatial=spatial)
        return self._result(request, "accepted", "released")

    def _update_target(
        self, request: InteractionRequest, authority: Authority, *, sequence: int
    ) -> None:
        assert request.position is not None and request.orientation is not None
        position = request.position
        orientation = request.orientation
        if not all(math.isfinite(v) for v in (*position, *orientation)):
            raise ValueError("target pose must be finite")
        norm = math.hypot(*orientation)
        if norm < 1e-6:
            raise ValueError("target orientation must be nonzero")
        domain: Literal["navigation", "manipulation", "object"] = (
            "object"
            if authority.kind == "object_placement"
            else "manipulation"
            if authority.kind.startswith("manipulation_")
            else "navigation"
        )
        group = authority.object_id if domain == "object" else authority.group_id
        key = (domain, group)
        if domain != "object":
            self._active_target_key = key
        previous = self._targets.get(key)
        # Reapplying an already canonical quaternion on release must keep the checked revision.
        if previous is None or orientation != previous.orientation:
            orientation = tuple(v / norm for v in orientation)  # type: ignore[assignment]
        phase: Literal["draft", "live", "committed", "staged"] = (
            "draft" if authority.kind.endswith("planning") or domain == "object" else "live"
        )
        speed = (
            request.speed_scale
            if request.speed_scale is not None
            else previous.speed_scale
            if previous is not None
            else 0.5
        )
        gripper = (
            request.gripper
            if request.gripper is not None
            else previous.gripper
            if previous is not None
            else None
        )
        if (
            previous is not None
            and previous.position == position
            and previous.orientation == orientation
            and previous.speed_scale == speed
            and previous.gripper == gripper
        ):
            self._targets[key] = replace(
                previous, phase=phase, sequence=sequence
            )
            if previous.phase != phase:
                self._revision += 1
            return
        self._targets[key] = SharedTarget(
            position,
            orientation,
            1 if previous is None else previous.revision + 1,
            phase,
            self._clock(),
            sequence,
            domain,
            None if domain == "object" else group,
            speed,
            gripper,
            authority.object_id,
        )
        if domain != "object" and self.preview is not None and not self._preview_matches_target(
            self.preview, source_pose=self._preview_aim
        ):
            self.preview = None
        self._revision += 1

    def admit_object_target(
        self,
        object_id: str,
        target_revision: int,
        actor_session: str,
        epoch: str,
        submit: Callable[[SharedTarget], dict[str, Any]],
    ) -> dict[str, Any]:
        """Validate, publish and retain one admission in this event-loop transaction.

        submit is synchronous admission only, never planning or hardware execution. The
        package ledger owns uncertain publication reconciliation and task identity.
        """
        import copy

        key = (epoch, object_id, target_revision)
        previous = self._object_admissions.get(key)
        if previous is not None:
            if previous[0] != actor_session:
                return {"status": "rejected", "reason": "actor_changed"}
            return copy.deepcopy(previous[1])
        target = self.staged_object(object_id, target_revision, actor_session, epoch)
        if target is None:
            return {"status": "stale", "reason": "target_changed"}
        if self._agent_busy or self.motion_busy or self._authority is not None or self._takeover:
            return {"status": "busy", "reason": "robot_busy"}
        # Reserve before the synchronous package callback can publish agent input.
        self._agent_busy = True
        self._revision += 1
        try:
            result = submit(target)
        except Exception:
            self._agent_busy = False
            self._revision += 1
            raise
        if result.get("status") == "accepted" and isinstance(result.get("task_id"), str):
            self._object_admissions[key] = (actor_session, copy.deepcopy(result))
            self._consumed_objects[key] = result["task_id"]
            self._staged_objects.pop(object_id, None)
        else:
            self._agent_busy = False
            self._revision += 1
        return copy.deepcopy(result)

    def staged_object(
        self, object_id: str, target_revision: int, actor_session: str, epoch: str
    ) -> SharedTarget | None:
        """Return released provenance only for the original actor and current frame epoch."""
        if epoch != self.epoch or actor_session not in self._clients:
            return None
        staged = self._staged_objects.get(object_id)
        if staged is None or staged[0] != actor_session or staged[1].revision != target_revision:
            return None
        return staged[1]

    def consumed_object_task(self, object_id: str, target_revision: int, epoch: str) -> str | None:
        return self._consumed_objects.get((epoch, object_id, target_revision))

    def reset_object_target(
        self, object_id: str, target_revision: int, actor_session: str, epoch: str
    ) -> bool:
        target = self.staged_object(object_id, target_revision, actor_session, epoch)
        if target is None:
            return False
        del self._staged_objects[object_id]
        self._targets[("object", object_id)] = replace(
            target, revision=target.revision + 1, phase="draft"
        )
        self._revision += 1
        return True

    def consume_object_target(
        self, object_id: str, target_revision: int, actor_session: str, epoch: str, task_id: str
    ) -> bool:
        """Atomically consume released intent and reserve robot-wide agent ownership.

        This synchronous operation belongs to the AR event loop. Call it before publishing
        agent input; a replay resolves through consumed_object_task rather than another pick.
        """
        key = (epoch, object_id, target_revision)
        previous = self._consumed_objects.get(key)
        if previous is not None:
            return previous == task_id
        if (
            self._agent_busy
            or self.motion_busy
            or self._authority is not None
            or self._takeover is not None
            or self.staged_object(object_id, target_revision, actor_session, epoch) is None
        ):
            return False
        self._consumed_objects[key] = task_id
        self._staged_objects.pop(object_id, None)
        self._agent_busy = True
        self._revision += 1
        return True

    def _retire(self, reason: str, *, spatial: bool = False) -> None:
        authority = self._spatial_authority if spatial else self._authority
        if authority is None:
            return
        self._retired.append((authority, reason))
        if spatial:
            self._spatial_authority = None
        else:
            self._authority = None
            self.preview = None
        self._revision += 1

    def _result(
        self,
        request: InteractionRequest,
        status: Literal["accepted", "busy", "stale", "rejected"],
        code: str,
        lease_id: str | None = None,
    ) -> InteractionResult:
        return InteractionResult(
            request.request_id, status, code, self.epoch, self._revision, lease_id
        )

    @staticmethod
    def _remember(cache: OrderedDict[str, Any], key: str, value: Any) -> None:
        cache[key] = value
        cache.move_to_end(key)
        while len(cache) > MAX_REQUESTS_PER_CLIENT:
            cache.popitem(last=False)


ACTIONS = frozenset(
    {
        "acquire",
        "takeover",
        "renew",
        "update",
        "release",
        "confirm",
        "cancel",
        "cancel_acquire",
        "cancel_navigation",
        "snapshot",
        "mode",
    }
)


def identifier(data: dict[str, Any], key: str, *, required: bool = False) -> str | None:
    value = data.get(key)
    if value is None and not required:
        return None
    return required_identifier(value, key)


def sequence(data: dict[str, Any], key: str = "sequence") -> int | None:
    value = data.get(key)
    if value is None:
        return None
    return nonnegative_integer(value, key)


def decode_interaction_request(data: dict[str, Any]) -> InteractionRequest:
    request_id = identifier(data, "request_id", required=True)
    assert request_id is not None
    action = data.get("action")
    if action not in ACTIONS:
        raise ValueError("unknown interaction action")
    kind, mode = data.get("kind"), data.get("mode")
    if kind is not None and kind not in (
        "live",
        "navigation_planning",
        "joystick",
        "manipulation_planning",
        "manipulation_following",
        "object_placement",
    ):
        raise ValueError("invalid interaction kind")
    if mode is not None and mode not in ("manual", "agent"):
        raise ValueError("invalid robot mode")
    pose: list[tuple[float, ...]] = []
    for name, length in (("position", 3), ("orientation", 4)):
        if name not in data:
            continue
        raw = data[name]
        if not isinstance(raw, list) or len(raw) != length:
            raise ValueError(f"{name} must contain {length} finite numbers")
        pose.append(finite_vector(raw, name, length))
    if len(pose) == 1:
        raise ValueError("position and orientation must be supplied together")
    if pose and math.hypot(*pose[1]) < 1e-6:
        raise ValueError("orientation must be nonzero")
    for field in ("speed_scale", "gripper"):
        if field in data:
            value = finite_number(data[field], field)
            lower = 0.0 if field == "gripper" else 0.000001
            if not lower <= value <= 1:
                raise ValueError(f"invalid {field}")
    if action == "cancel_navigation":
        identifier(data, "epoch", required=True)
        finite_number(data.get("goal_ts"), "goal_ts")
    map_target = None
    if "map_target" in data:
        raw_target = data["map_target"]
        if action != "confirm" or pose or not isinstance(raw_target, dict):
            raise ValueError("map_target requires a pose-free confirmation")
        xy = finite_vector(raw_target.get("position"), "map_target.position", 2)
        source_generation = nonnegative_integer(
            raw_target.get("source_generation"), "source_generation"
        )
        if source_generation > 2**53 - 1:
            raise ValueError("invalid source generation")
        map_target = NavigationMapTarget(
            (xy[0], xy[1]),
            required_identifier(raw_target.get("odom_reference_id"), "odom_reference_id"),
            source_generation,
        )
    return InteractionRequest(
        map_target=map_target,
        request_id=request_id,
        action=cast("InteractionAction", action),
        goal_ts=finite_number(data["goal_ts"], "goal_ts") if "goal_ts" in data else None,
        epoch=identifier(data, "epoch"),
        acquisition_id=identifier(data, "acquisition_id"),
        lease_id=identifier(data, "lease_id"),
        source_id=identifier(data, "source_id"),
        sequence=sequence(data),
        kind=cast("InteractionKind | None", kind),
        mode=cast("InteractionMode | None", mode),
        group_id=identifier(data, "group_id"),
        object_id=identifier(data, "object_id"),
        speed_scale=float(data["speed_scale"]) if "speed_scale" in data else None,
        gripper=float(data["gripper"]) if "gripper" in data else None,
        position=cast("tuple[float, float, float]", pose[0]) if pose else None,
        orientation=cast("tuple[float, float, float, float]", pose[1]) if pose else None,
    )
