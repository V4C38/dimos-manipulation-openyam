"""Optional package intent contract and AR-owned transport/frame bridge."""

from __future__ import annotations

import asyncio
from dataclasses import asdict
from functools import partial
import logging
import threading
import time
from typing import Any, Protocol
from uuid import uuid4

import numpy as np

from dimos.ar.async_execution import BoundedWorker
from dimos.ar.numeric import finite_number
from dimos.ar.replication.interaction import SharedTarget
from dimos.ar.replication.spatial_objects import (
    SpatialIntentRequest,
    SpatialScanRequest,
    validate_camera_depth,
    validate_cloud,
    validate_objects,
    workbench_intrinsics,
)
from dimos.ar.spatial import transform_pose
from dimos.ar.websocket.protocol import encode_text
from dimos.core.core import rpc
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.spec.utils import Spec
from dimos.utils.transform_utils import pose_to_matrix

logger = logging.getLogger(__name__)


def _short_spatial_reason(reason: str) -> str:
    first_line = reason.partition("\n")[0].strip()
    if first_line.startswith(("RPC call ", "[Remote ")):
        return "Operation failed. Try again."
    return first_line if len(first_line) <= 96 else f"{first_line[:93].rstrip()}…"


class ARSpatialIntentSpec(Spec, Protocol):  # type: ignore[misc]
    def ar_spatial_admit(
        self, staged: dict[str, Any], admission: dict[str, Any]
    ) -> dict[str, Any]: ...
    def ar_spatial_admission_status(
        self, epoch: str, object_id: str, target_revision: int, attempt_id: str | None = None
    ) -> dict[str, Any] | None: ...
    def ar_spatial_preview_placement(
        self, staged: dict[str, Any], admission: dict[str, Any], *, speculative: bool = False,
    ) -> dict[str, Any]: ...
    def ar_spatial_placement_preview_state(self) -> dict[str, Any] | None: ...
    def ar_motion_preview_receipt(
        self,
        identity: dict[str, Any],
        completed: bool,
        active_localized_xr: bool,
        complete_bulk: bool,
        frame_loop_running: bool,
    ) -> bool: ...
    def ar_spatial_stop(self, reason: str, actor_session: str | None = None) -> None: ...
    def ar_spatial_quiescent(self) -> bool: ...
    def ar_spatial_resolve_stopped_motion(self) -> None: ...
    def ar_spatial_snapshot(self) -> dict[str, Any]: ...
    def ar_spatial_heartbeat(
        self, actor_session: str, control_epoch: str, deadline: float
    ) -> None: ...


class ARSpatialScanSpec(Spec, Protocol):  # type: ignore[misc]
    def ar_scan_workbench(self, issued_at: float | None = None) -> int: ...
    def ar_clear_workbench(self) -> None: ...
    def ar_live_workbench_depth(self, after_ts: float) -> dict[str, Any] | None: ...


class SpatialIntentBridge:
    """AR retains drafts and frame conversion; the package retains accepted intent."""

    _spatial_intent: ARSpatialIntentSpec | None = None
    _spatial_scan: ARSpatialScanSpec | None = None
    _spatial_scan_worker: BoundedWorker
    _safety: Any
    _ws_server: Any
    _localization: Any
    _interaction_controller: Any
    _loop: Any

    def _broadcast_interaction(self, *, force: bool = False) -> None:
        raise NotImplementedError("host must publish interaction state")

    def _initialize_spatial_intents(self) -> None:
        self._spatial_scene_lock = threading.RLock()
        self._spatial_objects: dict[str, dict[str, Any]] = {}
        self._spatial_scene_revision = 0
        self._spatial_catalog_revision: int | None = None
        self._spatial_clear_revision = 0
        self._workbench_depth_subscribers: dict[str, tuple[str, str]] = {}
        self._workbench_depth_task: asyncio.Task[None] | None = None
        self._workbench_depth_worker = BoundedWorker("ar-workbench-depth")
        self._workbench_clear_worker = BoundedWorker("ar-workbench-clear")
        self._placement_prepare_worker = BoundedWorker("ar-placement-prepare")
        self._placement_preparation: asyncio.Task[None] | None = None
        self._placement_prepare_actor: str | None = None
        self._placement_ready: tuple[tuple[Any, ...], dict[str, Any], dict[str, Any]] | None = None
        self._native_spatial_objects: list[dict[str, Any]] = []
        self._native_spatial_cloud: list[dict[str, Any]] | None = None
        self._spatial_scene_payload: dict[str, Any] | None = None
        self._workbench_camera_view: dict[str, Any] | None = None
        self._spatial_tasks: dict[str, dict[str, Any]] = {}
        self._advisory_previews: dict[str, asyncio.Task[None]] = {}
        self._spatial_task_owners: dict[str, str] = {}
        self._pickup_admissions: dict[tuple[str, str, str, int, str | None], str] = {}
        self._pickup_admission_epoch: str | None = None
        self._spatial_replacements: dict[str, SpatialIntentRequest] = {}
        self._spatial_replacement_workers: dict[str, asyncio.Task[None]] = {}
        self._spatial_held_object: dict[str, Any] | None = None
        self._spatial_held_revision = 0
        self._spatial_previews: dict[str, dict[str, Any]] = {}

    def _update_workbench_camera_intrinsics(self, info: Any) -> None:
        intrinsics = workbench_intrinsics(info)
        if intrinsics is None:
            return
        with self._spatial_scene_lock:
            if (
                self._workbench_camera_view is not None
                and intrinsics == self._workbench_camera_view["camera_intrinsics"]
            ):
                return
            view = {**(self._workbench_camera_view or {}), "camera_intrinsics": intrinsics}
            self._workbench_camera_view = view
        self._broadcast_workbench_camera_view(view)

    @rpc  # type: ignore[untyped-decorator]
    def ar_publish_workbench_camera_view(self, view: dict[str, Any]) -> None:
        view = {
            **view,
            "bench_top_z_m": finite_number(view.get("bench_top_z_m"), "bench_top_z_m"),
            "depth_points": validate_camera_depth(view.get("depth_points")),
        }
        with self._spatial_scene_lock:
            self._workbench_camera_view = view
        self._loop.call_soon_threadsafe(self._broadcast_workbench_camera_view, view)

    def _broadcast_workbench_camera_view(self, view: dict[str, Any]) -> None:
        for connection in self._ws_server._active_connections():
            self._send_workbench_camera_view(connection.client_id, view)

    def _send_workbench_camera_view(self, client_id: str, view: dict[str, Any]) -> None:
        connection = self._ws_server._connection(client_id)
        if connection is not None and "spatial_objects" in connection.client_features:
            self._schedule_spatial({"type": "workbench_camera_view", **view}, client_id)

    def _on_spatial_scan_request(self, request: SpatialScanRequest, client_id: str) -> None:
        if request.action == "depth":
            self._set_workbench_depth_subscription(client_id, request)
            return
        issued_at = time.monotonic()

        async def scan() -> None:
            result: dict[str, Any] = {"status": "failed"}
            scanner = self._spatial_scan
            if scanner is None:
                result["reason"] = "Workbench scanning is unavailable"
            else:
                try:
                    if request.action == "clear":
                        await self._workbench_clear_worker.run(scanner.ar_clear_workbench)
                        result = {"status": "completed"}
                    else:
                        count = await self._spatial_scan_worker.run_if_idle(
                            lambda: scanner.ar_scan_workbench(issued_at)
                        )
                        result = (
                            {"status": "failed", "reason": "A workbench scan is already running"}
                            if count is None
                            else {"status": "completed", "count": count}
                        )
                except (RemoteError, RuntimeError, ValueError, OSError) as exc:
                    result["reason"] = str(exc)[:256] or "Workbench scan failed"
            self._ws_server.schedule_send_to_client(
                client_id,
                encode_text(
                    {"type": "spatial_scan_result", "request_id": request.request_id,
                     "action": request.action, **result}
                ),
            )

        self._loop.create_task(scan())

    def _set_workbench_depth_subscription(self, client_id: str, request: SpatialScanRequest) -> None:
        connection = self._ws_server._connection(client_id)
        if connection is None or self._spatial_scan is None:
            return
        identity = (request.request_id, connection.bulk_token)
        if not request.enabled:
            if self._workbench_depth_subscribers.get(client_id) == identity:
                self._drop_workbench_depth_subscription(client_id)
            return
        self._workbench_depth_subscribers[client_id] = identity
        if self._workbench_depth_task is None or self._workbench_depth_task.done():
            self._workbench_depth_task = self._loop.create_task(self._stream_workbench_depth())

    def _drop_workbench_depth_subscription(self, client_id: str) -> None:
        if self._workbench_depth_subscribers.pop(client_id, None) is None:
            return
        connection = self._ws_server._connection(client_id)
        if connection is not None and connection.bulk_peer is not None:
            connection.bulk_peer.clear_workbench_depth()

    async def _stream_workbench_depth(self) -> None:
        scanner = self._spatial_scan
        if scanner is None:
            return
        last_sample = 0.0
        sample_failed = False
        while self._workbench_depth_subscribers:
            started = self._loop.time()
            peers = []
            for client_id, (subscription, token) in tuple(self._workbench_depth_subscribers.items()):
                connection = self._ws_server._connection(client_id)
                context = self.ar_spatial_actor_context(client_id)
                if connection is None or context["connection_id"] != token or not context["active_localized_xr"]:
                    self._drop_workbench_depth_subscription(client_id)
                    continue
                if connection.bulk_peer is not None:
                    peers.append((client_id, subscription, token, connection.bulk_peer))
            if not self._workbench_depth_subscribers:
                return
            if peers:
                frame = self._localization.frames.shared_frame_id
                try:
                    view = await self._workbench_depth_worker.run(
                        partial(scanner.ar_live_workbench_depth, last_sample)
                    )
                    if view is not None and frame == self._localization.frames.shared_frame_id:
                        last_sample = finite_number(view["depth_ts"], "depth_ts")
                        points = validate_camera_depth(view["depth_points"])
                        if points:
                            bench = finite_number(view["bench_top_z_m"], "bench_top_z_m")
                            data = np.asarray(points, dtype="<f4").tobytes()
                            for client_id, subscription, token, peer in peers:
                                if self._workbench_depth_subscribers.get(client_id) == (subscription, token):
                                    peer.workbench_depth(
                                        {"subscription_id": subscription, "shared_frame_id": frame,
                                         "depth_ts": last_sample,
                                         "bench_top_z_m": bench,
                                         "camera_intrinsics": view["camera_intrinsics"],
                                         "camera_optical_pose": view["camera_optical_pose"]},
                                        data,
                                    )
                except (RemoteError, RuntimeError, ValueError, OSError) as exc:
                    if not sample_failed:
                        logger.warning("Workbench live depth sample failed: %s", exc)
                    sample_failed = True
            await asyncio.sleep(max(0, started + 0.2 - self._loop.time()))

    @rpc  # type: ignore[untyped-decorator]
    def ar_spatial_actor_context(self, actor_session: str) -> dict[str, Any]:
        connection = self._ws_server._connection(actor_session)
        client = self._localization._clients.get(actor_session)
        active = bool(
            connection is not None
            and not connection.retired
            and client is not None
            and client.active
            and client.alignment is not None
            and time.monotonic() - client.seen_at < 2.0
        )
        return {
            "actor_session": actor_session,
            "connection_id": connection.bulk_token if connection else "",
            "bulk_epoch": self._ws_server.bulk.epoch,
            "active_localized_xr": active,
            "complete_bulk": bool(connection is not None and connection.bulk_peer is not None),
        }

    def _placement_admission(
        self, request: SpatialIntentRequest, client_id: str, target: SharedTarget | None,
        observed: dict[str, Any],
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        frames = self._localization.frames
        state = self._interaction_controller.state
        staged = {
            "object_id": request.object_id,
            "observation_revision": request.observation_revision,
            "target_revision": request.target_revision,
            "actor_session": client_id,
            "shared_frame_id": frames.shared_frame_id,
            "odom_reference_id": frames.odom_reference_id,
            "object_pose": pose_to_matrix(
                Pose(
                    list(target.position) if target else observed["position"],
                    list(target.orientation) if target else observed["orientation"],
                )
            ).tolist(),
            "attempt_id": request.request_id if request.action == "preview_pickup" else request.attempt_id,
            "attachment_revision": request.attachment_revision,
            "label": observed["label"],
            "observed_box_pose": pose_to_matrix(
                Pose(observed["position"], observed["orientation"])
            ).tolist(),
            "box_size": observed["size"],
        }
        admission = {
            "actor_session": client_id,
            "group_id": "manipulator",
            "control_epoch": state.epoch,
            "mode": state.mode,
            "shared_frame_id": frames.shared_frame_id,
            "odom_reference_id": frames.odom_reference_id,
            "native_from_shared": np.linalg.inv(frames.T_map_native).tolist(),
            "observation_revision": observed["observation_revision"],
        }
        return staged, admission

    def _invalidate_placement_preparation(self, client_id: str | None = None) -> None:
        if client_id is not None and client_id != self._placement_prepare_actor:
            return
        task, self._placement_preparation = self._placement_preparation, None
        self._placement_prepare_actor = None
        self._placement_ready = None
        if task is not None:
            task.cancel()

    def _placement_prepare_key(
        self, client_id: str, staged: dict[str, Any], admission: dict[str, Any],
    ) -> tuple[Any, ...]:
        return self.ar_spatial_actor_context(client_id), self._spatial_scene_revision, staged, admission

    def _prepare_released_placement(self, client_id: str, target: SharedTarget) -> None:
        intent = self._spatial_intent
        object_id = target.object_id
        if intent is None or object_id is None or self._safety.stopped:
            return
        self._invalidate_placement_preparation()
        state = self._interaction_controller.state
        if state.agent_busy or not self._interaction_controller.arm_quiescent:
            return
        actor = self.ar_spatial_actor_context(client_id)
        if not actor["active_localized_xr"] or not actor["complete_bulk"]:
            return
        observed: dict[str, Any] | None
        with self._spatial_scene_lock:
            held = self._spatial_held_object
            if held is not None and held["object_id"] == object_id and held["state"] == "held":
                observed = {**held, "position": [0., 0., 0.],
                            "orientation": [0., 0., 0., 1.], "size": held["box_size"]}
                attachment = held["attachment_revision"]
            elif held is None:
                observed, attachment = self._spatial_objects.get(object_id), None
            else:
                return
        if observed is None or (attachment is None and observed["label"].casefold() != "apple"):
            return
        frames = self._localization.frames
        request = SpatialIntentRequest(
            "preparation", object_id, observed["observation_revision"], target.revision,
            frames.shared_frame_id, frames.odom_reference_id, state.epoch, "preview",
            attachment_revision=attachment,
        )
        staged, admission = self._placement_admission(request, client_id, target, observed)
        key = self._placement_prepare_key(client_id, staged, admission)
        self._placement_prepare_actor = client_id

        async def prepare() -> None:
            started = time.monotonic()
            try:
                plan = await self._placement_prepare_worker.run_if_idle(
                    partial(intent.ar_spatial_preview_placement, staged, admission, speculative=True)
                )
                if plan is None or self._safety.stopped:
                    return
                if not self._interaction_controller.arm_quiescent or state.authority is not None:
                    return
                if state.staged_object(object_id, target.revision, client_id, request.epoch) != target:
                    return
                if key != self._placement_prepare_key(
                    client_id, *self._placement_admission(request, client_id, target, observed),
                ):
                    return
                native = plan.pop("_prepared_state", None)
                if native is not None:
                    self._placement_ready = key, native, plan
                    logger.info(
                        "Staged placement prepared for %s/%s in %.3f s",
                        object_id, target.revision, time.monotonic() - started,
                    )
            except (RemoteError, RuntimeError, ValueError, OSError):
                # A failed optional preparation is invisible to explicit requests.
                return
            finally:
                if self._placement_preparation is asyncio.current_task():
                    self._placement_preparation = None

        self._placement_preparation = self._loop.create_task(prepare())

    async def _ready_placement(
        self, client_id: str, staged: dict[str, Any], admission: dict[str, Any],
    ) -> dict[str, Any] | None:
        ready, intent = self._placement_ready, self._spatial_intent
        if ready is None or intent is None or self._safety.stopped:
            return None
        key = self._placement_prepare_key(client_id, staged, admission)
        if key != ready[0]:
            return None
        try:
            native = await asyncio.wait_for(
                self._placement_prepare_worker.run_if_idle(intent.ar_spatial_placement_preview_state),
                timeout=0.1,
            )
        except (RemoteError, RuntimeError, ValueError, OSError):
            return None
        if native != ready[1] or self._placement_ready is not ready or (
            key != self._placement_prepare_key(client_id, staged, admission)
        ):
            return None
        self._placement_ready = None
        logger.info("Using prepared placement for %s/%s", staged["object_id"], staged["target_revision"])
        return ready[2]

    def _on_spatial_intent_request(self, request: SpatialIntentRequest, client_id: str) -> None:
        result: dict[str, Any] = {"status": "rejected", "reason": "spatial intent unavailable"}
        intent_service = self._spatial_intent
        if intent_service is not None:
            frames = self._localization.frames
            state = self._interaction_controller.state
            if request.action == "status":
                replacement = self._spatial_replacements.get(client_id)
                if (
                    replacement is not None and replacement.action in ("pickup", "execute")
                    and replacement.admission_key == request.admission_key
                ):
                    self._send_spatial_intent_result(request, client_id, {"status": "accepted"})
                    return
                # Reconnect may assign a new client ID. This lookup can only
                # observe the original admission and cannot dispatch a task.
                try:
                    progress = intent_service.ar_spatial_admission_status(
                        request.epoch, request.object_id, request.target_revision,
                        *([request.attempt_id] if request.attempt_id else []),
                    )
                except (RemoteError, RuntimeError, ValueError, OSError):
                    return  # The client keeps the unresolved admission and retries the lookup.
                if progress is None:
                    self._send_spatial_intent_result(
                        request, client_id,
                        {"status": "rejected", "reason": "Placement was not accepted"},
                    )
                else:
                    self._send_spatial_intent_result(
                        request, client_id, {"status": "accepted", "task_id": progress["task_id"]}
                    )
                    self._schedule_spatial({"type": "spatial_task", **progress}, client_id)
                return
            if request.action == "reset":
                reset = state.reset_object_target(
                    request.object_id, request.target_revision, client_id, request.epoch
                )
                if reset:
                    self._invalidate_placement_preparation(client_id)
                    self._broadcast_interaction()
                self._send_spatial_intent_result(
                    request, client_id, {"status": "accepted" if reset else "stale"}
                )
                return
            previous = (
                state.consumed_object_task(request.object_id, request.target_revision, request.epoch)
                if request.action == "execute" else None
            )
            if previous is not None:
                result = state.admit_object_target(
                    request.object_id,
                    request.target_revision,
                    client_id,
                    request.epoch,
                    lambda _: {},
                )
                self._send_spatial_intent_result(request, client_id, result)
                return
            if self._pickup_admission_epoch != state.epoch:
                self._pickup_admission_epoch = state.epoch
                self._pickup_admissions.clear()
            pickup_key = (client_id, *request.admission_key)
            if request.action == "pickup" and (task_id := self._pickup_admissions.get(pickup_key)):
                self._send_spatial_intent_result(
                    request, client_id, {"status": "accepted", "task_id": task_id}
                )
                return
            pickup = request.action in ("pickup", "preview_pickup")
            advisory = request.action in ("preview", "preview_pickup")
            target = None if pickup else state.staged_object(
                request.object_id, request.target_revision, client_id, request.epoch
            )
            actor = self.ar_spatial_actor_context(client_id)
            with self._spatial_scene_lock:
                observed = self._spatial_objects.get(request.object_id)
                held = self._spatial_held_object
                is_held = bool(held and held["object_id"] == request.object_id)
                if is_held and held is not None:
                    observed = {
                        **held,
                        "position": [0.0, 0.0, 0.0],
                        "orientation": [0.0, 0.0, 0.0, 1.0],
                        "size": held["box_size"],
                    }
            if request.epoch != state.epoch:
                result = {"status": "stale", "reason": "control epoch changed"}
            elif (
                is_held and (
                    held is None or held["state"] != "held" or request.action in ("pickup", "preview_pickup")
                    or request.attachment_revision != held["attachment_revision"]
                )
            ) or (not is_held and request.attachment_revision is not None):
                result = {"status": "stale", "reason": "held attachment changed"}
            elif observed is None or observed["observation_revision"] != request.observation_revision:
                result = {"status": "stale", "reason": "object observation changed"}
            elif (
                request.shared_frame_id != frames.shared_frame_id
                or request.odom_reference_id != frames.odom_reference_id
            ):
                result = {"status": "stale", "reason": "frame reference changed"}
            elif not actor["active_localized_xr"]:
                result = {"status": "rejected", "reason": "active localized XR required"}
            elif advisory and not actor["complete_bulk"]:
                result = {"status": "rejected", "reason": "Headset data connection unavailable"}
            elif pickup and held is not None:
                result = {"status": "busy", "reason": "An object is already held"}
            elif not pickup and target is None:
                result = {"status": "stale", "reason": "target changed"}
            elif self._has_spatial_task(client_id) or client_id in self._spatial_replacement_workers:
                self._queue_spatial_replacement(request, client_id)
                return
            elif request.action in ("execute", "pickup") and self._safety.stopped:
                result = {"status": "rejected", "reason": "Arm is stopped"}
            elif not self._interaction_controller.arm_quiescent:
                result = {"status": "busy", "reason": self._spatial_busy_reason()}
            else:

                def build_admission(target: Any) -> tuple[dict[str, Any], dict[str, Any]]:
                    return self._placement_admission(request, client_id, target, observed)

                if request.action == "pickup":
                    if state.agent_busy or state.authority is not None:
                        result = {"status": "busy", "reason": self._spatial_busy_reason()}
                    else:
                        self._cancel_advisory_preview(client_id)
                        state.set_agent_busy(True)
                        try:
                            result = intent_service.ar_spatial_admit(*build_admission(None))
                        except (RemoteError, RuntimeError, ValueError, OSError):
                            state.set_agent_busy(False)
                            return
                        if result.get("status") != "accepted":
                            state.set_agent_busy(False)
                        elif isinstance(task_id := result.get("task_id"), str):
                            self._pickup_admissions[pickup_key] = task_id
                            self._remember_spatial_owner(task_id, client_id)
                elif advisory:
                    if state.agent_busy or state.authority is not None:
                        result = {"status": "busy", "reason": self._spatial_busy_reason()}
                    else:
                        staged, admission = build_admission(target)
                        self._cancel_advisory_preview(client_id)
                        task = self._loop.create_task(
                            self._preview_spatial_placement(request, client_id, staged, admission)
                        )
                        self._advisory_previews[client_id] = task
                        task.add_done_callback(lambda done: self._finish_advisory_preview(client_id, done))
                        return
                else:
                    try:
                        result = state.admit_object_target(
                            request.object_id, request.target_revision, client_id, request.epoch,
                            lambda target: intent_service.ar_spatial_admit(*build_admission(target)),
                        )
                        if result.get("status") == "accepted":
                            self._cancel_advisory_preview(client_id)
                            if isinstance(task_id := result.get("task_id"), str):
                                self._remember_spatial_owner(task_id, client_id)
                    except (RemoteError, RuntimeError, ValueError, OSError):
                        # A failed RPC can follow a committed admission. Let the
                        # headset query that revision before permitting a retry.
                        return
        self._send_spatial_intent_result(request, client_id, result)

    def _spatial_busy_reason(self) -> str:
        controller = self._interaction_controller
        with self._spatial_scene_lock:
            tasks = tuple(self._spatial_tasks.values())
        for task in reversed(tasks):
            if task.get("outcome") is None:
                return {
                    "queued": "Preparing object task",
                    "preview": "Preparing or playing motion preview",
                    "executing": "Arm is executing object task",
                }.get(task.get("phase"), "Object task in progress")
            if task.get("uncertain"):
                return "Previous object task outcome is uncertain"
        if not controller.arm_quiescent:
            return "Waiting for arm to settle"
        if getattr(controller, "mode_task", None) is not None:
            return "Control mode is changing"
        if controller.state.authority is not None:
            return "An edit is still active"
        if controller.state.agent_busy:
            return "Agent task in progress"
        return "Waiting for the previous command to finish"

    def _cancel_advisory_preview(self, client_id: str) -> None:
        task = self._advisory_previews.pop(client_id, None)
        if task is not None:
            task.cancel()

    def _finish_advisory_preview(self, client_id: str, task: asyncio.Task[None]) -> None:
        if self._advisory_previews.get(client_id) is task:
            self._advisory_previews.pop(client_id)

    def _has_spatial_task(self, client_id: str) -> bool:
        with self._spatial_scene_lock:
            return client_id in self._spatial_task_owners.values()

    def _remember_spatial_owner(self, task_id: str, client_id: str) -> None:
        with self._spatial_scene_lock:
            if self._spatial_tasks.get(task_id, {}).get("outcome") is None:
                self._spatial_task_owners[task_id] = client_id

    def _queue_spatial_replacement(self, request: SpatialIntentRequest, client_id: str) -> None:
        prior = self._spatial_replacements.get(client_id)
        if prior == request:
            return
        if prior is not None:
            self._send_spatial_intent_result(prior, client_id, {"status": "rejected", "reason": "Replaced"})
        self._cancel_advisory_preview(client_id)
        self._spatial_replacements[client_id] = request
        if client_id not in self._spatial_replacement_workers:
            worker = self._loop.create_task(self._run_spatial_replacement(client_id))
            self._spatial_replacement_workers[client_id] = worker
            worker.add_done_callback(lambda done: self._finish_spatial_replacement(client_id, done))

    def _finish_spatial_replacement(self, client_id: str, worker: asyncio.Task[None]) -> None:
        if self._spatial_replacement_workers.get(client_id) is worker:
            self._spatial_replacements.pop(client_id, None)
            self._spatial_replacement_workers.pop(client_id)

    def _spatial_replacement_ready(self, client_id: str, advisory: bool) -> bool:
        controller = self._interaction_controller
        manipulation = getattr(self, "_manipulation_service", None)
        return (
            not self._has_spatial_task(client_id)
            and not controller.state.agent_busy
            and controller.arm_quiescent
            and (advisory or (
                not self._safety.stopped
                and (manipulation is None or manipulation.has_fresh_safety_observation)
            ))
        )

    async def _run_spatial_replacement(self, client_id: str) -> None:
        intent = self._spatial_intent
        if intent is None:
            return
        try:
            await asyncio.to_thread(intent.ar_spatial_stop, "Replaced by newer request", client_id)
            manipulation = getattr(self, "_manipulation_service", None)
            if manipulation is not None:
                manipulation.require_fresh_safety_observation()
            deadline = time.monotonic() + 25
            while (request := self._spatial_replacements.get(client_id)) is not None:
                reason = None
                advisory = request.action in ("preview", "preview_pickup")
                if not self.ar_spatial_actor_context(client_id)["active_localized_xr"]:
                    reason = "Headset tracking unavailable"
                elif time.monotonic() >= deadline:
                    reason = (
                        "Arm stopped. Press Resume." if self._safety.stopped
                        else "Previous task still stopping"
                    )
                elif self._spatial_replacement_ready(client_id, advisory):
                    quiescent = await asyncio.to_thread(intent.ar_spatial_quiescent)
                    if self._spatial_replacements.get(client_id) is not request:
                        continue
                    if quiescent and self._spatial_replacement_ready(client_id, advisory):
                        self._spatial_replacements.pop(client_id)
                        self._spatial_replacement_workers.pop(client_id)
                        self._on_spatial_intent_request(request, client_id)
                        return
                if reason is not None:
                    self._send_spatial_intent_result(
                        request, client_id, {"status": "rejected", "reason": reason}
                    )
                    return
                await asyncio.sleep(0.1)
        except (RemoteError, RuntimeError, ValueError, OSError):
            request = self._spatial_replacements.get(client_id)
            if request is not None:
                self._send_spatial_intent_result(request, client_id, {
                    "status": "rejected", "reason": "Previous task stop could not be verified",
                })

    def _send_spatial_intent_result(
        self, request: SpatialIntentRequest, client_id: str, result: dict[str, Any]
    ) -> None:
        body = {**result}
        if body.get("status") == "busy" and body.get("reason") in (
            "robot_busy", "a task owns the robot",
        ):
            body["reason"] = self._spatial_busy_reason()
        if isinstance(body.get("reason"), str):
            body["reason"] = _short_spatial_reason(body["reason"])
        self._ws_server.schedule_send_to_client(
            client_id,
            encode_text(
                {"type": "spatial_intent_result", "request_id": request.request_id, **body}
            ),
        )

    async def _preview_spatial_placement(
        self, request: SpatialIntentRequest, client_id: str, staged: dict[str, Any],
        admission: dict[str, Any],
    ) -> None:
        actor = self.ar_spatial_actor_context(client_id)
        state = self._interaction_controller.state
        try:
            if not actor["active_localized_xr"] or not actor["complete_bulk"]:
                raise ValueError("An active localized headset is required")
            intent = self._spatial_intent
            if intent is None:
                raise ValueError("Placement preview is unavailable")
            plan = await self._ready_placement(client_id, staged, admission)
            if plan is None:
                plan = await self._spatial_scan_worker.run(
                    partial(intent.ar_spatial_preview_placement, staged, admission)
                )
            current = self.ar_spatial_actor_context(client_id)
            frames = self._localization.frames
            with self._spatial_scene_lock:
                held = self._spatial_held_object
                source = (
                    held if request.attachment_revision is not None
                    else self._spatial_objects.get(request.object_id)
                )
                scene_revision = self._spatial_scene_revision
            changed = {
                "actor": current != actor,
                "interaction_epoch": state.epoch != request.epoch,
                "frames": (
                    frames.shared_frame_id != request.shared_frame_id
                    or frames.odom_reference_id != request.odom_reference_id
                ),
                "observation": (
                    source is None or source["observation_revision"] != request.observation_revision
                ),
                "attachment": (source is not None and request.attachment_revision is not None and (
                    source["object_id"] != request.object_id or source["state"] != "held"
                    or source["attachment_revision"] != request.attachment_revision
                )),
                "arm": (
                    state.agent_busy or not self._interaction_controller.arm_quiescent
                    or state.authority is not None
                ),
                "held_object": request.action == "preview_pickup" and held is not None,
                "staged_target": (request.action != "preview_pickup" and state.staged_object(
                    request.object_id, request.target_revision, client_id, request.epoch
                ) is None),
            }
            if invalidated := [field for field, value in changed.items() if value]:
                logger.warning(
                    "OpenYAM preview %s invalidated by %s",
                    request.request_id, ", ".join(invalidated),
                )
                raise ValueError("Placement changed during preview")
            await self._send_spatial_payload({
                "type": "motion_preview",
                "advisory": True,
                "preview_id": uuid4().hex,
                "plan_id": plan["plan_id"],
                "task_id": request.request_id,
                "task_generation": 0,
                "target_revision": request.target_revision,
                "scene_revision": scene_revision,
                "attachment_revision": 0,
                "model_signature": "placement-preview",
                "bulk_epoch": actor["bulk_epoch"],
                "duration_s": min(5, max(1, plan["duration"])),
                "deadline_ts": time.time() + 8.0,
                "trajectory": plan,
            }, client_id)
            result = {"status": "accepted"}
        except asyncio.CancelledError:
            self._send_spatial_intent_result(
                request, client_id, {"status": "rejected", "reason": "Cancelled"}
            )
            raise
        except (RemoteError, RuntimeError, ValueError, OSError) as exc:
            logger.info(
                "Placement Preview failed for %s/%s: %s",
                request.object_id, request.observation_revision, exc,
            )
            detail = str(exc.args[0]).partition("\n")[0].strip() if exc.args else ""
            if not detail or len(detail) > 96 or detail.startswith(("RPC call ", "[Remote ")):
                detail = "Placement preview failed"
            result = {"status": "rejected", "reason": detail}
        self._send_spatial_intent_result(request, client_id, result)

    def _on_motion_preview_receipt(self, receipt: Any, client_id: str) -> None:
        identity = self._spatial_previews.get(receipt.preview_id)
        if identity is None or self._spatial_intent is None:
            return
        actor = self.ar_spatial_actor_context(client_id)
        if (
            identity["actor_session"] != client_id
            or identity["connection_id"] != actor["connection_id"]
            or identity["bulk_epoch"] != actor["bulk_epoch"]
        ):
            return
        fields = asdict(receipt)
        if any(
            fields.get(key) != value
            for key, value in identity.items()
            if key not in {"actor_session", "connection_id"}
        ):
            return
        received_at = time.monotonic()
        accepted = self._spatial_intent.ar_motion_preview_receipt(
            identity,
            receipt.status == "completed",
            actor["active_localized_xr"],
            actor["complete_bulk"],
            actor["active_localized_xr"],
        )
        if accepted:
            self._spatial_previews.pop(receipt.preview_id, None)
            logger.info(
                "Retained preview receipt accepted preview=%s plan=%s rpc_ms=%.2f",
                receipt.preview_id, receipt.plan_id, 1000 * (time.monotonic() - received_at),
            )

    @rpc  # type: ignore[untyped-decorator]
    def ar_present_motion_preview(
        self, identity: dict[str, Any], trajectory: Any, duration_s: float
    ) -> None:
        actor = self.ar_spatial_actor_context(identity["actor_session"])
        if (
            not actor["active_localized_xr"]
            or actor["connection_id"] != identity["connection_id"]
            or actor["bulk_epoch"] != identity["bulk_epoch"]
        ):
            raise ValueError("preview actor connection is no longer active")
        self._spatial_previews[identity["preview_id"]] = dict(identity)
        self._schedule_spatial(
            {
                "type": "motion_preview",
                **identity,
                "duration_s": duration_s,
                "deadline_ts": time.time() + 5.0,
                "trajectory": trajectory,
            },
            identity["actor_session"],
        )

    async def _send_spatial_payload(
        self, payload: dict[str, Any], client_id: str | None = None
    ) -> None:
        if payload["type"] == "motion_preview" and not payload.get("advisory"):
            def still_retained() -> bool:
                return (
                    payload["preview_id"] in self._spatial_previews
                    and self.ar_spatial_actor_context(payload["actor_session"])["active_localized_xr"]
                )

            await self._ws_server.send_retained_motion_preview(payload, still_retained)
            return
        if payload["type"] == "spatial_scene":
            def still_current() -> bool:
                return bool(payload["scene_revision"] == self._spatial_scene_revision)

            if not still_current():
                return
            body = await self._ws_server.prepare_outbound_async(payload, still_current)
            if not still_current():
                return
        else:
            body = await self._ws_server.prepare_outbound_async(payload)
        if client_id is None:
            self._ws_server.schedule_broadcast_text(encode_text(body))
        else:
            self._ws_server.schedule_send_to_client(client_id, encode_text(body))

    def _schedule_spatial(self, payload: dict[str, Any], client_id: str | None = None) -> None:
        self._loop.call_soon_threadsafe(
            lambda: asyncio.create_task(self._send_spatial_payload(payload, client_id))
        )

    @rpc  # type: ignore[untyped-decorator]
    def ar_publish_spatial_scene(
        self, objects: list[dict[str, Any]], cloud: list[dict[str, Any]] | None = None,
        catalog_revision: int | None = None, clear_revision: int | None = None,
    ) -> None:
        frames = self._localization.frames
        normalized = []
        for item in objects:
            native = {
                **item,
                "observation_revision": item.get("observation_revision", item.get("revision")),
                "orientation": item.get("orientation", item.get("quaternion_xyzw")),
            }
            position, orientation = transform_pose(
                frames.T_map_native, native["position"], native["orientation"]
            )
            normalized.append(
                {**native, "position": list(position), "orientation": list(orientation)}
            )
        descriptors = validate_objects(normalized)
        native_cloud = validate_cloud(cloud) if cloud is not None else None
        with self._spatial_scene_lock:
            if catalog_revision is not None:
                if (self._spatial_catalog_revision is not None
                        and catalog_revision < self._spatial_catalog_revision):
                    return
                self._spatial_catalog_revision = catalog_revision
                self._spatial_clear_revision = clear_revision or 0
            self._native_spatial_objects = [dict(item) for item in objects]
            self._native_spatial_cloud = native_cloud
            self._spatial_objects = {item["object_id"]: item for item in descriptors}
            self._spatial_scene_revision += 1
            payload = {
                "type": "spatial_scene",
                "spatial_feature_revision": 1,
                "scene_revision": self._spatial_scene_revision,
                "shared_frame_id": frames.shared_frame_id,
                "odom_reference_id": frames.odom_reference_id,
                "objects": descriptors,
            }
            payload["clear_revision"] = self._spatial_clear_revision
            if native_cloud is not None:
                payload["points"] = [
                    {
                        **point,
                        "position": (
                            frames.T_map_native @ np.array([*point["position"], 1])
                        )[:3].tolist(),
                    }
                    for point in native_cloud
                ]
            self._spatial_scene_payload = payload
        self._schedule_spatial(payload)

    def _republish_spatial_scene(self) -> None:
        with self._spatial_scene_lock:
            if self._spatial_scene_payload is not None:
                self.ar_publish_spatial_scene(self._native_spatial_objects, self._native_spatial_cloud)

    @rpc  # type: ignore[untyped-decorator]
    def ar_publish_spatial_task(self, task: dict[str, Any]) -> None:
        if "held_object" in task:
            held = task["held_object"]
            if held is not None:
                held = {**held, "group_id": "manipulator"}
            with self._spatial_scene_lock:
                incoming = task.get("held_revision", 0)
                if incoming > self._spatial_held_revision:
                    self._spatial_held_revision = incoming
                    self._spatial_held_object = held
                    self._schedule_spatial({
                        "type": "spatial_held_object", "held_object": held, "revision": incoming
                    })
        for progress in task.get("tasks", [task]):
            if isinstance(progress.get("reason"), str):
                progress = {**progress, "reason": _short_spatial_reason(progress["reason"])}
            with self._spatial_scene_lock:
                previous = self._spatial_tasks.get(progress["task_id"])
                if previous is not None and progress["revision"] <= previous["revision"]:
                    continue
                self._spatial_tasks[progress["task_id"]] = dict(progress)
                if progress.get("outcome") is not None:
                    self._spatial_task_owners.pop(progress["task_id"], None)
            self._schedule_spatial({"type": "spatial_task", **progress})

        def update_busy() -> None:
            self._update_spatial_agent_busy()
            self._broadcast_interaction()

        self._loop.call_soon_threadsafe(update_busy)

    def _update_spatial_agent_busy(self) -> None:
        """Union native agent turns, pending handoff and reserved spatial tasks."""
        controller = self._interaction_controller
        agent = getattr(self, "_agent_service", None)
        with self._spatial_scene_lock:
            task_busy = any(
                progress.get("outcome") is None or bool(progress.get("uncertain"))
                for progress in self._spatial_tasks.values()
            )
        controller.state.set_agent_busy(
            getattr(controller, "mode_task", None) is not None
            or (agent is not None and not agent.idle)
            or task_busy
        )

    def _spatial_reconnect(self, client_id: str) -> None:
        camera_view = self._workbench_camera_view
        if camera_view is not None:
            self._send_workbench_camera_view(client_id, camera_view)
        scene = getattr(self, "_spatial_scene_payload", None)
        if scene is not None:
            self._schedule_spatial(scene, client_id)
        with self._spatial_scene_lock:
            tasks = tuple(self._spatial_tasks.values())
            held = self._spatial_held_object
            held_revision = self._spatial_held_revision
        self._schedule_spatial(
            {"type": "spatial_held_object", "held_object": held, "revision": held_revision}, client_id
        )
        for task in tasks:
            self._schedule_spatial({"type": "spatial_task", **task}, client_id)

    def _retire_spatial_task(
        self, reason: str, actor_session: str | None = None, *, defer_rpc: bool = False
    ) -> None:
        self._invalidate_placement_preparation(actor_session)
        for client_id in tuple(self._spatial_replacements):
            if actor_session is None or actor_session == client_id:
                self._spatial_replacements.pop(client_id, None)
        for client_id in tuple(self._advisory_previews):
            if actor_session is None or actor_session == client_id:
                self._cancel_advisory_preview(client_id)
        if self._spatial_intent is not None:
            stop = self._spatial_intent.ar_spatial_stop
            if defer_rpc:
                self._loop.run_in_executor(None, stop, reason, actor_session)
            else:
                stop(reason, actor_session)
        previews = getattr(self, "_spatial_previews", {})
        if actor_session is None:
            previews.clear()
        else:
            self._spatial_previews = {
                key: identity
                for key, identity in previews.items()
                if identity["actor_session"] != actor_session
            }
