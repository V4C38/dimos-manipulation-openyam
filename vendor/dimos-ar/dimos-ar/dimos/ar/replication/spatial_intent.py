"""Optional package intent contract and AR-owned transport/frame bridge."""

from __future__ import annotations

import asyncio
from dataclasses import asdict
import threading
import time
from typing import Any, Protocol

import numpy as np

from dimos.ar.replication.spatial_objects import validate_cloud, validate_objects
from dimos.ar.spatial import transform_pose
from dimos.ar.websocket.protocol import encode_text
from dimos.core.core import rpc
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.spec.utils import Spec
from dimos.utils.transform_utils import pose_to_matrix


class ARSpatialIntentSpec(Spec, Protocol):  # type: ignore[misc]
    def ar_spatial_admit(
        self, staged: dict[str, Any], admission: dict[str, Any]
    ) -> dict[str, Any]: ...
    def ar_motion_preview_receipt(
        self,
        identity: dict[str, Any],
        completed: bool,
        active_localized_xr: bool,
        complete_bulk: bool,
        frame_loop_running: bool,
    ) -> bool: ...
    def ar_spatial_stop(self, reason: str, actor_session: str | None = None) -> None: ...
    def ar_spatial_snapshot(self) -> dict[str, Any]: ...
    def ar_spatial_heartbeat(
        self, actor_session: str, control_epoch: str, deadline: float
    ) -> None: ...


class SpatialIntentBridge:
    """AR retains drafts and frame conversion; the package retains accepted intent."""

    _spatial_intent: ARSpatialIntentSpec | None = None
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
        self._native_spatial_objects: list[dict[str, Any]] = []
        self._spatial_scene_payload: dict[str, Any] | None = None
        self._spatial_tasks: dict[str, dict[str, Any]] = {}
        self._spatial_previews: dict[str, dict[str, Any]] = {}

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

    def _on_spatial_intent_request(self, request: Any, client_id: str) -> None:
        result: dict[str, Any] = {"status": "rejected", "reason": "spatial intent unavailable"}
        intent_service = self._spatial_intent
        if intent_service is not None:
            frames = self._localization.frames
            state = self._interaction_controller.state
            previous = state.consumed_object_task(
                request.object_id, request.target_revision, request.epoch
            )
            if previous is not None:
                result = state.admit_object_target(
                    request.object_id,
                    request.target_revision,
                    client_id,
                    request.epoch,
                    lambda _: {},
                )
                self._ws_server.schedule_send_to_client(
                    client_id,
                    encode_text(
                        {
                            "type": "spatial_intent_result",
                            "request_id": request.request_id,
                            **result,
                        }
                    ),
                )
                return
            with self._spatial_scene_lock:
                observed = self._spatial_objects.get(request.object_id)
            if observed is None or observed["observation_revision"] != request.observation_revision:
                result = {"status": "stale", "reason": "object observation changed"}
            elif (
                request.shared_frame_id != frames.shared_frame_id
                or request.odom_reference_id != frames.odom_reference_id
            ):
                result = {"status": "stale", "reason": "frame reference changed"}
            elif not self.ar_spatial_actor_context(client_id)["active_localized_xr"]:
                result = {"status": "rejected", "reason": "active localized XR required"}
            else:

                def submit(target: Any) -> dict[str, Any]:
                    staged = {
                        "object_id": request.object_id,
                        "observation_revision": request.observation_revision,
                        "target_revision": request.target_revision,
                        "actor_session": client_id,
                        "shared_frame_id": frames.shared_frame_id,
                        "odom_reference_id": frames.odom_reference_id,
                        "object_pose": pose_to_matrix(
                            Pose(list(target.position), list(target.orientation))
                        ).tolist(),
                        "observed_box_pose": pose_to_matrix(
                            Pose(observed["position"], observed["orientation"])
                        ).tolist(),
                        "box_size": observed["size"],
                    }
                    admission = {
                        "actor_session": client_id,
                        "group_id": "manipulator",
                        "control_epoch": state.epoch,
                        "shared_frame_id": frames.shared_frame_id,
                        "odom_reference_id": frames.odom_reference_id,
                        "native_from_shared": np.linalg.inv(frames.T_map_native).tolist(),
                        "observation_revision": observed["observation_revision"],
                    }
                    return intent_service.ar_spatial_admit(staged, admission)

                result = state.admit_object_target(
                    request.object_id, request.target_revision, client_id, request.epoch, submit
                )
        self._ws_server.schedule_send_to_client(
            client_id,
            encode_text(
                {"type": "spatial_intent_result", "request_id": request.request_id, **result}
            ),
        )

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
        accepted = self._spatial_intent.ar_motion_preview_receipt(
            identity,
            receipt.status == "completed",
            actor["active_localized_xr"],
            actor["complete_bulk"],
            actor["active_localized_xr"],
        )
        if accepted:
            self._spatial_previews.pop(receipt.preview_id, None)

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

    def _schedule_spatial(self, payload: dict[str, Any], client_id: str | None = None) -> None:
        async def publish() -> None:
            body = await self._ws_server.prepare_outbound_async(payload)
            if client_id is None:
                self._ws_server.schedule_broadcast_text(encode_text(body))
            else:
                self._ws_server.schedule_send_to_client(client_id, encode_text(body))

        self._loop.call_soon_threadsafe(lambda: asyncio.create_task(publish()))

    @rpc  # type: ignore[untyped-decorator]
    def ar_publish_spatial_scene(
        self, objects: list[dict[str, Any]], cloud: list[list[float]] | None = None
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
        points = validate_cloud(cloud) if cloud is not None else None
        if points is not None:
            points = [(frames.T_map_native @ np.array([*p, 1]))[:3].tolist() for p in points]
        with self._spatial_scene_lock:
            self._native_spatial_objects = [dict(item) for item in objects]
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
            if points is not None:
                payload["points"] = points
            self._spatial_scene_payload = payload
        self._schedule_spatial(payload)

    @rpc  # type: ignore[untyped-decorator]
    def ar_publish_spatial_task(self, task: dict[str, Any]) -> None:
        for progress in task.get("tasks", [task]):
            self._spatial_tasks[progress["task_id"]] = dict(progress)
            self._schedule_spatial({"type": "spatial_task", **progress})

        def update_busy() -> None:
            self._update_spatial_agent_busy()
            self._broadcast_interaction()

        self._loop.call_soon_threadsafe(update_busy)

    def _update_spatial_agent_busy(self) -> None:
        """Union native agent turns, pending handoff and reserved spatial tasks."""
        controller = self._interaction_controller
        agent = getattr(self, "_agent_service", None)
        task_busy = any(
            progress.get("outcome") is None or bool(progress.get("uncertain"))
            for progress in getattr(self, "_spatial_tasks", {}).values()
        )
        controller.state.set_agent_busy(
            getattr(controller, "mode_task", None) is not None
            or (agent is not None and not agent.idle)
            or task_busy
        )

    def _spatial_reconnect(self, client_id: str) -> None:
        scene = getattr(self, "_spatial_scene_payload", None)
        if scene is not None:
            self._schedule_spatial(scene, client_id)
        for task in getattr(self, "_spatial_tasks", {}).values():
            self._schedule_spatial({"type": "spatial_task", **task}, client_id)

    def _retire_spatial_task(self, reason: str, actor_session: str | None = None) -> None:
        if self._spatial_intent is not None:
            self._spatial_intent.ar_spatial_stop(reason, actor_session)
        previews = getattr(self, "_spatial_previews", {})
        if actor_session is None:
            previews.clear()
        else:
            self._spatial_previews = {
                key: identity
                for key, identity in previews.items()
                if identity["actor_session"] != actor_session
            }
