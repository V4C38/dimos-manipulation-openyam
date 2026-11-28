"""Fresh RGB-D snapshot perception, independent of historical localization memory."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import os
from pathlib import Path
import threading
import time
from typing import Any, Literal

import numpy as np
from pydantic import Field
from reactivex.disposable import Disposable
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.perception.detection.type.detection3d.imageDetections3DPC import ImageDetections3DPC
from dimos.perception.detection.type.detection3d.pointcloud import Detection3DPC
from dimos.perception.detection.type.detection3d.pointcloud_filters import statistical
from dimos.perception.experimental.object import Object, aggregate_pointclouds, to_detection3d_array
from dimos.protocol.service.spec import BaseConfig
from openyam_coordinator_agentic.observation_registry import Observation, ObservationRegistry

MAX_PRESENTATION_POINTS = 4000
ROBOT_BASE_HALF_WIDTH_M = 0.15
PICKUP_DEPTH_TOLERANCE_M = 0.012
PICKUP_MIN_MATCH_FRACTION = 0.70


def _record_scan_evidence(directory: Path, color, depth, info, world_from_optical, detections, eroded):
    directory.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        directory / f"scan-{round(depth.ts * 1e9)}.npz",
        color_bgr=color.to_opencv(),
        depth=depth.data,
        color_ts=color.ts,
        depth_ts=depth.ts,
        optical_frame=info.frame_id,
        K=np.asarray(info.K).reshape(3, 3),
        world_from_optical=world_from_optical.to_matrix(),
        labels=np.asarray([d.name for d in detections], dtype=str),
        mask_shape=np.asarray(depth.data.shape),
        raw_masks=np.asarray([np.packbits(np.asarray(d.mask, dtype=bool)) for d in detections]),
        eroded_masks=np.asarray([np.packbits(np.asarray(d.mask, dtype=bool)) for d in eroded]),
    )


class SnapshotImageDetections3DPC(ImageDetections3DPC):
    """Native depth lifting with package-owned pixel erosion applied exactly once.

    The pinned native container hardcodes Detection3DPC's relative 0.9 mask
    scaling. Its per-detection API permits disabling that extra erosion; all
    depth unprojection, clustering and transforms remain native.
    """

    @classmethod
    def from_depth(
        cls, detections_2d, depth, camera_info, world_to_optical_transform, filters=None
    ):
        lifted = [
            Detection3DPC.from_depth(
                det, depth, camera_info, world_to_optical_transform, filters, mask_scale=1.0
            )
            for det in detections_2d
        ]
        return cls(image=detections_2d.image, detections=[det for det in lifted if det is not None])


class GraspPerceptionConfig(BaseConfig):
    object_voxel_downsample_m: float = Field(default=0.002, gt=0)
    object_mask_erode_pixels: int = Field(default=1, ge=0)
    object_outlier_neighbors: int = Field(default=12, ge=1)
    object_outlier_std_ratio: float = Field(default=0.75, gt=0)
    detector_image_size: int = Field(default=1280, ge=320)
    max_frame_age_s: float = Field(default=2.0, gt=0)
    max_rgb_depth_skew_s: float = Field(default=0.03, gt=0)
    object_surface_margin_m: float = Field(default=0.003, ge=0)


class DenseObjectSceneRegistrationConfig(ModuleConfig, GraspPerceptionConfig):
    support_plane_z_m: float
    target_frame: str = "world"
    distance_threshold: float = Field(default=0.05, gt=0)
    bench_center_m: tuple[float, float, float] | None = None
    bench_size_m: tuple[float, float, float] | None = None
    bench_quaternion_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


class DenseObjectSceneRegistrationModule(Module):
    """One bounded latest frame pair; each requested scan replaces queried labels."""

    config: DenseObjectSceneRegistrationConfig
    color_image: In[Image]
    depth_image: In[Image]
    camera_info: In[CameraInfo]
    tf: In[TFMessage]
    objects: Out[list[Object]]
    detections_3d: Out[Detection3DArray]
    pointcloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.registry = ObservationRegistry(self.config.distance_threshold)
        self._frames_lock = threading.Lock()
        self._scan_lock = threading.Lock()
        self._scene_commit_lock = threading.RLock()
        self._cleared_at = -float("inf")
        self._clear_revision: int | None = None
        self._depth = self._camera_info = None
        self._recent_color: deque[Image] = deque(maxlen=4)
        self._recent_depth: deque[Image] = deque(maxlen=4)
        self._detectors: dict[bool, Any] = {}
        self._latest_scene_snapshot = None

    @rpc
    def start(self) -> None:
        super().start()
        # Subscribe before the first RGB-D snapshot so the optical and mount edges are buffered.
        _ = self.tfbuffer
        self.register_disposable(
            Disposable(self.color_image.subscribe(lambda value: self._receive("_color", value)))
        )
        self.register_disposable(
            Disposable(self.depth_image.subscribe(lambda value: self._receive("_depth", value)))
        )
        self.register_disposable(
            Disposable(self.camera_info.subscribe(lambda value: self._receive("_camera_info", value)))
        )

    def _receive(self, name: str, value: Any) -> None:
        with self._frames_lock:
            if name == "_camera_info":
                self._camera_info = value
            elif np.isfinite(value.ts):
                if name == "_color":
                    self._recent_color.append(value)
                else:
                    self._recent_depth.append(value)
                    if self._depth is None or value.ts >= self._depth.ts:
                        self._depth = value

    def _scan_frames(self) -> tuple[Image, Image, CameraInfo]:
        with self._frames_lock:
            colors, depths = tuple(self._recent_color), tuple(self._recent_depth)
            info = self._camera_info
        if not colors or not depths or info is None:
            raise RuntimeError("No RGB-D snapshot available")
        pairs = (
            (color, depth) for color in colors for depth in depths
            if abs(color.ts - depth.ts) <= self.config.max_rgb_depth_skew_s
            and color.shape[:2] == depth.shape[:2] == (info.height, info.width)
            and color.frame_id == depth.frame_id == info.frame_id
        )
        pair = max(pairs, key=lambda pair: (min(pair[0].ts, pair[1].ts),
                                          -abs(pair[0].ts - pair[1].ts)), default=None)
        if pair is None:
            raise RuntimeError("Waiting for synchronized RGB-D frames")
        return pair[0], pair[1], info

    @rpc
    def scan(self, names: list[str], window_s: float = 0.0) -> list[dict[str, Any]]:
        """Scan the latest synchronized pair; window_s never enables history fusion."""
        if not names or len(set(names)) != len(names):
            raise ValueError("Provide distinct object labels")
        return self._scan(names)

    @rpc
    def scan_workbench(self, issued_at: float | None = None) -> list[dict[str, Any]]:
        """Detect recognized objects across the prompt-free model vocabulary."""
        return self._scan(None, issued_at)

    def _scan(self, names: list[str] | None, issued_at: float | None = None) -> list[dict[str, Any]]:
        issued_at = time.monotonic() if issued_at is None else issued_at
        import cv2

        from dimos.perception.detection.detectors.yoloe import Yoloe2DDetector, YoloePromptMode

        with self._scan_lock:
            prompt_free = names is None
            detector = self._detectors.get(prompt_free)
            if detector is None:
                detector = Yoloe2DDetector(
                    prompt_mode=YoloePromptMode.LRPC if prompt_free else YoloePromptMode.PROMPT,
                    max_area_ratio=None,
                )
                detector.model.overrides.update(
                    imgsz=self.config.detector_image_size, retina_masks=True
                )
                self._detectors[prompt_free] = detector
            if names is not None:
                detector.set_prompts(text=names)
            color, depth, info = self._scan_frames()
            now = time.time()
            ages = [now - color.ts, now - depth.ts]
            if any(not np.isfinite(a) or a < -0.1 or a > self.config.max_frame_age_s for a in ages):
                raise RuntimeError("RGB-D frames are stale or invalid")
            transform = self.tfbuffer.get(info.frame_id, self.config.target_frame, color.ts)
            if transform is None:
                raise RuntimeError("No optical/world transform for snapshot")
            detections = detector.predict_image(color)
            eroded = []
            for detection in detections:
                mask = getattr(detection, "mask", None)
                if mask is None:
                    raise RuntimeError("YOLOE masks are required for grasp geometry")
                n = self.config.object_mask_erode_pixels
                mask = (
                    cv2.erode(mask.astype(np.uint8), np.ones((2 * n + 1, 2 * n + 1), np.uint8))
                    if n
                    else mask
                )
                eroded.append(replace(detection, mask=mask))
            evidence_dir = os.environ.get("OPENYAM_SCAN_EVIDENCE_DIR")
            if evidence_dir:
                _record_scan_evidence(
                    Path(evidence_dir), color, depth, info, -transform, detections, eroded
                )
            detections = type(detections)(image=color, detections=eroded)
            lifted = SnapshotImageDetections3DPC.from_depth(
                detections,
                depth,
                info,
                transform,
                filters=[
                    statistical(
                        self.config.object_outlier_neighbors, self.config.object_outlier_std_ratio
                    )
                ],
            )
            candidates = []
            for det in lifted:
                points = det.pointcloud.points_f32()
                valid = np.isfinite(points).all(axis=1) & (
                    points[:, 2]
                    > self.config.support_plane_z_m + self.config.object_surface_margin_m
                )
                if prompt_free and self.config.bench_center_m and self.config.bench_size_m:
                    bench_from_world = Rotation.from_quat(self.config.bench_quaternion_xyzw).inv()
                    relative_xy = bench_from_world.apply(points - self.config.bench_center_m)[:, :2]
                    valid &= (np.abs(relative_xy) <= np.asarray(self.config.bench_size_m[:2]) / 2).all(
                        axis=1
                    )
                keep = np.flatnonzero(valid)
                if len(keep) < 10:
                    continue
                cloud = PointCloud2(
                    det.pointcloud.pointcloud.select_by_index(keep.tolist()),
                    self.config.target_frame,
                    color.ts,
                ).voxel_downsample(self.config.object_voxel_downsample_m)
                points = cloud.points_f32()
                lower, upper = points.min(axis=0), points.max(axis=0)
                center = (lower + upper) / 2
                # The fixed OpenYAM base is at the world origin. Reject the detection
                # as a pickup target while retaining the same depth for collision checks.
                if upper[2] >= 0 and (np.abs(center[:2]) <= ROBOT_BASE_HALF_WIDTH_M).all():
                    continue
                obj = Object(
                    center=Vector3(*center),
                    size=Vector3(*np.maximum(upper - lower, self.config.object_voxel_downsample_m)),
                    pose=PoseStamped(
                        frame_id=self.config.target_frame, ts=color.ts, position=Vector3(*center)
                    ),
                    pointcloud=cloud,
                    name=det.name,
                    confidence=det.confidence,
                    class_id=det.class_id,
                    track_id=det.track_id,
                    bbox=det.bbox,
                    image=color,
                    ts=color.ts,
                    frame_id=self.config.target_frame,
                    camera_transform=-transform,
                )
                candidates.append((det.name, tuple(float(v) for v in center), color.ts, obj))
            with self._scene_commit_lock:
                if issued_at <= self._cleared_at:
                    raise ValueError("Scan was cleared")
                snapshot = depth, -transform, info
                updates = self.registry.replace_labels(names, candidates, scene_snapshot=snapshot)
                for observation in updates:
                    observation.geometry.object_id = observation.object_id
                objects = [o.geometry for o in self.registry.snapshot() if o.state == "observed"]
                self._latest_scene_snapshot = snapshot
                self.objects.publish(objects)
                self.detections_3d.publish(
                    to_detection3d_array(objects, frame_id=self.config.target_frame, ts=color.ts)
                )
                cloud = aggregate_pointclouds(objects)
                cloud.frame_id, cloud.ts = self.config.target_frame, color.ts
                self.pointcloud.publish(cloud)
                return [
                    {
                        "id": o.object_id,
                        "object_id": o.object_id,
                        "label": o.label,
                        "name": o.label,
                        "position": list(o.center),
                        "revision": o.revision,
                        "timestamp": o.timestamp,
                    }
                    for o in updates
                ]

    @rpc
    def get_id(self, target: str) -> str:
        return self.registry.resolve(target).object_id

    @rpc
    def get_pointcloud(self, target: str) -> PointCloud2:
        return self.registry.resolve(target).geometry.pointcloud

    @rpc
    def get_position(self, target: str) -> Vector3:
        return Vector3(*self.registry.resolve(target).center)

    @rpc
    def forget(self, object_id: str) -> None:
        self.registry.set_state(object_id, "held")

    @rpc
    def scene_cloud(self) -> PointCloud2 | None:
        """The latest full depth cloud, including support and unqueried geometry."""
        snapshot = self._latest_scene_snapshot
        return None if snapshot is None else self._project_scene_cloud(snapshot)

    @staticmethod
    def _project_scene_cloud(snapshot: Any) -> PointCloud2:
        depth, world_from_optical, info = snapshot
        z = np.asarray(depth.data, dtype=np.float32)
        if depth.data.dtype == np.uint16:
            z = z * 0.001
        rows, cols = np.indices(z.shape)
        valid = np.isfinite(z) & (z > 0) & (z < 2.0)
        points = np.column_stack(
            (
                (cols[valid] - info.K[2]) * z[valid] / info.K[0],
                (rows[valid] - info.K[5]) * z[valid] / info.K[4],
                z[valid],
            )
        )
        return PointCloud2.from_numpy(points, frame_id=info.frame_id, timestamp=depth.ts).transform(
            world_from_optical
        )

    @rpc
    def get_objects(self) -> list[dict[str, Any]]:
        return [self._describe(o) for o in self.registry.snapshot()]

    def _describe(self, observation: Observation) -> dict[str, Any]:
        geometry = observation.geometry
        return {
            "object_id": observation.object_id,
            "name": observation.label,
            "label": observation.label,
            "confidence": float(geometry.confidence),
            "position": list(observation.center),
            "revision": observation.revision,
            "timestamp": observation.timestamp,
            "state": observation.state,
            "frame_id": self.config.target_frame,
            "size": [float(v) for v in geometry.size.to_numpy()],
            "quaternion_xyzw": geometry.pose.orientation.to_list(),
        }

    @rpc
    def get_spatial_scene(self) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
        """Read boxes and bounded presentation points from the same registry snapshot."""
        snapshot = self.registry.snapshot()
        observed = [o for o in snapshot if o.state == "observed"]
        clouds = []
        points_per_object = MAX_PRESENTATION_POINTS // max(1, len(observed))
        for observation in observed:
            points = observation.geometry.pointcloud.points_f32()
            indices = np.linspace(
                0, len(points) - 1, min(len(points), points_per_object), dtype=int
            )
            clouds.extend(
                {
                    "object_id": observation.object_id,
                    "position": position,
                    "height_m": position[2] - self.config.support_plane_z_m,
                }
                for position in points[indices].tolist()
            )
        return [self._describe(o) for o in snapshot], clouds

    @rpc
    def get_versioned_spatial_scene(self) -> tuple[
        list[dict[str, Any]], list[dict[str, Any]], int, int | None
    ]:
        with self._scene_commit_lock:
            objects, points = self.get_spatial_scene()
            return objects, points, self.registry.revision, self._clear_revision

    @rpc
    def clear_workbench_observations(self) -> None:
        with self._scene_commit_lock:
            self._cleared_at = time.monotonic()
            self.registry.clear_observed()
            self._clear_revision = self.registry.revision
            now = time.time()
            self.objects.publish([])
            self.detections_3d.publish(
                to_detection3d_array([], frame_id=self.config.target_frame, ts=now)
            )
            self.pointcloud.publish(PointCloud2.from_numpy(
                np.empty((0, 3), dtype=np.float32), frame_id=self.config.target_frame,
                timestamp=now,
            ))

    @rpc
    def get_live_workbench_depth(self, after_ts: float) -> dict[str, Any] | None:
        snapshot = self._live_depth_snapshot(after_ts)
        if snapshot is None:
            return None
        view = self._project_workbench_depth(*snapshot)
        return {**view, "depth_ts": snapshot[0].ts} if view is not None else None

    def _live_depth_snapshot(self, after_ts: float = 0.0) -> tuple[Any, Any, Any] | None:
        with self._frames_lock:
            depth, info = self._depth, self._camera_info
        if (depth is None or info is None or not np.isfinite(depth.ts)
                or depth.ts <= after_ts
                or not -0.1 <= time.time() - depth.ts <= self.config.max_frame_age_s
                or depth.frame_id != info.frame_id
                or depth.data.shape != (info.height, info.width)):
            return None
        transform = self.tfbuffer.get(info.frame_id, self.config.target_frame, depth.ts)
        if transform is None:
            return None
        return depth, -transform, info

    @rpc
    def get_workbench_camera_view(self) -> dict[str, Any] | None:
        snapshot = self._latest_scene_snapshot
        return None if snapshot is None else self._project_workbench_depth(*snapshot)

    def _project_workbench_depth(self, depth: Any, base_from_optical: Any, info: Any) -> dict[str, Any] | None:
        from dimos.ar.replication.spatial_objects import (
            MAX_WORKBENCH_DEPTH_POINTS,
            workbench_intrinsics,
        )

        intrinsics = workbench_intrinsics(info)
        if intrinsics is None:
            return None
        raw = depth.data
        depth_m = raw.astype(np.float32)
        if raw.dtype == np.uint16:
            depth_m *= 0.001
        valid = np.flatnonzero(np.isfinite(depth_m) & (depth_m > 0) & (depth_m < 2.0))
        if len(valid) > MAX_WORKBENCH_DEPTH_POINTS:
            valid = valid[np.linspace(0, len(valid) - 1, MAX_WORKBENCH_DEPTH_POINTS, dtype=int)]
        rows, cols = np.unravel_index(valid, raw.shape)
        z = depth_m[rows, cols]
        points = np.column_stack((
            (cols - intrinsics["cx"]) * z / intrinsics["fx"],
            (rows - intrinsics["cy"]) * z / intrinsics["fy"],
            z,
        ))
        points = points @ base_from_optical.rotation.to_rotation_matrix().T
        points += base_from_optical.translation.to_numpy()
        return {
            "camera_intrinsics": intrinsics,
            "camera_optical_pose": {
                "position": base_from_optical.translation.to_list(),
                "orientation": base_from_optical.rotation.to_list(),
            },
            "bench_top_z_m": self.config.support_plane_z_m,
            "depth_points": np.round(points, decimals=3).tolist(),
        }

    @rpc
    def get_object_pointcloud_by_object_id(self, object_id: str) -> PointCloud2:
        return self.get_pointcloud(object_id)

    @rpc
    def get_full_scene_pointcloud(
        self, exclude_object_id: str | None = None, voxel_size: float | None = None
    ) -> PointCloud2 | None:
        cloud = self.scene_cloud()
        if cloud is None:
            return None
        if exclude_object_id is not None:
            observed = self.registry.resolve(exclude_object_id).geometry.pointcloud
            cloud = self._exclude_scene_object(cloud, observed)
        return cloud.voxel_downsample(voxel_size) if voxel_size is not None else cloud

    @rpc
    def get_pickup_snapshot(
        self, object_id: str, observation_revision: int
    ) -> tuple[PointCloud2, PointCloud2]:
        with self._scene_commit_lock:
            try:
                observation = self.registry.resolve(object_id)
            except LookupError as exc:
                raise ValueError("Object observation changed; scan again") from exc
            if (
                observation.object_id != object_id or observation.revision != observation_revision
                or observation.state != "observed"
            ):
                raise ValueError("Object observation changed; scan again")
            snapshot = observation.scene_snapshot
            if snapshot is None:
                raise ValueError("Matching scene geometry is unavailable")
            observed = observation.geometry.pointcloud
        scene = self._project_scene_cloud(snapshot)
        return observed, self._exclude_scene_object(scene, observed).voxel_downsample(0.003)

    @rpc
    def get_live_pickup_snapshot(
        self, object_id: str, observation_revision: int | None = None
    ) -> tuple[PointCloud2, PointCloud2]:
        """Corroborate the detected surface with live depth before planning motion."""
        with self._scene_commit_lock:
            observation = self.registry.resolve(object_id)
            if (
                observation.object_id != object_id or observation.state != "observed"
                or (observation_revision is not None and observation.revision != observation_revision)
            ):
                raise ValueError("Object detection changed. Detect again.")
            observed = observation.geometry.pointcloud
        snapshot = self._live_depth_snapshot()
        if snapshot is None:
            raise ValueError("Live depth unavailable")
        verified = self._verify_pickup_depth(observed, snapshot)
        if not self.confirm_pickup_source(object_id, observation.revision):
            raise ValueError("Object detection changed. Detect again.")
        scene = self._project_scene_cloud(snapshot)
        return verified, self._exclude_scene_object(scene, verified).voxel_downsample(0.003)

    @staticmethod
    def _verify_pickup_depth(observed: PointCloud2, snapshot: tuple[Any, Any, Any]) -> PointCloud2:
        depth, world_from_optical, info = snapshot
        optical = observed.transform(-world_from_optical).points_f32()
        valid = np.isfinite(optical).all(axis=1) & (optical[:, 2] > 0)
        x, y, z = optical[valid].T
        fx, fy, cx, cy = info.K[0], info.K[4], info.K[2], info.K[5]
        cols, rows = np.rint(fx * x / z + cx), np.rint(fy * y / z + cy)
        inside = (rows >= 0) & (rows < info.height) & (cols >= 0) & (cols < info.width)
        rows, cols = rows[inside].astype(int), cols[inside].astype(int)
        # A live pixel supplies one independent depth sample even when several
        # old points project into it. The front surface is the visible one.
        pixels, inverse = np.unique(rows * info.width + cols, return_inverse=True)
        expected_z = np.full(len(pixels), np.inf, dtype=np.float32)
        np.minimum.at(expected_z, inverse, z[inside])
        rows, cols = np.divmod(pixels, info.width)
        z = depth.data[rows, cols].astype(np.float32)
        if depth.data.dtype == np.uint16:
            z *= 0.001
        matched = (z > 0) & (np.abs(z - expected_z) <= PICKUP_DEPTH_TOLERANCE_M)
        expected_count = len(pixels) + len(optical) - int(inside.sum())
        if matched.sum() < max(10, PICKUP_MIN_MATCH_FRACTION * expected_count):
            raise ValueError("Object moved or is obscured. Detect again.")
        z = z[matched]
        points = np.column_stack(((cols[matched] - cx) * z / fx, (rows[matched] - cy) * z / fy, z))
        return PointCloud2.from_numpy(
            points, frame_id=info.frame_id, timestamp=depth.ts
        ).transform(world_from_optical)

    @rpc
    def confirm_pickup_source(self, object_id: str, observation_revision: int) -> bool:
        with self._scene_commit_lock:
            try:
                observation = self.registry.resolve(object_id)
            except LookupError:
                return False
            return (
                observation.object_id == object_id and observation.revision == observation_revision
                and observation.state == "observed"
            )

    def _exclude_scene_object(self, cloud: PointCloud2, observed: PointCloud2) -> PointCloud2:
        points = cloud.points_f32()
        object_points = observed.points_f32()
        radius = self.config.object_voxel_downsample_m * np.sqrt(3)
        lower = object_points.min(axis=0) - radius
        upper = object_points.max(axis=0) + radius
        near = np.flatnonzero(
            ((points >= lower) & (points <= upper)).all(axis=1)
            & (points[:, 2] > self.config.support_plane_z_m + self.config.object_surface_margin_m)
        )
        distances, _ = cKDTree(object_points).query(points[near], distance_upper_bound=radius)
        keep = np.ones(len(points), dtype=bool)
        keep[near[np.isfinite(distances)]] = False
        cloud = PointCloud2.from_numpy(
            points[keep], frame_id=cloud.frame_id, timestamp=cloud.ts
        )
        return cloud

    @rpc
    def set_object_state(
        self, object_id: str, state: Literal["observed", "held", "uncertain"]
    ) -> None:
        if state not in ("observed", "held", "uncertain"):
            raise ValueError("Invalid object state")
        self.registry.set_state(object_id, state)

    @rpc
    def retire_released_object(self, object_id: str) -> None:
        self.registry.discard(object_id)
