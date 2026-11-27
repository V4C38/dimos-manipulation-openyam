"""Fresh RGB-D snapshot perception, independent of historical localization memory."""

from __future__ import annotations

from dataclasses import replace
import threading
import time
from typing import Any, Literal

import numpy as np
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.perception.detection.type.detection3d.imageDetections3DPC import ImageDetections3DPC
from dimos.perception.detection.type.detection3d.pointcloud import Detection3DPC
from dimos.perception.detection.type.detection3d.pointcloud_filters import statistical
from dimos.perception.experimental.object import Object, aggregate_pointclouds, to_detection3d_array
from dimos.protocol.service.spec import BaseConfig
from openyam_coordinator_agentic.observation_registry import ObservationRegistry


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


class DenseObjectSceneRegistrationModule(Module):
    """One bounded latest frame pair; each requested scan replaces queried labels."""

    config: DenseObjectSceneRegistrationConfig
    color_image: In[Image]
    depth_image: In[Image]
    camera_info: In[CameraInfo]
    objects: Out[list[Object]]
    detections_3d: Out[Detection3DArray]
    pointcloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.registry = ObservationRegistry(self.config.distance_threshold)
        self._frames_lock = threading.Lock()
        self._scan_lock = threading.Lock()
        self._color = self._depth = self._camera_info = None
        self._detector = None
        self._latest_scene_snapshot = None

    def start(self) -> None:
        super().start()
        self.register_disposable(
            self.color_image.subscribe(lambda value: self._receive("_color", value))
        )
        self.register_disposable(
            self.depth_image.subscribe(lambda value: self._receive("_depth", value))
        )
        self.register_disposable(
            self.camera_info.subscribe(lambda value: self._receive("_camera_info", value))
        )

    def _receive(self, name: str, value: Any) -> None:
        with self._frames_lock:
            setattr(self, name, value)

    @rpc
    def scan(self, names: list[str], window_s: float = 0.0) -> list[dict[str, Any]]:
        """Scan the latest synchronized pair; window_s never enables history fusion."""
        import cv2

        from dimos.perception.detection.detectors.yoloe import Yoloe2DDetector, YoloePromptMode

        if not names or len(set(names)) != len(names):
            raise ValueError("Provide distinct object labels")
        with self._scan_lock:
            with self._frames_lock:
                color, depth, info = self._color, self._depth, self._camera_info
            if color is None or depth is None or info is None:
                raise RuntimeError("No RGB-D snapshot available")
            now = time.time()
            ages = [now - color.ts, now - depth.ts]
            if any(not np.isfinite(a) or a < -0.1 or a > self.config.max_frame_age_s for a in ages):
                raise RuntimeError("RGB-D frames are stale or invalid")
            if abs(color.ts - depth.ts) > self.config.max_rgb_depth_skew_s:
                raise RuntimeError("RGB and depth timestamps do not match")
            if color.shape[:2] != depth.shape[:2] or color.frame_id != depth.frame_id:
                raise RuntimeError("Depth must be aligned to the color image")
            transform = self.tf.get(info.frame_id, self.config.target_frame, color.ts)
            if transform is None:
                raise RuntimeError("No optical/world transform for snapshot")
            if self._detector is None:
                self._detector = Yoloe2DDetector(
                    prompt_mode=YoloePromptMode.PROMPT, max_area_ratio=None
                )
                self._detector.model.overrides.update(
                    imgsz=self.config.detector_image_size, retina_masks=True
                )
            self._detector.set_prompts(text=names)
            detections = self._detector.predict_image(color)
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
                keep = np.flatnonzero(
                    np.isfinite(points).all(axis=1)
                    & (
                        points[:, 2]
                        > self.config.support_plane_z_m + self.config.object_surface_margin_m
                    )
                )
                if len(keep) < 10:
                    continue
                cloud = PointCloud2(
                    det.pointcloud.pointcloud.select_by_index(keep.tolist()),
                    self.config.target_frame,
                    color.ts,
                ).voxel_downsample(self.config.object_voxel_downsample_m)
                points = cloud.points_f32()
                center = (points.max(axis=0) + points.min(axis=0)) / 2
                obj = Object(
                    center=Vector3(*center),
                    size=Vector3(*(points.max(axis=0) - points.min(axis=0))),
                    pose=PoseStamped(
                        frame_id=self.config.target_frame, ts=color.ts, position=Vector3(*center)
                    ),
                    pointcloud=cloud,
                    name=det.name,
                    confidence=det.confidence,
                    class_id=det.class_id,
                    bbox=det.bbox,
                    image=color,
                    ts=color.ts,
                    frame_id=self.config.target_frame,
                    camera_transform=-transform,
                )
                candidates.append((det.name, tuple(float(v) for v in center), color.ts, obj))
            updates = self.registry.replace_labels(names, candidates)
            for observation in updates:
                observation.geometry.object_id = observation.object_id
            objects = [o.geometry for o in self.registry.snapshot() if o.state == "observed"]
            self._latest_scene_snapshot = (depth, -transform, info)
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
        if self._latest_scene_snapshot is None:
            return None
        depth, world_from_optical, info = self._latest_scene_snapshot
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
        return [
            {
                "object_id": o.object_id,
                "name": o.label,
                "label": o.label,
                "position": list(o.center),
                "revision": o.revision,
                "timestamp": o.timestamp,
                "state": o.state,
                "frame_id": self.config.target_frame,
                "size": [float(v) for v in o.geometry.size.to_numpy()],
                "quaternion_xyzw": [
                    o.geometry.pose.orientation.x,
                    o.geometry.pose.orientation.y,
                    o.geometry.pose.orientation.z,
                    o.geometry.pose.orientation.w,
                ],
            }
            for o in self.registry.snapshot()
        ]

    @rpc
    def get_object_pointcloud_by_object_id(self, object_id: str) -> PointCloud2:
        return self.get_pointcloud(object_id)

    @rpc
    def get_full_scene_pointcloud(self) -> PointCloud2 | None:
        return self.scene_cloud()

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
