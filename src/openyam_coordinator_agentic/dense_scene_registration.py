"""Fresh RGB-D snapshot perception, independent of historical localization memory."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
from itertools import product
import os
from pathlib import Path
import threading
import time
from typing import Any, Literal
from uuid import uuid4

import numpy as np
from pydantic import Field
from reactivex.disposable import Disposable
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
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
from dimos.utils.logging_config import setup_logger
from openyam_coordinator_agentic.grasp_quality import RoundShell, fit_round_shell
from openyam_coordinator_agentic.manipulation_intent import Matrix, rigid_matrix
from openyam_coordinator_agentic.observation_registry import Observation, ObservationRegistry
from openyam_coordinator_agentic.placement_query import (
    HorizontalDisplacement,
    PlacementDestination,
    PlacementFootprint,
    PlacementSupport,
    PlacementSupportState,
)

logger = setup_logger()

MAX_PRESENTATION_POINTS = 4000
ROBOT_BASE_HALF_WIDTH_M = 0.15
WORKBENCH_MIN_OBJECT_HEIGHT_M = 0.015
PICKUP_DEPTH_TOLERANCE_M = 0.012
PICKUP_MIN_MATCH_FRACTION = 0.70
PICKUP_SHAPE_CONFIDENCE = 0.45
FOCUSED_SCAN_FALLBACK_CONFIDENCE = 0.25
WORKBENCH_FRAME_MARGIN_PX = 2
FOCUSED_SCAN_FRESH_PAIR_TIMEOUT_S = 0.5


@dataclass(kw_only=True)
class ObservedObject(Object):
    display_bottom_extension_m: float = 0.0


@dataclass(frozen=True)
class ObservedFootprint:
    object_id: str
    revision: int
    pose: Matrix
    size: tuple[float, float, float]
    timestamp: float


@dataclass(frozen=True)
class ReleasedFootprintEvidence:
    name: str
    observed: ObservedFootprint | None
    depth_ts: float = 0.0
    catalog_revision: int = -1


def _remove_detached_depth_fragments(cloud: PointCloud2, voxel_m: float) -> PointCloud2:
    """Remove sparse, disconnected echoes from a clearly dominant object surface."""
    points = cloud.points_f32()
    if len(points) < 10:
        return cloud
    # On the voxelized surface, bridge ordinary sampling gaps without joining
    # depth echoes several centimetres behind the object.
    pairs = cKDTree(points).query_pairs(3 * voxel_m, output_type="ndarray")
    graph = coo_matrix(
        (np.ones(len(pairs), dtype=bool), (pairs[:, 0], pairs[:, 1])),
        shape=(len(points), len(points)),
    )
    count, labels = connected_components(graph, directed=False)
    if count <= 1:
        return cloud
    sizes = np.bincount(labels)
    dominant = int(np.argmax(sizes))
    if sizes[dominant] < 0.95 * len(points):
        return cloud
    keep = np.flatnonzero(labels == dominant)
    return PointCloud2(
        cloud.pointcloud.select_by_index(keep.tolist()), cloud.frame_id, cloud.ts,
    )


def _observed_bounds(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute collision bounds from all points in the filtered cloud."""
    return points.min(axis=0), points.max(axis=0)


def _bounds_center_sensitivity(points: np.ndarray) -> float:
    """Report how much the bounding-box center depends on the outer 5% of points."""
    lower, upper = _observed_bounds(points)
    inner_lower, inner_upper = np.quantile(points, (.05, .95), axis=0)
    return float(np.linalg.norm(((lower + upper) - (inner_lower + inner_upper))[:2] / 2))


def _restore_shell_mask_boundary(
    cloud: PointCloud2, mask: np.ndarray, depth: Image, info: CameraInfo,
    world_from_optical: Any, support_z: float, voxel_m: float, shell_fit: RoundShell | None,
    *, boundary_mask: np.ndarray | None = None, unclaimed: np.ndarray | None = None,
    color_bgr: np.ndarray | None = None,
) -> tuple[PointCloud2, np.ndarray]:
    """Add measured source pixels omitted by erosion or depth denoising."""
    if shell_fit is None:
        return cloud, mask if unclaimed is None else np.zeros_like(mask, dtype=bool)
    center, radii, _, _ = shell_fit
    nearby_pixels = mask if boundary_mask is None else boundary_mask
    rows, cols = np.nonzero(nearby_pixels & (depth.data > 0))
    transform = np.asarray(world_from_optical.to_matrix())
    measured = _measured_world_rays(depth, info, transform, rows, cols)
    above_bench = np.isfinite(measured).all(axis=1) & (measured[:, 2] > support_z + 0.008)
    measured = measured[above_bench]
    rows, cols = rows[above_bench], cols[above_bench]
    points = cloud.points_f32()
    distances, _ = cKDTree(points).query(measured, distance_upper_bound=0.010)
    shell = (np.linalg.norm((measured - center) / radii, axis=1) - 1) * radii.min()
    valid = np.isfinite(distances) & (shell >= -0.006) & (shell <= 0.004)
    if boundary_mask is not None:
        # An irregular part of the measured edge can sit off the fitted shell.
        # Claim only raw rays next to two same-depth, sole-owner object pixels.
        # This runs before voxelization, where a centroid can project onto
        # a neighboring pixel from an entirely different surface.
        edge = np.flatnonzero(~mask[rows, cols] & (distances <= 0.002))
        y, x = rows[edge], cols[edge]
        own_neighbors = np.zeros(len(edge), dtype=np.uint8)
        frame = depth.data
        edge_depth = frame[y, x].astype(float)
        tolerance = 1.0 if frame.dtype == np.uint16 else 0.001
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            ny, nx = y + dy, x + dx
            inside = (ny >= 0) & (ny < mask.shape[0]) & (nx >= 0) & (nx < mask.shape[1])
            ny, nx = ny[inside], nx[inside]
            same_depth = np.abs(frame[ny, nx].astype(float) - edge_depth[inside]) <= tolerance
            own_neighbors[inside] += mask[ny, nx] & same_depth
        valid[edge[own_neighbors >= 2]] = True
    restored_mask = mask.copy()
    restored_mask[rows[valid], cols[valid]] = True
    if unclaimed is not None:
        # Automatic ownership at a fresh pixel still needs measured geometry:
        # original near-cloud corroboration, or a ray inside the round shell.
        # This prevents a detector-mask overhang from clearing nearby clutter.
        in_lifted_surface = distances <= voxel_m * np.sqrt(3)
        inside_shell = (shell <= 0) & (shell >= -0.009)
        owned = restored_mask[rows, cols] & (in_lifted_surface | inside_shell)
        restored_mask = np.zeros_like(mask, dtype=bool)
        restored_mask[rows[owned], cols[owned]] = True
        # RGB-D continuity can corroborate sole-owner detector pixels that
        # were dropped from the ownership seeds during the lift.
        claimable = unclaimed | mask if color_bgr is not None else unclaimed
        _extend_shell_depth_boundary(
            restored_mask, claimable, depth, info, transform, center, radii, support_z,
            color_bgr=color_bgr,
        )
    boundary = measured[valid & (distances > 0.0015)]
    if not len(boundary):
        return cloud, restored_mask
    restored = PointCloud2.from_numpy(
        np.concatenate((points, boundary)), frame_id=cloud.frame_id, timestamp=cloud.ts,
    ).voxel_downsample(voxel_m)
    return restored, restored_mask


def _display_bottom_extension(
    lower: np.ndarray, upper: np.ndarray, support_z: float, round_shell: RoundShell | None,
) -> float:
    if round_shell is not None:
        center, radii, _, _ = round_shell
        # Complete only an occluded support-facing extent. Depth below the
        # fitted equator and a measured crown corroborate the resting fit.
        crown = center[2] + radii[2]
        if support_z < lower[2] < center[2] and abs(upper[2] - crown) <= 0.012:
            return float(lower[2] - support_z)
    return 0.0


def _claim_measured_shell_edge(
    mask: np.ndarray, claimable: np.ndarray, cloud: PointCloud2, depth: Image, info: CameraInfo,
    world_from_optical: Any, support_z: float,
) -> None:
    """Claim a single measured rim pixel adjacent to current object ownership."""
    import cv2

    frame = depth.data
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    adjacent = cv2.dilate(mask.astype(np.uint8), cross).astype(bool)
    rows, cols = np.nonzero(adjacent & ~mask & claimable & np.isfinite(frame) & (frame > 0))
    count = np.zeros(len(rows), dtype=np.uint8)
    z = frame[rows, cols].astype(float)
    tolerance = 1.0 if frame.dtype == np.uint16 else 0.001
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy == dx == 0:
                continue
            ny, nx = rows + dy, cols + dx
            inside = (ny >= 0) & (ny < mask.shape[0]) & (nx >= 0) & (nx < mask.shape[1])
            y, x = ny[inside], nx[inside]
            count[inside] += mask[y, x] & (np.abs(frame[y, x].astype(float) - z[inside]) <= tolerance)
    rows, cols = rows[count >= 2], cols[count >= 2]
    if not len(rows):
        return
    measured = _measured_world_rays(depth, info, world_from_optical.to_matrix(), rows, cols)
    distances, _ = cKDTree(cloud.points_f32()).query(measured, distance_upper_bound=0.002)
    near = np.isfinite(distances) & (measured[:, 2] > support_z + 0.014)
    if not np.any(near) or (shell := fit_round_shell(cloud, support_z)) is None:
        return
    center, radii, _, _ = shell
    residual = (np.linalg.norm((measured[near] - center) / radii, axis=1) - 1) * radii.min()
    accepted = residual <= 0.006
    mask[rows[near][accepted], cols[near][accepted]] = True


def _measured_world_rays(
    depth: Image, info: CameraInfo, transform: np.ndarray,
    rows: np.ndarray, cols: np.ndarray,
) -> np.ndarray:
    z = depth.data[rows, cols].astype(float)
    if depth.data.dtype == np.uint16:
        z *= 0.001
    optical = np.column_stack((
        (cols - info.K[2]) * z / info.K[0], (rows - info.K[5]) * z / info.K[4], z,
    ))
    return optical @ transform[:3, :3].T + transform[:3, 3]


def _extend_shell_depth_boundary(
    mask: np.ndarray, claimable: np.ndarray, depth: Image, info: CameraInfo,
    transform: np.ndarray, center: np.ndarray, radii: np.ndarray, support_z: float,
    *, color_bgr: np.ndarray | None = None,
) -> None:
    """Continue a freshly matched object silhouette along nearby measured depth rays."""
    rows, cols = np.nonzero(mask)
    if not len(rows):
        return
    steps = 18
    height, width = mask.shape
    roi = (
        slice(max(0, rows.min() - steps), min(height, rows.max() + steps + 1)),
        slice(max(0, cols.min() - steps), min(width, cols.max() + steps + 1)),
    )
    samples = depth.data[roi].astype(float)
    limit, step = (2000, 3) if depth.data.dtype == np.uint16 else (2, 0.003)
    owned = mask[roi].astype(bool)
    valid = (samples > 0) & (samples < limit)
    candidate_rows, candidate_cols = np.nonzero(claimable[roi] & valid & ~owned)
    world = _measured_world_rays(
        depth, info, transform, candidate_rows + roi[0].start, candidate_cols + roi[1].start,
    )
    inset = (1 - np.linalg.norm((world - center) / radii, axis=1)) * radii.min()
    inside = (world[:, 2] > support_z + 0.014) & (inset > 0.002) & (inset < 0.009)
    # The fitted shell can miss an irregular object rim. Only extend the less
    # certain part of the shell band through similar neighboring RGB samples.
    rim = np.zeros_like(owned)
    if color_bgr is not None:
        close_to_shell = (world[:, 2] > support_z + 0.014) & (inset >= -0.002) & (inset <= 0.012)
        rim[candidate_rows[close_to_shell], candidate_cols[close_to_shell]] = True
    allowed = np.zeros_like(owned)
    allowed[candidate_rows[inside], candidate_cols[inside]] = True
    seed_rows, seed_cols = np.nonzero(owned & valid)
    seed_world = _measured_world_rays(
        depth, info, transform, seed_rows + roi[0].start, seed_cols + roi[1].start,
    )
    connected = np.zeros_like(owned)
    above_support = seed_world[:, 2] > support_z + 0.008
    connected[seed_rows[above_support], seed_cols[above_support]] = True
    vertical = (np.abs(samples[1:] - samples[:-1]) <= step) & valid[1:] & valid[:-1]
    horizontal = (
        (np.abs(samples[:, 1:] - samples[:, :-1]) <= step) & valid[:, 1:] & valid[:, :-1]
    )
    rim_vertical = np.zeros_like(vertical)
    rim_horizontal = np.zeros_like(horizontal)
    if color_bgr is not None:
        import cv2

        lab = cv2.cvtColor(color_bgr[roi], cv2.COLOR_BGR2LAB).astype(np.float32)
        rim_vertical = vertical & (np.linalg.norm(lab[1:] - lab[:-1], axis=2) <= 10)
        rim_horizontal = horizontal & (np.linalg.norm(lab[:, 1:] - lab[:, :-1], axis=2) <= 10)
    for _ in range(steps):
        near = np.zeros_like(connected)
        near[1:] |= connected[:-1] & vertical
        near[:-1] |= connected[1:] & vertical
        near[:, 1:] |= connected[:, :-1] & horizontal
        near[:, :-1] |= connected[:, 1:] & horizontal
        rim_near = np.zeros_like(connected)
        rim_near[1:] |= connected[:-1] & rim_vertical
        rim_near[:-1] |= connected[1:] & rim_vertical
        rim_near[:, 1:] |= connected[:, :-1] & rim_horizontal
        rim_near[:, :-1] |= connected[:, 1:] & rim_horizontal
        added = ((near & allowed) | (rim_near & rim)) & ~connected
        if not np.any(added):
            break
        connected |= added
    mask[roi] = owned | connected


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


def _record_pickup_scene_evidence(
    directory: Path, object_id: str, revision: int, snapshot: tuple[Any, Any, Any],
    cloud: PointCloud2, scene: PointCloud2, mask: np.ndarray | None,
) -> None:
    """Record the exact point clouds consumed by pickup and contact checks."""
    depth, transform, info = snapshot
    directory.mkdir(parents=True, exist_ok=True)
    np.savez(
        directory / f"pickup-{round(depth.ts * 1e9)}-{uuid4().hex}.npz",
        object_id=object_id, observation_revision=revision, timestamp=depth.ts,
        frame_id=cloud.frame_id, points=cloud.points_f32(), scene=scene.points_f32(),
        mask=np.asarray(mask, dtype=bool) if mask is not None else np.empty((0, 0), dtype=bool),
        depth=depth.data, K=np.asarray(info.K).reshape(3, 3),
        world_from_optical=transform.to_matrix(),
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


def _placement_envelope_error(
    config: DenseObjectSceneRegistrationConfig, snapshot: tuple[Any, Any, Any] | None,
    pose: Matrix, size: tuple[float, float, float], clearance_m: float,
) -> str | None:
    from dimos.ar.replication.spatial_objects import workbench_intrinsics

    if snapshot is None or config.bench_center_m is None or config.bench_size_m is None:
        return "Placement requires fresh calibrated workbench coverage"
    _, base_from_optical, info = snapshot
    intrinsics = workbench_intrinsics(info)
    if intrinsics is None:
        return "Placement requires calibrated camera intrinsics"
    transform = np.asarray(pose)
    center = transform[:3, 3].copy()
    half = np.abs(transform[:3, :3]) @ (np.asarray(size) / 2)
    top = center[2] + half[2]
    floor = config.support_plane_z_m
    top = max(top, floor + 2 * half[2])
    center[2], half[2] = (floor + top) / 2, (top - floor) / 2
    half[:2] += clearance_m
    corners = center + np.asarray(list(product((-1, 1), repeat=3))) * half
    bench_from_world = Rotation.from_quat(config.bench_quaternion_xyzw).inv()
    bench_xy = bench_from_world.apply(corners - config.bench_center_m)[:, :2]
    if np.any(np.abs(bench_xy) > np.asarray(config.bench_size_m[:2]) / 2):
        return "Placement footprint is too close to the workbench edge"
    camera = base_from_optical.to_matrix()
    optical = (corners - camera[:3, 3]) @ camera[:3, :3]
    if np.any(optical[:, 2] <= 0):
        return "Placement would leave the calibrated camera view"
    pixels = optical[:, :2] / optical[:, 2:]
    pixels = pixels * [intrinsics["fx"], intrinsics["fy"]] + [intrinsics["cx"], intrinsics["cy"]]
    limit = np.asarray([intrinsics["width"], intrinsics["height"]]) - WORKBENCH_FRAME_MARGIN_PX
    if np.any(pixels < WORKBENCH_FRAME_MARGIN_PX) or np.any(pixels >= limit):
        return "Placement would clip the object in the camera frame"
    return None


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
        self._frames_lock = threading.RLock()
        self._frames_changed = threading.Condition(self._frames_lock)
        self._scan_lock = threading.Lock()
        self._scene_commit_lock = threading.RLock()
        self._latest_release_ts = 0.0
        self._cleared_at = -float("inf")
        self._clear_revision: int | None = None
        self._depth = self._camera_info = None
        self._recent_color: deque[Image] = deque(maxlen=4)
        self._recent_depth: deque[Image] = deque(maxlen=4)
        self._detectors: dict[bool, Any] = {}
        self._detector_warmup_ready = threading.Event()
        self._detector_warmup_cancelled = threading.Event()
        self._latest_scene_snapshot = None
        self._preview_pickup_scene: tuple[Observation, PointCloud2] | None = None
        self._last_focused_scan: tuple[str, float] | None = None

    @rpc
    def start(self) -> None:
        super().start()
        # Subscribe before the first RGB-D snapshot so the optical and mount edges are buffered.
        _ = self.tfbuffer
        self.register_disposable(
            Disposable(self.color_image.subscribe(self._receive_color))
        )
        self.register_disposable(
            Disposable(self.depth_image.subscribe(lambda value: self._receive("_depth", value)))
        )
        self.register_disposable(
            Disposable(self.camera_info.subscribe(lambda value: self._receive("_camera_info", value)))
        )
        threading.Thread(
            target=self._prewarm_detectors, name="openyam-detector-warmup", daemon=True,
        ).start()

    @rpc
    def stop(self) -> None:
        self._detector_warmup_cancelled.set()
        self._detector_warmup_ready.set()
        super().stop()

    def _receive_color(self, value: Image) -> None:
        self._receive("_color", value)
        if not self._detector_warmup_ready.is_set() and np.isfinite(value.ts):
            self._detector_warmup_ready.set()

    def _prewarm_detectors(self) -> None:
        """Overlap detector loading and first inference with startup."""
        self._detector_warmup_ready.wait()
        for prompt_free in (True, False):
            if self._detector_warmup_cancelled.is_set() or not self._scan_lock.acquire(blocking=False):
                return
            try:
                if prompt_free in self._detectors or self._detector_warmup_cancelled.is_set():
                    continue
                with self._frames_lock:
                    color = self._recent_color[-1]
                started = time.monotonic()
                try:
                    detector = self._scan_detector(prompt_free=prompt_free)
                    if not prompt_free:
                        detector.set_prompts(text=["object"])
                    detector.warmup(color)
                except Exception as error:
                    self._detectors.pop(prompt_free, None)
                    logger.warning(
                        "OpenYAM detector warmup failed", prompt_free=prompt_free, reason=str(error),
                    )
                else:
                    logger.info(
                        "OpenYAM detector warmed", prompt_free=prompt_free,
                        elapsed_s=time.monotonic() - started,
                    )
            finally:
                self._scan_lock.release()

    def _receive(self, name: str, value: Any) -> None:
        with self._frames_changed:
            if name == "_camera_info":
                self._camera_info = value
            elif np.isfinite(value.ts):
                if name == "_color":
                    self._recent_color.append(value)
                else:
                    self._recent_depth.append(value)
                    if self._depth is None or value.ts >= self._depth.ts:
                        self._depth = value
            else:
                return
            self._frames_changed.notify_all()

    def _scan_frames(self, after_ts: float | None = None) -> tuple[Image, Image, CameraInfo]:
        with self._frames_lock:
            colors, depths = tuple(self._recent_color), tuple(self._recent_depth)
            info = self._camera_info
        if not colors or not depths or info is None:
            raise RuntimeError("No RGB-D snapshot available")
        if after_ts is not None:
            now = time.time()
            earliest = max(after_ts, now - self.config.max_frame_age_s)
            colors = tuple(frame for frame in colors if earliest < frame.ts <= now + 0.1)
            depths = tuple(frame for frame in depths if earliest < frame.ts <= now + 0.1)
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

    def _wait_for_pickup_frames(
        self, after_ts: float, timeout_s: float,
    ) -> tuple[Image, Image, CameraInfo]:
        deadline = time.monotonic() + timeout_s
        with self._frames_changed:
            while True:
                try:
                    return self._scan_frames(after_ts)
                except RuntimeError:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise
                    self._frames_changed.wait(remaining)

    @rpc
    def scan(self, names: list[str], window_s: float = 0.0) -> list[dict[str, Any]]:
        """Scan the latest synchronized pair; window_s never enables history fusion."""
        if not names or len(set(names)) != len(names):
            raise ValueError("Provide distinct object labels")
        return self._scan(names)

    @rpc
    def scan_workbench(
        self, issued_at: float | None = None, label: str | None = None,
    ) -> list[dict[str, Any]]:
        """Scan for a requested label or detect across the model vocabulary."""
        return self._scan([label] if label is not None else None, issued_at, workbench=True)

    @rpc
    def verify_resting_placement(
        self, object_id: str, label: str, target: Matrix,
        size: tuple[float, float, float], released_after: float,
    ) -> dict[str, Any] | None:
        """Return the unique verified post-release observation identity, if present."""
        updates = self.scan_workbench(label=label)
        expected = np.asarray(target)
        center = expected[:3, 3]
        expected_size = np.asarray(size)
        with self._scene_commit_lock:
            observations = {item.object_id: item for item in self.registry.snapshot()}
            candidates = []
            for update in updates:
                observation = observations.get(update["object_id"])
                if (
                    observation is None or observation.revision != update["revision"]
                    or observation.state != "observed" or observation.timestamp <= released_after
                ):
                    continue
                measured_size = np.asarray(observation.geometry.size.to_numpy())
                if np.any(measured_size < expected_size * .5) or np.any(measured_size > expected_size * 1.5):
                    continue
                position = np.asarray(observation.center)
                if abs(position[2] - center[2]) <= .025 and np.linalg.norm(position[:2] - center[:2]) <= .025:
                    candidates.append((observation.object_id, observation.revision))
        if len(candidates) != 1 or candidates[0][0] != object_id:
            return None
        return {"object_id": object_id, "observation_revision": candidates[0][1]}

    def _scan(
        self, names: list[str] | None, issued_at: float | None = None, *, workbench: bool = False,
    ) -> list[dict[str, Any]]:
        issued_at = time.monotonic() if issued_at is None else issued_at
        with self._scan_lock:
            prompt_free = names is None
            detector = self._scan_detector(prompt_free)
            focused_label = names[0] if workbench and names else None
            previous = self._last_focused_scan if focused_label is not None else None
            if previous is not None and previous[0] == focused_label:
                color, depth, info = self._wait_for_pickup_frames(
                    previous[1], FOCUSED_SCAN_FRESH_PAIR_TIMEOUT_S,
                )
            else:
                color, depth, info = self._scan_frames()
            now = time.time()
            ages = [now - color.ts, now - depth.ts]
            if any(not np.isfinite(a) or a < -0.1 or a > self.config.max_frame_age_s for a in ages):
                raise RuntimeError("RGB-D frames are stale or invalid")
            transform = self.tfbuffer.get(info.frame_id, self.config.target_frame, color.ts)
            if transform is None:
                raise RuntimeError("No optical/world transform for snapshot")
            if focused_label is not None:
                self._last_focused_scan = (focused_label, max(color.ts, depth.ts))
                logger.info(
                    "OpenYAM focused scan acquired", label=focused_label,
                    color_ts=color.ts, depth_ts=depth.ts,
                )
            verify_weak_detection = workbench and names is not None and len(names) == 1
            if verify_weak_detection and names is not None:
                detections = self._detect_focused_label(detector, color, names[0])
            else:
                if names is not None:
                    detector.set_prompts(text=names)
                detections = detector.predict_image(color)
            candidates = self._lift_scan_candidates(
                detections, color, depth, info, transform, prompt_free=prompt_free or workbench,
                verify_weak_detection=verify_weak_detection,
            )
            with self._scene_commit_lock:
                if issued_at <= self._cleared_at:
                    raise ValueError("Scan was cleared")
                if min(color.ts, depth.ts) <= self._latest_release_ts:
                    raise ValueError("Camera snapshot predates the latest object release")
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
    def forget(self, object_id: str) -> int:
        with self._scene_commit_lock:
            self.registry.set_state(object_id, "held")
            return self.registry.revision

    @rpc
    def scene_cloud(self) -> PointCloud2 | None:
        """The latest full depth cloud, including support and unqueried geometry."""
        snapshot = self._latest_scene_snapshot
        return None if snapshot is None else self._project_scene_cloud(snapshot)

    def _scan_detector(self, prompt_free: bool) -> Any:
        from dimos.perception.detection.detectors.yoloe import Yoloe2DDetector, YoloePromptMode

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
        return detector

    def _lift_scan_candidates(
        self, detections: Any, color: Image, depth: Image, info: CameraInfo,
        transform: Any, *, prompt_free: bool, only: Any = None, verify_weak_detection: bool = False,
    ) -> list[tuple[str, tuple[float, ...], float, Object]]:
        import cv2

        eroded = []
        if prompt_free:
            detections = type(detections)(
                image=color, detections=[
                    detection for detection in detections
                    if detection.name.casefold().replace("-", " ") != "close up"
                ],
            )
        raw_masks = {}
        pixel_owners = None
        for detection in detections:
            mask = getattr(detection, "mask", None)
            if mask is None:
                raise RuntimeError("YOLOE masks are required for grasp geometry")
            present = mask > 0
            if pixel_owners is None:
                pixel_owners = np.zeros(present.shape, dtype=np.uint16)
            pixel_owners += present
            if detection.bbox is not None:
                key = detection.name, detection.track_id, tuple(detection.bbox)
                raw_masks[key] = present
            if only is not None and detection is not only:
                continue
            n = self.config.object_mask_erode_pixels
            mask = (
                cv2.erode(mask.astype(np.uint8), np.ones((2 * n + 1, 2 * n + 1), np.uint8))
                if n
                else mask
            )
            eroded.append(replace(detection, mask=mask))
        evidence_dir = os.environ.get("OPENYAM_SCAN_EVIDENCE_DIR")
        if evidence_dir and only is None:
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
            cloud = _remove_detached_depth_fragments(cloud, self.config.object_voxel_downsample_m)
            if prompt_free and np.quantile(cloud.points_f32()[:, 2], 0.9) < (
                self.config.support_plane_z_m + WORKBENCH_MIN_OBJECT_HEIGHT_M
            ):
                continue
            mask = (
                raw_masks.get((det.name, det.track_id, tuple(det.bbox)))
                if det.bbox is not None else None
            )
            # Pixel ownership applies to every detected shape. Shell fitting
            # only refines the boundary; it must not decide whether a fresh
            # observation can exclude its own rays from the scene.
            owned_mask = (
                mask & (pixel_owners == 1)
                if mask is not None and pixel_owners is not None else None
            )
            round_shell = None
            if mask is not None:
                round_shell = fit_round_shell(cloud, self.config.support_plane_z_m)
            if mask is not None and round_shell is not None and pixel_owners is not None:
                # Check only a narrow continuation of the detected edge.
                # Points in another mask are never owned by that object.
                boundary = cv2.dilate(
                    owned_mask.astype(np.uint8),
                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)),
                ).astype(bool)
                boundary &= (pixel_owners == 0) | owned_mask
                cloud, owned_mask = _restore_shell_mask_boundary(
                    cloud, owned_mask, depth, info, -transform,
                    self.config.support_plane_z_m, self.config.object_voxel_downsample_m, round_shell,
                    boundary_mask=boundary,
                    unclaimed=(pixel_owners == 0),
                    color_bgr=color.to_opencv(),
                )
                _claim_measured_shell_edge(
                    owned_mask, pixel_owners == 0, cloud, depth, info, -transform,
                    self.config.support_plane_z_m,
                )
            points = cloud.points_f32()
            lower, upper = _observed_bounds(points)
            center = (lower + upper) / 2
            sensitivity = _bounds_center_sensitivity(points)
            if sensitivity > .005:
                logger.info(
                    "OpenYAM observation center depends on outer points",
                    label=det.name, center_m=center.tolist(), sensitivity_m=sensitivity,
                )
            # The fixed OpenYAM base is at the world origin. Reject the detection
            # as a pickup target while retaining the same depth for collision checks.
            if upper[2] >= 0 and (np.abs(center[:2]) <= ROBOT_BASE_HALF_WIDTH_M).all():
                continue
            obj = ObservedObject(
                center=Vector3(*center),
                size=Vector3(*np.maximum(upper - lower, self.config.object_voxel_downsample_m)),
                display_bottom_extension_m=_display_bottom_extension(
                    lower, upper, self.config.support_plane_z_m, round_shell,
                ),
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
                mask=owned_mask.astype(np.uint8) if owned_mask is not None else None,
            )
            candidates.append((det.name, tuple(float(v) for v in center), color.ts, obj))
        return candidates

    @staticmethod
    def _project_scene_cloud(snapshot: Any) -> PointCloud2:
        depth, world_from_optical, info = snapshot
        z = np.asarray(depth.data, dtype=np.float32)
        if depth.data.dtype == np.uint16:
            z = z * 0.001
        rows, cols = np.nonzero(np.isfinite(z) & (z > 0) & (z < 2.0))
        depth_m = z[rows, cols]
        optical = np.empty((len(depth_m), 4), dtype=np.float64)
        # Match PointCloud2's original optical float32 conversion before
        # transforming without constructing a second Open3D cloud.
        optical[:, 0] = ((cols - info.K[2]) * depth_m / info.K[0]).astype(np.float32)
        optical[:, 1] = ((rows - info.K[5]) * depth_m / info.K[4]).astype(np.float32)
        optical[:, 2] = depth_m
        optical[:, 3] = 1
        points = (world_from_optical.to_matrix()[:3] @ optical.T).T
        return PointCloud2.from_numpy(
            points, frame_id=world_from_optical.frame_id, timestamp=depth.ts,
        )

    @rpc
    def get_objects(self) -> list[dict[str, Any]]:
        return [self._describe(o) for o in self.registry.snapshot()]

    def _describe(self, observation: Observation) -> dict[str, Any]:
        geometry = observation.geometry
        descriptor = {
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
        if isinstance(geometry, ObservedObject) and geometry.display_bottom_extension_m > 0:
            descriptor["display_bottom_extension_m"] = geometry.display_bottom_extension_m
        return descriptor

    @rpc
    def get_spatial_scene(self) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
        """Publish only camera observations. The task stream owns attached objects."""
        observed = [o for o in self.registry.snapshot() if o.state == "observed"]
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
        return [self._describe(o) for o in observed], clouds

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
            self._preview_pickup_scene = None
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
    def get_workbench_camera_frame(self, after_ts: float = 0.0) -> dict[str, Any] | None:
        """Return the newest fresh color frame as a timestamped JPEG."""
        with self._frames_lock:
            frame = max(self._recent_color, key=lambda image: image.ts, default=None)
        if (
            frame is None or frame.ts <= after_ts
            or not -0.1 <= time.time() - frame.ts <= self.config.max_frame_age_s
        ):
            return None
        return {"ts_capture": frame.ts, "jpeg": frame.to_jpeg_bytes()}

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
            observation = self.registry.resolve(exclude_object_id)
            cloud = self._exclude_observed_geometry(cloud, observation.geometry.pointcloud, observation)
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
            cached = self._preview_pickup_scene
            if cached is not None and cached[0] is observation:
                return observed, cached[1]
        mask = getattr(observation.geometry, "mask", None)
        if mask is None:
            scene = self._project_scene_cloud(snapshot)
            scene = self._exclude_observed_geometry(scene, observed, observation)
        else:
            scene = self._project_owned_pickup_scene(snapshot, mask)
        scene = scene.voxel_downsample(0.003)
        with self._scene_commit_lock:
            if not self.confirm_pickup_source(object_id, observation_revision):
                raise ValueError("Object observation changed; scan again")
            self._preview_pickup_scene = observation, scene
        return observed, scene

    @rpc
    def observe_carried_object(
        self, object_id: str, expected_pose: Matrix,
        size: tuple[float, float, float], *, after_ts: float,
    ) -> tuple[float, float, float] | None:
        """Corroborate an attachment against a unique synchronized RGB-D surface."""
        from openyam_coordinator_agentic.grasp_quality import carried_surface_translation

        with self._scene_commit_lock:
            try:
                observation = self.registry.resolve(object_id)
            except LookupError:
                return None
            if observation.object_id != object_id or observation.state != "held":
                return None
            geometry = observation.geometry
        try:
            color, depth, info = self._scan_frames(after_ts)
        except RuntimeError:
            return None
        transform_at_capture = self.tfbuffer.get(info.frame_id, self.config.target_frame, depth.ts)
        if transform_at_capture is None or not self._scan_lock.acquire(blocking=False):
            return None
        world_from_optical = -transform_at_capture
        try:
            detections = self._scan_detector(prompt_free=True).predict_image(color)
        except (OSError, RuntimeError, TypeError, ValueError):
            return None
        finally:
            self._scan_lock.release()

        expected = np.asarray(expected_pose, dtype=float)
        expected_center = expected[:3, 3]
        transform = np.asarray(world_from_optical.to_matrix())
        source_rotation = geometry.pose.orientation.to_rotation_matrix()
        attached_rotation = expected[:3, :3] @ source_rotation.T
        reference = (geometry.pointcloud.points_f32() - observation.center) @ attached_rotation.T
        search_radius = np.linalg.norm(size) / 2 + 0.045
        candidates = []
        for detection in detections:
            mask = getattr(detection, "mask", None)
            if mask is None or mask.shape != depth.data.shape:
                continue
            if mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any():
                continue
            rows, cols = np.nonzero((mask > 0) & np.isfinite(depth.data) & (depth.data > 0))
            points = _measured_world_rays(depth, info, transform, rows, cols) - expected_center
            inside = np.linalg.norm(points, axis=1) < search_radius
            translation = carried_surface_translation(reference, points[inside])
            if translation is not None:
                candidates.append(tuple(float(v) for v in expected_center + translation))
        if len(candidates) != 1 or not (
            -0.1 <= time.time() - min(color.ts, depth.ts) <= self.config.max_frame_age_s
        ):
            return None
        with self._scene_commit_lock:
            try:
                current = self.registry.resolve(object_id)
            except LookupError:
                return None
            return candidates[0] if current is observation else None

    def _synchronized_color(self, snapshot: tuple[Image, Any, CameraInfo]) -> Image | None:
        depth, _, _ = snapshot
        with self._frames_lock:
            colors = tuple(self._recent_color)
        return min(
            (
                frame for frame in colors
                if frame.frame_id == depth.frame_id
                and frame.shape[:2] == depth.data.shape
                and abs(frame.ts - depth.ts) <= self.config.max_rgb_depth_skew_s
            ),
            key=lambda frame: abs(frame.ts - depth.ts), default=None,
        )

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
        annotation = self._refresh_live_object(verified, snapshot, observation.label)
        if not -0.1 <= time.time() - snapshot[0].ts <= self.config.max_frame_age_s:
            # Cold inference can outlive the original acquisition budget.
            snapshot = self._live_depth_snapshot()
            if snapshot is None:
                raise ValueError("Live depth unavailable")
            verified = self._verify_pickup_depth(observed, snapshot)
            annotation = None
        if not self.confirm_pickup_source(object_id, observation.revision):
            raise ValueError("Object detection changed. Detect again.")
        if annotation is not None:
            cloud, mask = annotation
            logger.info(
                "OpenYAM live object annotation verified",
                object_id=object_id, depth_ts=snapshot[0].ts,
                verified_points=len(verified.points_f32()), fresh_points=len(cloud.points_f32()),
            )
            scene = self._project_owned_pickup_scene(snapshot, mask).voxel_downsample(0.003)
        else:
            cloud, mask = verified, None
            scene = self._project_scene_cloud(snapshot)
            scene = self._exclude_observed_geometry(scene, verified, observation).voxel_downsample(0.003)
        evidence_dir = os.environ.get("OPENYAM_SCAN_EVIDENCE_DIR")
        if evidence_dir:
            try:
                _record_pickup_scene_evidence(
                    Path(evidence_dir), object_id, observation.revision, snapshot, cloud, scene, mask,
                )
            except (OSError, ValueError, TypeError):
                logger.warning("Could not record pickup scene evidence", exc_info=True)
        return cloud, scene

    def _project_owned_pickup_scene(
        self, snapshot: tuple[Image, Any, CameraInfo], mask: np.ndarray,
    ) -> PointCloud2:
        # The fresh mask and depth share this acquisition. Exclude the owned
        # rays before voxelization so a centroid never claims a neighboring ray.
        depth, world_from_optical, info = snapshot
        rows, cols = np.nonzero(mask & (depth.data > 0))
        world = _measured_world_rays(
            depth, info, np.asarray(world_from_optical.to_matrix()), rows, cols,
        )
        above_support = world[:, 2] > self.config.support_plane_z_m + 0.008
        scene_depth = depth.data.copy()
        scene_depth[rows[above_support], cols[above_support]] = 0
        return self._project_scene_cloud((replace(depth, data=scene_depth), world_from_optical, info))

    @rpc
    def placement_area_error(
        self, pose: Matrix, size: tuple[float, float, float], label: str, clearance_m: float,
        *, require_empty: bool = False, after_ts: float = 0.0,
    ) -> str | None:
        """Check the padded occupied volume against support and the live optical frame."""
        if require_empty:
            support = self.placement_support(pose, size, clearance_m, after_ts=after_ts, timeout_s=.5)
            return None if support.state is PlacementSupportState.CLEAR else support.reason
        snapshot = self._live_depth_snapshot(after_ts)
        return _placement_envelope_error(self.config, snapshot, pose, size, clearance_m)

    @rpc
    def placement_support(
        self, pose: Matrix, size: tuple[float, float, float], clearance_m: float, *,
        after_ts: float = 0.0, timeout_s: float = 0.0,
    ) -> PlacementSupport:
        """Check support, resolving shallow returns only with fresh floor depth."""
        deadline = time.monotonic() + timeout_s
        snapshot = self._placement_depth_after(after_ts, deadline)
        if snapshot is None:
            return PlacementSupport(
                PlacementSupportState.UNAVAILABLE, "Placement requires fresh calibrated workbench coverage",
            )
        result = self._classify_placement_support(snapshot, pose, size, clearance_m)
        if not result.shallow_occupancy or result.floor_offset_m is None:
            return result
        pending = set(result.occupied_indices)
        observed_at = result.depth_ts
        while time.monotonic() < deadline:
            snapshot = self._placement_depth_after(observed_at, deadline)
            if snapshot is None:
                break
            candidate = self._classify_placement_support(snapshot, pose, size, clearance_m)
            if not candidate.matches(result):
                break
            pending.difference_update(candidate.floor_indices)
            if candidate.state is PlacementSupportState.OCCUPIED:
                pending.update(candidate.occupied_indices)
                if not candidate.shallow_occupancy:
                    return replace(candidate, occupied_indices=tuple(sorted(pending)))
            elif not pending:
                return candidate
            observed_at = candidate.depth_ts
        return replace(result, occupied_indices=tuple(sorted(pending)))

    def _placement_depth_after(
        self, after_ts: float, deadline: float,
    ) -> tuple[Any, Any, Any] | None:
        with self._frames_changed:
            snapshot = self._live_depth_snapshot(after_ts)
            while snapshot is None and (remaining := deadline - time.monotonic()) > 0:
                self._frames_changed.wait(remaining)
                snapshot = self._live_depth_snapshot(after_ts)
        return snapshot

    def _classify_placement_support(
        self, snapshot: tuple[Any, Any, Any], pose: Matrix, size: tuple[float, float, float],
        clearance_m: float,
    ) -> PlacementSupport:
        depth, world_from_optical, info = snapshot
        if reason := _placement_envelope_error(self.config, snapshot, pose, size, clearance_m):
            return PlacementSupport(PlacementSupportState.OUTSIDE, reason, depth.ts)

        with self._scene_commit_lock:
            if depth.ts <= self._latest_release_ts:
                return PlacementSupport(
                    PlacementSupportState.UNAVAILABLE, "Placement evidence predates the latest release",
                )
            latest = self._latest_scene_snapshot
            scene_key = (
                max(0.0, self._cleared_at), self._latest_release_ts,
                latest[0].ts if latest is not None else 0.0,
                float(info.width), float(info.height),
                *map(float, world_from_optical.to_matrix().ravel()),
                *map(float, np.asarray(info.K).ravel()),
            )
        footprint = PlacementFootprint(rigid_matrix(pose), size, clearance_m)
        points = self._support_patch_points(snapshot, pose, size, clearance_m)
        if points is None:
            return PlacementSupport(
                PlacementSupportState.OUTSIDE, "Placement support would leave the calibrated camera view",
                depth.ts, scene_key, footprint,
            )
        heights = points[:, 2] - self.config.support_plane_z_m
        floor = np.abs(heights) <= PICKUP_DEPTH_TOLERANCE_M
        minimum_floor_rays = PICKUP_MIN_MATCH_FRACTION * len(points)
        floor_offset = None
        if np.count_nonzero(floor) >= minimum_floor_rays:
            # Use the local measured plane only when the calibrated plane
            # already has broad corroboration. Keep the same obstacle band.
            floor_offset = float(np.median(heights[floor]))
        if floor_offset is not None:
            heights = heights - floor_offset
        foreground = heights > PICKUP_DEPTH_TOLERANCE_M
        floor_indices = tuple(map(int, np.flatnonzero(np.abs(heights) <= PICKUP_DEPTH_TOLERANCE_M)))
        floor_rays = len(floor_indices)
        transform = np.asarray(pose)
        half = np.abs(transform[:3, :3]) @ (np.asarray(size) / 2)
        inside_xy = np.all(
            np.abs(points[:, :2] - transform[:2, 3]) <= half[:2] + clearance_m, axis=1,
        )
        placement_top = max(
            transform[2, 3] + half[2], self.config.support_plane_z_m + 2 * half[2],
        )
        occupied = foreground & inside_xy & (points[:, 2] <= placement_top + clearance_m)
        if np.any(occupied):
            return PlacementSupport(
                PlacementSupportState.OCCUPIED, "Obstacle measured inside the destination volume",
                depth.ts, scene_key, footprint,
                floor_offset_m=floor_offset, floor_indices=floor_indices,
                occupied_indices=tuple(map(int, np.flatnonzero(occupied))),
                shallow_occupancy=bool(np.all(heights[occupied] <= 2 * PICKUP_DEPTH_TOLERANCE_M)),
            )
        if floor_rays >= minimum_floor_rays:
            return PlacementSupport(
                PlacementSupportState.CLEAR, "", depth.ts, scene_key, footprint,
                floor_rays=floor_rays, floor_offset_m=floor_offset, floor_indices=floor_indices,
            )
        if np.any(foreground):
            return PlacementSupport(
                PlacementSupportState.OCCLUDED,
                "Foreground obscures the destination support",
                depth.ts, scene_key, footprint, floor_rays,
                floor_offset_m=floor_offset, floor_indices=floor_indices,
            )
        return PlacementSupport(
            PlacementSupportState.UNKNOWN, "Destination support lacks clear depth evidence",
            depth.ts, scene_key, footprint,
            floor_offset_m=floor_offset, floor_indices=floor_indices,
        )

    @rpc
    def displacement_destinations(
        self, source: Matrix, size: tuple[float, float, float],
        displacement: HorizontalDisplacement, clearance_m: float, *, review: bool = False,
    ) -> tuple[list[PlacementDestination], str | None]:
        """Check candidate footprints against one live camera and workbench snapshot."""
        snapshot = self._live_depth_snapshot()
        bench = self.config.bench_size_m
        if snapshot is None or bench is None:
            return [], "Placement requires fresh calibrated workbench coverage"

        candidates = []
        failures = set()
        for error, pose in displacement.candidates(
            source, float(np.linalg.norm(bench)), review=review,
        ):
            if displacement.region is not None and not displacement.region.contains(pose):
                failures.add("Destination is outside the requested placement region")
            else:
                support = self._classify_placement_support(snapshot, pose, size, clearance_m)
                if support.state is not PlacementSupportState.CLEAR:
                    failures.add(support.reason)
                    continue
                extra_clearance = 0.0
                for padding in (.01, .02, .04):
                    wider = self._classify_placement_support(
                        snapshot, pose, size, clearance_m + padding,
                    )
                    if wider.state is not PlacementSupportState.CLEAR:
                        break
                    extra_clearance = padding
                candidates.append(PlacementDestination(pose, error, clearance_m + extra_clearance))
        if candidates:
            return sorted(candidates, key=lambda candidate: candidate.geometry_rank), None
        return [], "; ".join(sorted(failures)) or "Displacement exceeds the workbench extent"

    @rpc
    def recovery_scene_evidence(self) -> tuple[int, ...]:
        """Coarse depth evidence for retrying a physically blocked set-down."""
        snapshot = self._live_depth_snapshot()
        if snapshot is None:
            return ()
        depth = np.asarray(snapshot[0].data)
        rows = np.array_split(depth, 12, axis=0)
        signature = []
        for strip in rows:
            for patch in np.array_split(strip, 16, axis=1):
                valid = patch[patch > 0]
                signature.append(
                    int(round(float(np.median(valid)) / 30)) if len(valid) >= patch.size / 2 else -1
                )
        return tuple(signature)

    @rpc
    def clear_support_locations(
        self, targets: list[Any], size: tuple[float, float, float], margin: float,
    ) -> list[int]:
        """Check candidate workbench footprints against one fresh depth snapshot."""
        snapshot = self._live_depth_snapshot()
        if snapshot is None:
            return []
        return [
            index for index, target in enumerate(targets)
            if self._support_patch_clear(snapshot, target, size, margin)
        ]

    def _support_patch_clear(
        self, snapshot: tuple[Any, Any, Any], source: Any, size: tuple[float, float, float],
        lateral_margin_m: float,
    ) -> bool:
        residuals = self._support_patch_residuals(snapshot, source, size, lateral_margin_m)
        if residuals is None:
            return False
        band = PICKUP_DEPTH_TOLERANCE_M
        return bool(
            np.count_nonzero(np.abs(residuals) <= band) >= PICKUP_MIN_MATCH_FRACTION * len(residuals)
            and not np.any(residuals > band)
        )

    def _support_patch_residuals(
        self, snapshot: tuple[Any, Any, Any], source: Any, size: tuple[float, float, float],
        lateral_margin_m: float,
    ) -> np.ndarray | None:
        points = self._support_patch_points(snapshot, source, size, lateral_margin_m)
        return None if points is None else points[:, 2] - self.config.support_plane_z_m

    def _support_patch_points(
        self, snapshot: tuple[Any, Any, Any], source: Any, size: tuple[float, float, float],
        lateral_margin_m: float,
    ) -> np.ndarray | None:
        depth, world_from_optical, info = snapshot
        pose = np.asarray(source)
        half = np.abs(pose[:2, :3]) @ (np.asarray(size) / 2) + lateral_margin_m
        offsets = np.linspace(-1, 1, 7)
        x, y = np.meshgrid(offsets * half[0], offsets * half[1])
        points = np.column_stack((
            x.ravel() + pose[0, 3], y.ravel() + pose[1, 3],
            np.full(x.size, self.config.support_plane_z_m),
        ))
        transform = world_from_optical.to_matrix()
        optical = (points - transform[:3, 3]) @ transform[:3, :3]
        if np.any(optical[:, 2] <= 0):
            return None
        rows = np.rint(info.K[4] * optical[:, 1] / optical[:, 2] + info.K[5]).astype(int)
        cols = np.rint(info.K[0] * optical[:, 0] / optical[:, 2] + info.K[2]).astype(int)
        if np.any((rows < 0) | (rows >= info.height) | (cols < 0) | (cols >= info.width)):
            return None
        readings = depth.data[rows, cols]
        valid = np.isfinite(readings) & (readings > 0)
        measured = np.full((len(points), 3), np.nan)
        measured[valid] = _measured_world_rays(depth, info, transform, rows[valid], cols[valid])
        return measured

    @rpc
    def corroborate_released_footprints(
        self, proxies: list[tuple[str, Matrix, tuple[float, float, float], float]],
    ) -> list[ReleasedFootprintEvidence]:
        """Find release proxies superseded by a newer registered bench snapshot."""
        with self._scene_commit_lock:
            snapshot = self._latest_scene_snapshot
            if snapshot is None:
                return []
            depth_ts = snapshot[0].ts
            if depth_ts <= self._latest_release_ts:
                return []
            revision = self.registry.revision
            observations = [
                (o, o.geometry.pointcloud.points_f32()) for o in self.registry.snapshot()
                if o.state == "observed" and o.scene_snapshot is snapshot
            ]
        confirmed = []
        for name, pose, size, released_at in proxies:
            if depth_ts <= released_at:
                continue
            transform = np.asarray(pose)
            half_size = np.asarray(size) / 2 + PICKUP_DEPTH_TOLERANCE_M
            matches = [
                item for item, points in observations
                if np.count_nonzero(np.all(
                    np.abs((points - transform[:3, 3]) @ transform[:3, :3]) <= half_size,
                    axis=1,
                )) >= max(10, PICKUP_MIN_MATCH_FRACTION * len(points))
            ]
            residuals = self._support_patch_residuals(snapshot, pose, size, 0)
            if residuals is None:
                continue
            band = PICKUP_DEPTH_TOLERANCE_M
            minimum = PICKUP_MIN_MATCH_FRACTION * len(residuals)
            ceiling = transform[2, 3] + np.abs(transform[2, :3]) @ half_size
            ceiling -= self.config.support_plane_z_m
            occupied = (
                len(matches) == 1 and np.count_nonzero(np.isfinite(residuals)) >= minimum
                and not np.any(residuals > ceiling)
            )
            # A missing pixel is unknown support, even when every other
            # sample is within the bench plane tolerance.
            clear = not matches and bool(np.all(np.abs(residuals) <= band))
            if occupied:
                observation = matches[0]
                center = np.eye(4)
                center[:3, :3] = Rotation.from_quat(
                    observation.geometry.pose.orientation.to_list(),
                ).as_matrix()
                center[:3, 3] = observation.center
                length, width, height = (float(value) for value in observation.geometry.size.to_numpy())
                if not all(np.isfinite(value) and value > 0 for value in (length, width, height)):
                    continue
                confirmed.append(ReleasedFootprintEvidence(name, ObservedFootprint(
                    observation.object_id, observation.revision, rigid_matrix(center),
                    (length, width, height), observation.timestamp,
                ), depth_ts, revision))
            elif clear:
                confirmed.append(ReleasedFootprintEvidence(name, None, depth_ts, revision))
        with self._scene_commit_lock:
            if (
                self._latest_scene_snapshot is not snapshot or self.registry.revision != revision
                or depth_ts <= self._latest_release_ts
            ):
                return []
            return confirmed

    @rpc
    def released_footprint_evidence_current(
        self, evidence: list[ReleasedFootprintEvidence],
    ) -> bool:
        with self._scene_commit_lock:
            snapshot = self._latest_scene_snapshot
            return snapshot is not None and all(
                item.depth_ts == snapshot[0].ts
                and item.depth_ts > self._latest_release_ts
                and item.catalog_revision == self.registry.revision
                for item in evidence
            )

    @rpc
    def confirm_reconciled_footprints(self, evidence: list[ReleasedFootprintEvidence]) -> None:
        """Retire only registered release facts that native collision commit applied."""
        with self._scene_commit_lock:
            for item in evidence:
                if item.name.startswith("placed:"):
                    self.registry.forget_release(
                        item.name.removeprefix("placed:"), before_ts=item.depth_ts,
                    )

    def _refresh_live_object(
        self, verified: PointCloud2, snapshot: tuple[Any, Any, Any], label: str,
    ) -> tuple[PointCloud2, np.ndarray] | None:
        """Independently annotate the verified source on the same fresh frame."""
        depth, world_from_optical, info = snapshot
        color = self._synchronized_color(snapshot)
        if color is None or not self._scan_lock.acquire(blocking=False):
            return None
        try:
            detections = self._scan_detector(prompt_free=True).predict_image(color)
            selected = self._match_live_object(detections, verified, snapshot, label)
            if selected is None:
                focused = self._detect_focused_label(self._scan_detector(False), color, label)
                selected = self._match_live_object(focused, verified, snapshot, label)
                if selected is None:
                    return None
                detections = type(detections)(image=color, detections=[
                    *(row for row in detections if not self._same_detection_mask(row, selected)),
                    selected,
                ])
            mask = np.asarray(selected.mask, dtype=bool)
            # Detector masks can start one pixel inside the frame even when
            # the underlying RGB silhouette extends through the image edge.
            margin = WORKBENCH_FRAME_MARGIN_PX
            clipped = bool(
                mask[:margin].any() or mask[-margin:].any()
                or mask[:, :margin].any() or mask[:, -margin:].any()
            )
            if not clipped:
                candidates = self._lift_scan_candidates(
                    detections, color, depth, info, -world_from_optical,
                    prompt_free=True, only=selected, verify_weak_detection=True,
                )
        except (OSError, RuntimeError, TypeError, ValueError):
            # The live depth check stays authoritative if optional annotation fails.
            return None
        finally:
            self._scan_lock.release()
        if clipped:
            return None
        if len(candidates) != 1:
            return None
        geometry = candidates[0][3]
        if geometry.mask is None or not np.any(geometry.mask):
            return None
        points = geometry.pointcloud.points_f32()
        original = verified.points_f32()
        for left, right in ((points, original), (original, points)):
            distances, _ = cKDTree(right).query(
                left, distance_upper_bound=PICKUP_DEPTH_TOLERANCE_M,
            )
            if np.count_nonzero(np.isfinite(distances)) < PICKUP_MIN_MATCH_FRACTION * len(left):
                return None
        geometry.pointcloud.ts = depth.ts
        return geometry.pointcloud, geometry.mask

    @staticmethod
    def _same_detection_mask(first: Any, second: Any) -> bool:
        if first.mask is None or second.mask is None or first.mask.shape != second.mask.shape:
            return False
        left, right = first.mask > 0, second.mask > 0
        overlap = np.count_nonzero(left & right)
        if not overlap:
            return False
        left_count, right_count = np.count_nonzero(left), np.count_nonzero(right)
        return overlap >= 0.95 * max(left_count, right_count) and (
            overlap >= 0.90 * (left_count + right_count - overlap)
        )

    @staticmethod
    def _match_live_object(
        detections: Any, verified: PointCloud2, snapshot: tuple[Any, Any, Any], label: str,
    ) -> Any:
        depth, world_from_optical, info = snapshot
        optical = verified.transform(-world_from_optical).points_f32()
        valid = np.isfinite(optical).all(axis=1) & (optical[:, 2] > 0)
        x, y, z = optical[valid].T
        rows = np.rint(info.K[4] * y / z + info.K[5]).astype(int)
        cols = np.rint(info.K[0] * x / z + info.K[2]).astype(int)
        height, width = depth.data.shape
        inside = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
        pixels = np.unique(rows[inside] * width + cols[inside])
        rows, cols = np.divmod(pixels, width)
        minimum = max(10, PICKUP_MIN_MATCH_FRACTION * len(pixels))
        matches = []
        for detection in detections:
            mask = getattr(detection, "mask", None)
            if (
                detection.name.casefold() == label.casefold() and mask is not None
                and mask.shape == depth.data.shape
                and np.count_nonzero(mask[rows, cols]) >= minimum
            ):
                matches.append(detection)
        return matches[0] if len(matches) == 1 else None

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

    def _detect_pickup_retry(self, color: Image, label: str) -> Any:
        detections = self._scan_detector(prompt_free=True).predict_image(color)
        if any(
            row.name.casefold() == label.casefold() for row in detections
        ):
            return detections
        # An observed object can be misclassified after it moves.
        return self._detect_focused_label(self._scan_detector(prompt_free=False), color, label)

    @staticmethod
    def _detect_focused_label(detector: Any, color: Image, label: str) -> Any:
        # The scan lock also protects the shared prompted detector settings.
        confidence = detector.conf
        try:
            detector.conf = min(confidence, PICKUP_SHAPE_CONFIDENCE)
            detector.set_prompts(text=[label])
            detections = detector.predict_image(color)
            if len(detections) == 0 and detector.conf > FOCUSED_SCAN_FALLBACK_CONFIDENCE:
                detector.conf = FOCUSED_SCAN_FALLBACK_CONFIDENCE
                detections = detector.predict_image(color)
            return detections
        finally:
            detector.conf = confidence

    @rpc
    def redetect_pickup_source(
        self, object_id: str, observation_revision: int, catalog_revision: int | None,
        after_ts: float, timeout_s: float = 0.0,
    ) -> dict[str, Any] | None:
        """Associate a new RGB-D detection after an empty close or lost lift."""
        def miss(reason: str, **details: Any) -> None:
            logger.info(
                "OpenYAM pickup redetection missed", reason=reason, object_id=object_id,
                observation_revision=observation_revision, **details,
            )

        with self._scene_commit_lock:
            current_revision = self.registry.revision
            if catalog_revision is not None and current_revision != catalog_revision:
                miss("catalog_changed", catalog_revision=current_revision)
                return None
            previous = self.registry.resolve(object_id)
            expected_state = "observed" if catalog_revision is None else "held"
            # A newer scan of the same selected object supersedes the older
            # observation. Reacquire from that revision rather than leaving a
            # task unable to recover from a scene update during planning.
            revision_valid = (
                previous.revision == observation_revision or
                (catalog_revision is None and previous.revision > observation_revision)
            )
            if previous.object_id != object_id or not revision_valid or previous.state != expected_state:
                miss("source_changed", actual_revision=previous.revision, state=previous.state)
                return None
        with self._scan_lock:
            try:
                color, depth, info = self._wait_for_pickup_frames(after_ts, timeout_s)
            except RuntimeError:
                miss("stale_rgbd", after_ts=after_ts)
                return None
            transform = self.tfbuffer.get(info.frame_id, self.config.target_frame, color.ts)
            if transform is None:
                miss("camera_transform_unavailable", frame_id=info.frame_id)
                return None
            detections = self._detect_pickup_retry(color, previous.label)
            candidates = self._lift_scan_candidates(
                detections, color, depth, info, transform, prompt_free=True, verify_weak_detection=True,
            )
            with self._scene_commit_lock:
                observation = self.registry.refresh_pickup(
                    previous, current_revision, candidates, (depth, -transform, info),
                )
        if observation is None:
            label = previous.label.casefold()
            detections_matching = sum(row.name.casefold() == label for row in detections)
            candidates_matching = sum(row[0].casefold() == label for row in candidates)
            if not detections_matching:
                miss("target_not_detected")
            elif not candidates_matching:
                miss("target_depth_unavailable", detections=detections_matching)
            elif candidates_matching != 1:
                miss("ambiguous_target", candidates=candidates_matching)
            else:
                miss("catalog_changed_during_detection")
            return None
        return {
            "revision": observation.revision,
            "center": observation.center,
            "size": observation.geometry.size.to_list(),
        }

    @rpc
    def restore_verified_pickup_source(
        self, object_id: str, observation_revision: int, catalog_revision: int, after_ts: float,
    ) -> bool:
        """Restore the unchanged source after fresh evidence of a failed lift."""
        if not np.isfinite(after_ts) or after_ts <= 0:
            return False
        with self._scene_commit_lock:
            if self.registry.revision != catalog_revision:
                return False
            try:
                observation = self.registry.resolve(object_id)
            except LookupError:
                return False
            if (
                observation.object_id != object_id or observation.revision != observation_revision
                or observation.state != "held"
            ):
                return False
        snapshot = self._live_depth_snapshot(after_ts)
        if snapshot is None:
            return False
        try:
            self._verify_pickup_depth(observation.geometry.pointcloud, snapshot)
        except ValueError:
            return False
        with self._scene_commit_lock:
            if self.registry.revision != catalog_revision:
                return False
            self.registry.set_state(object_id, "observed")
            return True

    def _exclude_observed_geometry(
        self, cloud: PointCloud2, observed: PointCloud2, observation: Observation,
    ) -> PointCloud2:
        return self._exclude_scene_object(
            cloud, observed,
            mask=getattr(observation.geometry, "mask", None), mask_snapshot=observation.scene_snapshot,
        )

    def _exclude_scene_object(
        self, cloud: PointCloud2, observed: PointCloud2, *, mask: np.ndarray | None = None,
        mask_snapshot: tuple[Any, Any, Any] | None = None,
    ) -> PointCloud2:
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
        remove = near[np.isfinite(distances)]
        if mask is not None and mask_snapshot is not None and len(remove):
            _, world_from_optical, info = mask_snapshot
            pose = np.asarray(world_from_optical.to_matrix())
            optical = (points[remove] - pose[:3, 3]) @ pose[:3, :3]
            in_front = np.flatnonzero(optical[:, 2] > 0)
            x, y, z = optical[in_front].T
            cols = np.rint(info.K[0] * x / z + info.K[2]).astype(int)
            rows = np.rint(info.K[4] * y / z + info.K[5]).astype(int)
            inside = (rows >= 0) & (rows < mask.shape[0]) & (cols >= 0) & (cols < mask.shape[1])
            # The source may only claim pixels owned by its original detector
            # mask. Nearby scene obstacles and another detection stay present.
            remove = remove[in_front[inside][mask[rows[inside], cols[inside]] > 0]]
        keep = np.ones(len(points), dtype=bool)
        keep[remove] = False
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
        with self._scene_commit_lock:
            self.registry.set_state(object_id, state)

    @rpc
    def record_released_object(
        self, object_id: str, center: tuple[float, float, float],
        size: tuple[float, float, float], timestamp: float,
    ) -> None:
        with self._scene_commit_lock:
            self.registry.record_release(object_id, center, size, timestamp)
            self._latest_release_ts = max(self._latest_release_ts, timestamp)
