"""Contact support, insertion clearance, and directional ranking for OpenYAM."""

from __future__ import annotations

from typing import Any

import numpy as np
from pydantic import Field
from scipy.spatial import cKDTree

from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.service.spec import BaseConfig
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry

_HISTORICAL_TOP_MAX_TILT_DEG = 45.0
_HISTORICAL_SIDE_MIN_TILT_DEG = 60.0
_HISTORICAL_SIDE_SCORE_SCALE = 0.5


class GraspQualityConfig(BaseConfig):
    """Serializable contact and clearance thresholds shared by all grasp variants."""

    model_config = {"frozen": True, "allow_inf_nan": False}

    min_object_points: int = Field(default=150, gt=0)
    voxel_size_m: float = Field(default=0.003, gt=0)
    min_occupied_voxels: int = Field(default=24, gt=0)
    min_capture_points: int = Field(default=50, gt=0)
    min_closing_span_m: float = Field(default=0.006, gt=0)
    max_tilt_deg: float = Field(default=60.0, gt=0, lt=90)
    tilt_score_floor: float = Field(default=0.5, gt=0, le=1)
    min_raw_score: float = Field(default=0.7, gt=0, le=1)
    min_capture_fraction: float = Field(default=0.25, gt=0, le=1)
    min_contact_points_per_side: int = Field(default=12, gt=0)
    min_contact_normal_alignment: float = Field(default=0.25, gt=0, le=1)
    jaw_margin_m: float = Field(default=0.003, gt=0)
    clearance_m: float = Field(default=0.003, gt=0)
    preferred_support_clearance_m: float = Field(default=0.012, gt=0)
    preferred_capture_margin_m: float = Field(default=0.006, ge=0)
    diversity_distance_m: float = Field(default=0.01, gt=0)
    diversity_angle_deg: float = Field(default=15.0, gt=0)
    max_candidates: int = Field(default=100, gt=0)


def pose_matrix(candidate: GraspCandidate) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = candidate.pose.orientation.to_rotation_matrix()
    matrix[:3, 3] = candidate.pose.position.to_list()
    return matrix


def similar_grasp(a: np.ndarray, b: np.ndarray, distance: float, angle_deg: float) -> bool:
    if np.linalg.norm(a[:3, 3] - b[:3, 3]) >= distance:
        return False
    # Parallel jaws are equivalent after a half-turn around their approach axis.
    relative = a[:3, :3].T @ b[:3, :3]
    angles = [
        np.degrees(np.arccos(np.clip((np.trace(relative @ symmetry) - 1) / 2, -1, 1)))
        for symmetry in (np.eye(3), np.diag([-1, -1, 1]))
    ]
    return min(angles) < angle_deg


class GraspQualityFilter:
    def __init__(
        self,
        gripper: dict[str, Any],
        grasp_frame_to_tcp: list[list[float]],
        config: GraspQualityConfig,
        geometry: GripperGeometry,
    ) -> None:
        self._open_extents = np.asarray(gripper["extents_open"], dtype=float)
        self._open_offset = np.asarray(gripper["offset_open"], dtype=float)
        self._grasp_from_tcp = np.linalg.inv(np.asarray(grasp_frame_to_tcp, dtype=float))
        self.config = config
        self.geometry = geometry

    def filter(
        self,
        candidates: GraspCandidateArray,
        object_cloud: PointCloud2,
        scene_cloud: PointCloud2,
        *,
        support_z: float,
        approach_distance: float,
        failed_grasps: list[np.ndarray] | None = None,
        historical_fallback: bool = False,
    ) -> tuple[GraspCandidateArray, dict[str, Any]]:
        cfg = self.config
        points = object_cloud.points_f32().astype(float, copy=False)
        report: dict[str, Any] = {
            "raw_candidates": len(candidates.candidates),
            "object_points": len(points),
            "rejected": {},
            "retained": [],
            "sweep_blocked": [],
            "collision_blocked": [],
            "capture_blocked": [],
        }
        if historical_fallback:
            report["historical_fallback"] = True

        def reject(reason: str) -> None:
            report["rejected"][reason] = report["rejected"].get(reason, 0) + 1

        def empty(reason: str):
            report["rejected"][reason] = len(candidates.candidates)
            return GraspCandidateArray(candidates.header, []), report

        if (
            candidates.header.frame_id != object_cloud.frame_id
            or scene_cloud.frame_id != object_cloud.frame_id
        ):
            return empty("frame_mismatch")
        if not np.all(np.isfinite(points)):
            return empty("nonfinite_object_points")
        if len(points) < cfg.min_object_points:
            return empty("insufficient_object_points")
        voxels = np.unique(np.floor(points / cfg.voxel_size_m).astype(np.int64), axis=0)
        report["occupied_voxels"] = len(voxels)
        if len(voxels) < cfg.min_occupied_voxels:
            return empty("insufficient_object_coverage")
        # PCA normals, consistently oriented away from the observed centroid.
        _, neighbors = cKDTree(points).query(points, k=min(20, len(points)))
        patches = points[neighbors]
        patches = patches - patches.mean(axis=1, keepdims=True)
        _, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", patches, patches))
        normals = vectors[:, :, 0]
        normals *= np.where(np.sum(normals * (points - points.mean(axis=0)), axis=1) < 0, -1, 1)[
            :, None
        ]
        scene = scene_cloud.points_f32().astype(float, copy=False)
        scene = scene[np.all(np.isfinite(scene), axis=1)]
        if len(scene) < 100:
            return empty("insufficient_scene_geometry")
        tree = cKDTree(scene)
        half_width = self._open_extents[0] / 2 - cfg.jaw_margin_m
        interior_limits = np.concatenate(([half_width], self._open_extents[1:] / 2))
        interior_limits -= cfg.preferred_capture_margin_m
        survivors = []
        for index, candidate in enumerate(candidates.candidates):
            tcp = pose_matrix(candidate)
            if not np.isfinite(candidate.score) or not np.all(np.isfinite(tcp)):
                reject("invalid_proposal")
                continue
            if candidate.score < cfg.min_raw_score:
                reject("low_raw_score")
                continue
            tilt = float(np.degrees(np.arccos(np.clip(tcp[2, 2], -1, 1))))
            if historical_fallback:
                eligible = tilt <= _HISTORICAL_TOP_MAX_TILT_DEG or (
                    _HISTORICAL_SIDE_MIN_TILT_DEG <= tilt <= 90.0
                )
            else:
                eligible = tilt <= cfg.max_tilt_deg
            if not eligible:
                reject("approach_tilt")
                continue
            if any(
                similar_grasp(tcp, failed, 2 * cfg.diversity_distance_m, cfg.diversity_angle_deg)
                for failed in failed_grasps or []
            ):
                reject("previously_failed_grasp")
                continue
            grasp = tcp @ self._grasp_from_tcp
            local = (points - grasp[:3, 3]) @ grasp[:3, :3] - self._open_offset
            local_normals = normals @ grasp[:3, :3]
            # Evaluate fit in the Y/Z contact slab BEFORE clipping the closing axis.
            slab = np.all(np.abs(local[:, 1:]) <= self._open_extents[1:] / 2, axis=1)
            if np.count_nonzero(slab) < cfg.min_capture_points:
                report["capture_blocked"].append(index)
                reject("insufficient_capture_support")
                continue
            lo, hi = np.quantile(local[slab, 0], [0.02, 0.98])
            if lo < -half_width or hi > half_width or hi - lo < cfg.min_closing_span_m:
                reject("object_does_not_fit")
                continue
            capture = slab & (np.abs(local[:, 0]) <= half_width)
            n = int(capture.sum())
            if n < cfg.min_capture_points or n / len(points) < cfg.min_capture_fraction:
                report["capture_blocked"].append(index)
                reject("insufficient_capture_fraction")
                continue
            width = hi - lo
            left = (
                capture
                & (local[:, 0] <= lo + width * 0.25)
                & (local_normals[:, 0] <= -cfg.min_contact_normal_alignment)
            )
            right = (
                capture
                & (local[:, 0] >= hi - width * 0.25)
                & (local_normals[:, 0] >= cfg.min_contact_normal_alignment)
            )
            left_count, right_count = int(left.sum()), int(right.sum())
            if not historical_fallback and min(left_count, right_count) < cfg.min_contact_points_per_side:
                reject("insufficient_opposing_contacts")
                continue
            if historical_fallback:
                capture_center = abs(float(local[capture, 0].mean()))
                capture_center_limit = self._open_extents[0] * 0.28
                if capture_center > capture_center_limit:
                    reject("off_center_capture")
                    continue
            reason = self.geometry.obstruction(
                tcp,
                scene,
                tree,
                points,
                support_z=support_z,
                clearance=cfg.clearance_m,
                approach_distance=approach_distance,
            )
            if reason:
                if reason in ("scene_insertion_collision", "palm_object_collision"):
                    report["sweep_blocked"].append(index)
                if reason in (
                    "support_plane_collision", "scene_insertion_collision", "palm_object_collision"
                ):
                    report["collision_blocked"].append(index)
                reject(reason)
                continue
            if historical_fallback:
                support_quality = min(1.0, n / (cfg.min_capture_points * 3))
                span_quality = min(1.0, width / (self._open_extents[0] * 0.55))
                center_quality = max(0.0, 1.0 - capture_center / capture_center_limit)
                quality = float(candidate.score) * (
                    0.35 + 0.65 * np.mean([support_quality, span_quality, center_quality])
                )
                if tilt >= _HISTORICAL_SIDE_MIN_TILT_DEG:
                    quality *= _HISTORICAL_SIDE_SCORE_SCALE
            else:
                center = abs(float((lo + hi) / 2))
                center_quality = max(0, 1 - center / half_width)
                balance = min(left_count, right_count) / max(left_count, right_count)
                quality = (
                    float(candidate.score)
                    * (0.5 + 0.5 * np.mean([center_quality, balance, n / len(points)]))
                )
            # Give gently tilted approaches room to compete while favoring
            # vertical contact. Both fallback and strict candidates use it.
            quality *= (
                cfg.tilt_score_floor + (1 - cfg.tilt_score_floor) * np.cos(np.radians(tilt)) ** 4
            )
            support_clearance = self.geometry.support_clearance(tcp, support_z)
            # Favor room for tracking error at contact while retaining every
            # pose that already passed the existing clearance checks.
            preferred = max(cfg.clearance_m, cfg.preferred_support_clearance_m)
            quality *= 0.5 + 0.5 * min(1.0, support_clearance / preferred)
            # Favor points that stay inside the jaws under small pose errors.
            # The nominal and attained capture checks still use the full band.
            interior = np.all(
                np.abs(local[capture]) <= interior_limits,
                axis=1,
            )
            capture_reserve = float(np.count_nonzero(interior) / n)
            quality *= 0.5 + 0.5 * capture_reserve
            metrics = {
                "raw_score": float(candidate.score),
                "quality_score": quality,
                "tilt_deg": tilt,
                "capture_points": n,
                "capture_fraction": n / len(points),
                "capture_reserve": capture_reserve,
                "closing_span_m": float(width),
                "left_contact_points": left_count,
                "right_contact_points": right_count,
                "support_clearance_m": support_clearance,
            }
            survivors.append((quality, candidate, tcp, metrics))
        survivors.sort(key=lambda item: item[0], reverse=True)
        selected = []
        for item in survivors:
            if any(
                similar_grasp(item[2], other[2], cfg.diversity_distance_m, cfg.diversity_angle_deg)
                for other in selected
            ):
                reject("duplicate_grasp")
                continue
            if len(selected) >= cfg.max_candidates:
                reject("candidate_limit")
                continue
            selected.append(item)
        report["retained"] = [item[3] for item in selected]
        return GraspCandidateArray(
            candidates.header, [GraspCandidate(item[1].pose, score=item[0]) for item in selected]
        ), report
