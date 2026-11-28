"""Versioned spatial presentation facts and task-bound request codecs.

These values carry no hardware authority. Editing remains owned by the shared
interaction coordinator and accepted destinations by the manipulation package.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any, Literal

from dimos.ar.numeric import finite_number, finite_vector, nonnegative_integer, required_identifier

SPATIAL_FEATURE_REVISION = 1
MAX_SPATIAL_OBJECTS = 256
MAX_SPATIAL_POINTS = 4000
MAX_WORKBENCH_DEPTH_POINTS = 2048
SPATIAL_CLIENT_FEATURES = frozenset({"spatial_objects", "object_placement", "motion_preview"})

def workbench_intrinsics(info: Any) -> dict[str, float] | None:
    if len(info.K) != 9:
        return None
    result = {
        "width": int(info.width), "height": int(info.height),
        "fx": float(info.K[0]), "fy": float(info.K[4]),
        "cx": float(info.K[2]), "cy": float(info.K[5]),
    }
    if (
        not all(math.isfinite(value) for value in result.values())
        or min(result["width"], result["height"], result["fx"], result["fy"]) <= 0
    ):
        return None
    return result


def _quaternion(value: object) -> tuple[float, float, float, float]:
    result = finite_vector(value, "orientation", 4)
    norm = math.hypot(*result)
    if not math.isclose(norm, 1.0, abs_tol=1e-5):
        raise ValueError("orientation must be a unit quaternion")
    return result[0], result[1], result[2], result[3]


@dataclass(frozen=True)
class SpatialObject:
    object_id: str
    observation_revision: int
    label: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    size: tuple[float, float, float]
    timestamp: float
    state: Literal["observed", "held", "uncertain"] = "observed"
    confidence: float | None = None

    @classmethod
    def decode(cls, data: dict[str, Any]) -> SpatialObject:
        position = finite_vector(data.get("position"), "position", 3)
        size = finite_vector(data.get("size"), "size", 3)
        if min(size) <= 0:
            raise ValueError("object size must be positive")
        state = data.get("state")
        if state not in {"observed", "held", "uncertain"}:
            raise ValueError("invalid object state")
        raw_confidence = data.get("confidence")
        confidence = None if raw_confidence is None else finite_number(raw_confidence, "confidence")
        if confidence is not None and not 0 <= confidence <= 1:
            raise ValueError("invalid detection confidence")
        return cls(
            required_identifier(data.get("object_id"), "object_id"),
            nonnegative_integer(data.get("observation_revision"), "observation_revision"),
            required_identifier(data.get("label"), "label"),
            (position[0], position[1], position[2]), _quaternion(data.get("orientation")),
            (size[0], size[1], size[2]), finite_number(data.get("timestamp"), "timestamp"),
            state, confidence,
        )

    def wire(self) -> dict[str, Any]:
        body = asdict(self)
        if self.confidence is None:
            body.pop("confidence")
        for field in ("position", "orientation", "size"):
            body[field] = list(body[field])
        return body


@dataclass(frozen=True)
class SpatialIntentRequest:
    request_id: str
    object_id: str
    observation_revision: int
    target_revision: int
    shared_frame_id: str
    odom_reference_id: str
    epoch: str
    action: Literal["execute", "preview", "reset", "status", "pickup", "preview_pickup"] = "execute"
    attempt_id: str | None = None
    attachment_revision: int | None = None

    @property
    def admission_key(self) -> tuple[str, str, int, str | None]:
        return self.epoch, self.object_id, self.target_revision, self.attempt_id

    @classmethod
    def decode(cls, data: dict[str, Any]) -> SpatialIntentRequest:
        action = data.get("action", "execute")
        if action not in ("execute", "preview", "reset", "status", "pickup", "preview_pickup"):
            raise ValueError("invalid object placement action")
        attempt_id = data.get("attempt_id")
        attachment = data.get("attachment_revision")
        if action == "pickup" and (attempt_id is None or data.get("target_revision") != 0):
            raise ValueError("pickup requires an attempt ID and no staged destination")
        if action == "preview_pickup" and (data.get("target_revision") != 0 or attachment is not None):
            raise ValueError("pickup preview uses an observed source and no staged destination")
        if attempt_id is not None and action not in ("pickup", "status"):
            raise ValueError("pickup attempt ID is unexpected")
        return cls(
            required_identifier(data.get("request_id"), "request_id"),
            required_identifier(data.get("object_id"), "object_id"),
            nonnegative_integer(data.get("observation_revision"), "observation_revision"),
            nonnegative_integer(data.get("target_revision"), "target_revision"),
            required_identifier(data.get("shared_frame_id"), "shared_frame_id"),
            required_identifier(data.get("odom_reference_id"), "odom_reference_id"),
            required_identifier(data.get("epoch"), "epoch"),
            action,
            required_identifier(attempt_id, "attempt_id") if attempt_id is not None else None,
            nonnegative_integer(attachment, "attachment_revision") if attachment is not None else None,
        )


@dataclass(frozen=True)
class SpatialScanRequest:
    request_id: str
    action: Literal["scan", "clear", "depth"] = "scan"
    enabled: bool = True

    @classmethod
    def decode(cls, data: dict[str, Any]) -> SpatialScanRequest:
        action = data.get("action", "scan")
        enabled = data.get("enabled", True)
        if action not in {"scan", "clear", "depth"} or type(enabled) is not bool:
            raise ValueError("invalid workbench action")
        return cls(required_identifier(data.get("request_id"), "request_id"), action, enabled)


@dataclass(frozen=True)
class MotionPreviewReceiptRequest:
    preview_id: str
    plan_id: str
    task_id: str
    task_generation: int
    target_revision: int
    scene_revision: int
    attachment_revision: int
    model_signature: str
    bulk_epoch: str
    status: Literal["completed", "failed"]

    @classmethod
    def decode(cls, data: dict[str, Any]) -> MotionPreviewReceiptRequest:
        status = data.get("status")
        if status not in {"completed", "failed"}:
            raise ValueError("invalid preview receipt status")
        return cls(
            required_identifier(data.get("preview_id"), "preview_id"),
            required_identifier(data.get("plan_id"), "plan_id"),
            required_identifier(data.get("task_id"), "task_id"),
            nonnegative_integer(data.get("task_generation"), "task_generation"),
            nonnegative_integer(data.get("target_revision"), "target_revision"),
            nonnegative_integer(data.get("scene_revision"), "scene_revision"),
            nonnegative_integer(data.get("attachment_revision"), "attachment_revision"),
            required_identifier(data.get("model_signature"), "model_signature"),
            required_identifier(data.get("bulk_epoch"), "bulk_epoch"), status,
        )


def validate_objects(value: object) -> list[dict[str, Any]]:
    if not isinstance(value, list) or len(value) > MAX_SPATIAL_OBJECTS:
        raise ValueError("spatial catalog exceeds 256 descriptors")
    objects = [SpatialObject.decode(item).wire() for item in value if isinstance(item, dict)]
    if len(objects) != len(value) or len({item["object_id"] for item in objects}) != len(objects):
        raise ValueError("spatial catalog has invalid or duplicate objects")
    return objects


def validate_cloud(value: object) -> list[dict[str, Any]]:
    if not isinstance(value, list) or len(value) > MAX_SPATIAL_POINTS:
        raise ValueError("spatial cloud exceeds 4000 tagged positions")
    points = []
    for point in value:
        if not isinstance(point, dict):
            raise ValueError("spatial cloud requires tagged object points")  # noqa: TRY004
        points.append({
            "object_id": required_identifier(point.get("object_id"), "object_id"),
            "position": list(finite_vector(point.get("position"), "position", 3)),
            "height_m": finite_number(point.get("height_m"), "height_m"),
        })
    return points


def validate_camera_depth(value: object) -> list[list[float]]:
    if not isinstance(value, list) or len(value) > MAX_WORKBENCH_DEPTH_POINTS:
        raise ValueError("Workbench depth display exceeds its point budget")
    return [list(finite_vector(point, "point", 3)) for point in value]
