"""Generate horizontal placement candidates in native workbench coordinates."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterator

import numpy as np

from openyam_coordinator_agentic.manipulation_intent import Matrix, rigid_matrix

_BEARING_STEP_DEG = 5
_DISTANCE_STEP_M = 0.02


class PlacementSupportState(str, Enum):
    CLEAR = "clear"
    OCCUPIED = "occupied"
    OCCLUDED = "occluded"
    UNKNOWN = "unknown"
    UNAVAILABLE = "unavailable"
    OUTSIDE = "outside"


@dataclass(frozen=True)
class PlacementFootprint:
    pose: Matrix
    size: tuple[float, float, float]
    clearance_m: float


@dataclass(frozen=True)
class PlacementSupport:
    state: PlacementSupportState
    reason: str
    depth_ts: float = 0.0
    scene_key: tuple[float, ...] = ()
    footprint: PlacementFootprint | None = None
    floor_rays: int = 0
    floor_offset_m: float | None = None
    floor_indices: tuple[int, ...] = ()
    occupied_indices: tuple[int, ...] = ()
    shallow_occupancy: bool = False

    def matches(self, previous: PlacementSupport) -> bool:
        return self.scene_key == previous.scene_key and self.footprint == previous.footprint

@dataclass(frozen=True)
class PlacementDestination:
    pose: Matrix
    distance_error_m: float
    clearance_m: float

    @property
    def geometry_rank(self) -> tuple[float, float]:
        # Round to micrometres so symmetric ranges retain equal priority.
        return round(self.distance_error_m, 6), -self.clearance_m


PlacementBounds = tuple[tuple[float, float, float], tuple[float, float, float]]


@dataclass(frozen=True)
class PlacementRegion:
    """Candidate center bounds expressed in the caller's localized frame."""

    frame_from_world: Matrix
    bounds: PlacementBounds

    def __post_init__(self) -> None:
        low, high = self.bounds
        if not all(math.isfinite(a) and math.isfinite(b) and a <= b for a, b in zip(low, high)):
            raise ValueError("Placement region requires ordered finite bounds")

    def contains(self, pose: Matrix) -> bool:
        point = (np.asarray(self.frame_from_world) @ np.asarray(pose))[:3, 3]
        low, high = self.bounds
        return bool(np.all(point >= low) and np.all(point <= high))


@dataclass(frozen=True)
class HorizontalDisplacement:
    distance_m: float
    bearing_deg: float | None = None
    range_m: tuple[float, float] | None = None
    region: PlacementRegion | None = None

    def __post_init__(self) -> None:
        if not math.isfinite(self.distance_m) or self.distance_m <= 0:
            raise ValueError("Placement distance must be positive and finite")
        if self.bearing_deg is not None and not math.isfinite(self.bearing_deg):
            raise ValueError("Placement bearing must be finite")
        if self.range_m is not None:
            low, high = self.range_m
            if (not math.isfinite(low) or not math.isfinite(high)
                    or not 0 < low <= self.distance_m <= high):
                raise ValueError("Placement range must contain the requested distance")

    def candidates(
        self, source: Matrix, max_distance_m: float, *, review: bool = False,
    ) -> Iterator[tuple[float, Matrix]]:
        """Preserve source height and orientation, ordered by displacement error."""
        distances = {self.distance_m} if self.distance_m <= max_distance_m else set()
        span = self.range_m
        if review and max_distance_m > 0:
            span = (min(.01, self.distance_m, max_distance_m), max_distance_m)
        if span is not None:
            low, high = span
            high = min(high, max_distance_m)
            if low <= high:
                distances.update((low, high))
                steps = math.ceil((high - low) / _DISTANCE_STEP_M)
                distances.update(low + step * (high - low) / steps for step in range(1, steps))
        bearings: tuple[float, ...] = (self.bearing_deg,) if self.bearing_deg is not None else ()
        if self.bearing_deg is None or review:
            reference = self.bearing_deg or 0.0
            offsets = range(_BEARING_STEP_DEG if bearings else 0, 360, _BEARING_STEP_DEG)
            bearings += tuple(reference + offset for offset in offsets)
        for distance in sorted(distances, key=lambda value: (abs(value - self.distance_m), value)):
            for bearing in bearings:
                angle = math.radians(bearing % 360)
                pose = [list(row) for row in source]
                pose[0][3] += distance * math.cos(angle)
                pose[1][3] += distance * math.sin(angle)
                yield abs(distance - self.distance_m), rigid_matrix(pose)
