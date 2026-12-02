"""Stable identities over replaceable single-snapshot geometry."""

from __future__ import annotations

from dataclasses import dataclass, replace
import threading
from typing import Any, Literal
import uuid

import numpy as np


@dataclass(frozen=True)
class Observation:
    object_id: str
    revision: int
    label: str
    center: tuple[float, float, float]
    timestamp: float
    geometry: Any
    state: Literal["observed", "held", "uncertain"] = "observed"
    scene_snapshot: tuple[Any, Any, Any] | None = None


@dataclass(frozen=True)
class ReleasedObservation:
    object_id: str
    revision: int
    label: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    timestamp: float


class ObservationRegistry:
    """Commit association atomically; ambiguous spatial matches fail closed."""

    def __init__(self, distance_threshold: float = 0.05) -> None:
        self.distance_threshold = distance_threshold
        self.revision = 0
        self._objects: dict[str, Observation] = {}
        self._released: dict[str, ReleasedObservation] = {}
        self._lock = threading.RLock()

    def snapshot(self) -> tuple[Observation, ...]:
        with self._lock:
            return tuple(self._objects.values())

    def clear_observed(self) -> None:
        with self._lock:
            self._objects = {
                key: observation for key, observation in self._objects.items()
                if observation.state != "observed"
            }
            self.revision += 1

    def resolve(self, target: str) -> Observation:
        with self._lock:
            if target in self._objects:
                return self._objects[target]
            matches = [o for o in self._objects.values() if o.label == target]
            if len(matches) != 1:
                raise LookupError(f"Expected one object for {target!r}; found {len(matches)}")
            return matches[0]

    def set_state(self, object_id: str, state: Literal["observed", "held", "uncertain"]) -> None:
        with self._lock:
            self._objects[object_id] = replace(self._objects[object_id], state=state)
            self.revision += 1

    def record_release(
        self, object_id: str, center: tuple[float, float, float],
        size: tuple[float, float, float], timestamp: float,
    ) -> None:
        """Hold release evidence outside the selectable catalog until a fresh scan."""
        if (
            len(center) != 3 or len(size) != 3 or not np.isfinite((*center, *size, timestamp)).all()
            or any(value <= 0 for value in size)
        ):
            raise ValueError("Invalid measured release geometry")
        with self._lock:
            observation = self._objects.pop(object_id, None)
            if observation is not None:
                self._released[object_id] = ReleasedObservation(
                    object_id, observation.revision, observation.label, center, size, timestamp,
                )
                self.revision += 1

    def forget_release(self, object_id: str) -> None:
        """Retire an unmatched release after its prior footprint is covered and empty."""
        with self._lock:
            self._released.pop(object_id, None)

    def _release_matches(
        self, detections: list[tuple[str, tuple[float, float, float], float, Any]],
    ) -> dict[int, ReleasedObservation]:
        by_detection: dict[int, list[ReleasedObservation]] = {}
        unique_releases: set[str] = set()
        for released in self._released.values():
            matches = []
            for index, (label, center, timestamp, geometry) in enumerate(detections):
                if (
                    label.casefold() != released.label.casefold()
                    or timestamp <= released.timestamp
                    or np.linalg.norm(np.asarray(center) - released.center) > self.distance_threshold
                ):
                    continue
                measured = np.sort(geometry.size.to_numpy())
                expected = np.sort(released.size)
                if np.all((measured >= .5 * expected) & (measured <= 1.5 * expected)):
                    matches.append(index)
            for index in matches:
                by_detection.setdefault(index, []).append(released)
            if len(matches) == 1:
                unique_releases.add(released.object_id)
        return {
            index: matches[0] for index, matches in by_detection.items()
            if len(matches) == 1 and matches[0].object_id in unique_releases
        }

    def refresh_pickup(
        self, previous: Observation, catalog_revision: int,
        detections: list[tuple[str, tuple[float, float, float], float, Any]],
        scene_snapshot: tuple[Any, Any, Any],
    ) -> Observation | None:
        with self._lock:
            if (
                self.revision != catalog_revision
                or self._objects.get(previous.object_id) is not previous
                or previous.state not in {"held", "observed"}
            ):
                return None
            matches = [
                (center, timestamp, geometry)
                for label, center, timestamp, geometry in detections
                if label.casefold() == previous.label.casefold()
            ]
            if len(matches) != 1:
                return None
            center, timestamp, geometry = matches[0]
            refreshed = replace(
                previous, revision=previous.revision + 1, state="observed",
                center=center, timestamp=timestamp, geometry=geometry, scene_snapshot=scene_snapshot,
            )
            geometry.object_id = previous.object_id
            self._objects[previous.object_id] = refreshed
            self.revision += 1
            return refreshed

    def replace_labels(
        self,
        labels: list[str] | None,
        detections: list[tuple[str, tuple[float, float, float], float, Any]],
        *,
        scene_snapshot: tuple[Any, Any, Any] | None = None,
    ) -> tuple[Observation, ...]:
        with self._lock:
            previous = tuple(self._objects.values())
            assigned: set[str] = set()
            updates = []
            released_matches = self._release_matches(detections)
            replaced_releases = []
            for index, (label, center, timestamp, geometry) in enumerate(detections):
                if (
                    (labels is not None and label not in labels)
                    or not np.isfinite(center).all()
                    or not np.isfinite(timestamp)
                ):
                    raise ValueError("Invalid snapshot observation")
                matches = [
                    o
                    for o in previous
                    if o.label == label
                    and o.state == "observed"
                    and np.linalg.norm(np.asarray(o.center) - center) <= self.distance_threshold
                ]
                if len(matches) > 1 or (matches and matches[0].object_id in assigned):
                    raise ValueError(f"Ambiguous identity association for {label!r}")
                released = released_matches.get(index) if not matches else None
                old = matches[0] if matches else released
                if released is not None:
                    replaced_releases.append(released.object_id)
                identifier = old.object_id if old else uuid.uuid4().hex
                assigned.add(identifier)
                updates.append(
                    Observation(
                        identifier,
                        old.revision + 1 if old else 1,
                        label,
                        center,
                        timestamp,
                        geometry,
                        scene_snapshot=scene_snapshot,
                    )
                )
            kept = {
                o.object_id: o
                for o in previous
                if o.state != "observed" or (labels is not None and o.label not in labels)
            }
            if len(kept) + len(updates) > 256:
                raise ValueError("Spatial object catalog exceeds 256 descriptors")
            self._objects = kept | {o.object_id: o for o in updates}
            for object_id in replaced_releases:
                del self._released[object_id]
            self.revision += 1
            return tuple(updates)
