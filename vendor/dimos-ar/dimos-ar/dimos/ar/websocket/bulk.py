"""Bounded v2 bulk assets, incremental records, and upload framing.

This lane carries presentation data and localization pixels, never authority.
An asset revision is immutable and scoped to this server instance.
"""

from __future__ import annotations

import asyncio
from collections import OrderedDict
from collections.abc import Callable, Iterable
from dataclasses import dataclass
import hashlib
import json
import math
import struct
import threading
import time
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from dimos.ar.websocket.protocol import NavigationMapRequest
from uuid import uuid4

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CHUNK_BYTES = 16_384
BINARY_HEADER = struct.Struct("<4sII")
BINARY_MAGIC = b"ARB2"
UPLOAD_MAX_BYTES = 4_194_304
ASSET_MAX_BYTES = 16_777_216
CACHE_MAX_BYTES = 67_108_864
CACHE_MAX_ASSETS = 32
BULK_BYTES_PER_SECOND = 1_048_576
MAX_BULK_RECORD_BYTES = 65_536
CONTROL_PRIORITY_GRACE_S = 0.05


def dumps(value: object) -> str:
    return json.dumps(value, separators=(",", ":"), allow_nan=False)


def _parts(metadata: dict[str, Any], arrays: dict[str, Iterable[Any]]) -> list[dict[str, Any]]:
    parts: list[dict[str, Any]] = []
    current: dict[str, Any] = {"metadata": metadata}
    size = len(dumps(current).encode())
    if size > 14_000:
        raise ValueError("bulk metadata exceeds record budget")
    for field, items in arrays.items():
        for item in items:
            item_size = len(dumps(item).encode()) + len(field) + 8
            if item_size > 14_000:
                raise ValueError("bulk item exceeds record budget")
            if size + item_size > 14_000:
                parts.append(current)
                current, size = {}, 2
            current.setdefault(field, []).append(item)
            size += item_size
    if current:
        parts.append(current)
    return parts


@dataclass(frozen=True)
class BulkAsset:
    kind: str
    ref: dict[str, str]
    records: tuple[str, ...]
    size: int
    recipient: tuple[str, str] | None = None


class BulkAssetStore:
    def __init__(self) -> None:
        self.epoch = uuid4().hex
        self._assets: OrderedDict[tuple[str, str, str], BulkAsset] = OrderedDict()
        self._bytes = 0
        self._lock = threading.RLock()
        self._route_identity: OrderedDict[int, tuple[dict[str, Any], dict[str, str]]] = OrderedDict()
        self._pins: dict[str, tuple[str, str, str]] = {}

    def put(self, kind: str, identity: str, revision: str, value: dict[str, Any],
            *, pin_slot: str | None = None,
            recipient: tuple[str, str] | None = None) -> dict[str, str]:
        key = kind, identity, revision
        with self._lock:
            existing = self._assets.get(key)
            if existing is not None:
                self._assets.move_to_end(key)
                if pin_slot is not None:
                    self._pins[pin_slot] = key
                return dict(existing.ref)
        if kind == "model":
            metadata = {k: v for k, v in value.items() if k not in {"links", "joints"}}
            data = _parts(metadata, {"links": value.get("links", []), "joints": value.get("joints", [])})
        elif kind == "trajectory":
            data = _parts({k: v for k, v in value.items() if k != "trajectory"}, {"points": value["trajectory"]})
        elif kind == "route":
            data = _parts({k: v for k, v in value.items() if k != "path_poses"}, {"points": value["path_poses"]})
        elif kind == "spatial_objects":
            from dimos.ar.replication.spatial_objects import validate_objects
            data = _parts({k: v for k, v in value.items() if k != "objects"},
                          {"objects": validate_objects(value.get("objects"))})
        elif kind == "spatial_cloud":
            from dimos.ar.replication.spatial_objects import validate_cloud
            data = _parts({k: v for k, v in value.items() if k != "points"},
                          {"points": validate_cloud(value.get("points"))})
        elif kind == "camera_depth":
            from dimos.ar.replication.spatial_objects import validate_camera_depth
            data = _parts({}, {"points": validate_camera_depth(value.get("points"))})
        else:
            raise ValueError("unknown bulk asset kind")
        ref = {"epoch": self.epoch, "id": identity, "revision": revision}
        records = tuple(
            dumps({"type": "bulk_record", **ref, "kind": kind, "part": part,
                   "parts": len(data), "data": item}) + "\n"
            for part, item in enumerate(data)
        )
        size = sum(len(record.encode()) for record in records)
        if size > ASSET_MAX_BYTES or any(len(record.encode()) > CHUNK_BYTES for record in records):
            raise ValueError("bulk asset exceeds byte budget")
        asset = BulkAsset(kind, ref, records, size, recipient)
        with self._lock:
            if key not in self._assets:
                self._assets[key] = asset
                self._bytes += size
            if pin_slot is not None:
                self._pins[pin_slot] = key
            while self._bytes > CACHE_MAX_BYTES or len(self._assets) > CACHE_MAX_ASSETS:
                retired_key = next((item for item in self._assets if item not in self._pins.values()), None)
                if retired_key is None:
                    raise ValueError("active bulk assets exceed cache budget")
                retired = self._assets.pop(retired_key)
                self._bytes -= retired.size
        return dict(ref)

    def get(
        self, kind: str, ref: dict[str, Any], *, recipient: tuple[str, str] | None = None,
    ) -> BulkAsset | None:
        if ref.get("epoch") != self.epoch:
            return None
        with self._lock:
            result = self._assets.get((kind, str(ref.get("id")), str(ref.get("revision"))))
            if result is not None:
                if result.recipient is not None and result.recipient != recipient:
                    return None
                self._assets.move_to_end((kind, result.ref["id"], result.ref["revision"]))
            return result

    def compact(
        self, payload: dict[str, Any], *, _slot: str | None = None,
        retained_recipient: tuple[str, str] | None = None,
    ) -> dict[str, Any]:
        body = dict(payload)
        if body.get("type") == "spatial_scene":
            for field, kind, ref_field in (("objects", "spatial_objects", "objects_ref"),
                                            ("points", "spatial_cloud", "cloud_ref")):
                if field in body:
                    value = {field: body.pop(field)}
                    revision = hashlib.sha256(dumps(value).encode()).hexdigest()
                    body[ref_field] = self.put(kind, kind, revision, value, pin_slot=kind)
        if body.get("type") == "workbench_camera_view" and "depth_points" in body:
            value = {"points": body.pop("depth_points")}
            revision = hashlib.sha256(dumps(value).encode()).hexdigest()
            body["depth_ref"] = self.put(
                "camera_depth", "camera_depth", revision, value, pin_slot="camera_depth"
            )
        if body.get("type") == "motion_preview" and "trajectory" in body:
            plan = body.pop("trajectory")
            trajectory = {
                key: plan[key] for key in ("plan_id", "joint_names", "duration", "trajectory")
            }
            if trajectory["plan_id"] != body["plan_id"]:
                raise ValueError("motion preview plan identity mismatch")
            revision = hashlib.sha256(dumps(trajectory).encode()).hexdigest()
            # Polling the full plan must not supersede the preview bytes mid-transfer.
            asset_id = f"motion-preview:{body['plan_id']}"
            if retained_recipient is not None:
                asset_id = f"{asset_id}:{body['preview_id']}"
            body["trajectory_ref"] = self.put(
                "trajectory", asset_id, revision, trajectory, pin_slot="motion_preview",
                recipient=retained_recipient,
            )
        model = body.get("model")
        if isinstance(model, dict):
            revision = str(model["revision"])
            body["model_ref"] = self.put("model", "model", revision, model, pin_slot="model")
            del body["model"]
        plan = body.get("plan")
        if isinstance(plan, dict) and "trajectory" in plan:
            identity = str(plan["plan_id"])
            body["plan_ref"] = self.put("trajectory", identity, hashlib.sha256(dumps(plan).encode()).hexdigest(), plan, pin_slot="plan")
            del body["plan"]
        if body.get("type") == "manipulation_result" and "trajectory" in body:
            identity = str(body["plan_id"])
            body["plan_ref"] = self.put("trajectory", identity, hashlib.sha256(dumps(payload).encode()).hexdigest(), payload, pin_slot="plan")
            del body["trajectory"]
        if "path_poses" in body:
            route = body
            slot = _slot or ("preview" if body.get("preview") is True else "active_goal")
            with self._lock:
                cached = self._route_identity.get(id(payload))
            if (cached is not None and cached[0] is payload
                    and cached[1]["id"] == f"route:{slot}"
                    and self.get("route", cached[1]) is not None):
                ref = cached[1]
            else:
                revision = hashlib.sha256(dumps(route).encode()).hexdigest()
                ref = self.put("route", f"route:{slot}", revision, route, pin_slot=slot)
                with self._lock:
                    self._route_identity[id(payload)] = (payload, ref)
                    while len(self._route_identity) > 8:
                        self._route_identity.popitem(last=False)
            with self._lock:
                self._pins[slot] = ("route", ref["id"], ref["revision"])
            body = {k: v for k, v in body.items() if k != "path_poses"}
            body["route_ref"] = dict(ref)
        for field in ("preview", "active_goal"):
            if isinstance(body.get(field), dict):
                body[field] = self.compact(body[field], _slot=field)
        return body


class TokenBucket:
    def __init__(self, rate: float, capacity: float) -> None:
        self.rate, self.capacity = rate, capacity
        self.tokens = capacity
        self.updated = time.monotonic()

    def take(self, amount: float = 1) -> bool:
        now = time.monotonic()
        self.tokens = min(self.capacity, self.tokens + max(0, now - self.updated) * self.rate)
        self.updated = now
        if not math.isfinite(amount) or amount > self.tokens:
            return False
        self.tokens -= amount
        return True


class BulkUpload:
    def __init__(self, identity: int, size: int, capture_id: str | None = None) -> None:
        if type(identity) is not int or not 0 <= identity < 2**32:
            raise ValueError("invalid bulk upload id")
        if type(size) is not int or not 6 <= size <= UPLOAD_MAX_BYTES:
            raise ValueError("invalid bulk upload size")
        self.identity, self.size = identity, size
        self.capture_id = capture_id
        self.data = bytearray()
        self.started = time.monotonic()
        self.last_progress = self.started

    def append(self, chunk: bytes) -> bytes | None:
        if len(chunk) > CHUNK_BYTES or len(chunk) <= BINARY_HEADER.size:
            raise ValueError("invalid bulk chunk size")
        magic, identity, offset = BINARY_HEADER.unpack_from(chunk)
        if magic != BINARY_MAGIC or identity != self.identity or offset != len(self.data):
            raise ValueError("bulk chunk identity or offset mismatch")
        if (time.monotonic() - self.started > 30
                or time.monotonic() - self.last_progress > 5
                or len(self.data) + len(chunk) - 12 > self.size):
            raise ValueError("bulk upload expired or exceeds declared size")
        self.data.extend(chunk[12:])
        self.last_progress = time.monotonic()
        return bytes(self.data) if len(self.data) == self.size else None


def binary_chunks(identity: int, payload: bytes) -> Iterable[bytes]:
    for offset in range(0, len(payload), CHUNK_BYTES - BINARY_HEADER.size):
        yield BINARY_HEADER.pack(BINARY_MAGIC, identity, offset) + payload[offset:offset + CHUNK_BYTES - 12]


class BulkPeer:
    """One replaceable asset per identity and one pending sample per sensor kind."""

    def __init__(
        self, websocket: Any, epoch: str, budget: TokenBucket,
        active: Callable[[], int], controls_pending: Callable[[], bool],
    ) -> None:
        self.websocket, self.epoch, self.budget = websocket, epoch, budget
        self._active, self._controls_pending = active, controls_pending
        self._local = TokenBucket(BULK_BYTES_PER_SECOND, MAX_BULK_RECORD_BYTES)
        self._assets: OrderedDict[tuple[str, str], tuple[BulkAsset, float]] = OrderedDict()
        self._latest: OrderedDict[tuple[str, str], str] = OrderedDict()
        self._lidar: tuple[dict[str, Any], bytes] | None = None
        self.navigation_map_request: NavigationMapRequest | None = None
        self._workbench_depth: tuple[dict[str, Any], bytes] | None = None
        self._navigation_map: tuple[dict[str, Any], bytes] | None = None
        self._last_navigation_map: tuple[dict[str, Any], bytes] | None = None
        self._acknowledged_map_grid: str | None = None
        self._offered_map_grid: tuple[str, str] | None = None
        self._last_sensor = "navigation_map"
        self._serial = 0
        self._wake = asyncio.Event()
        self._current = False
        self._current_asset: tuple[str, str, str] | None = None
        self.uploading = False
        self.task: asyncio.Task[None] | None = None

    @property
    def busy(self) -> bool:
        return self._current or bool(self._assets) or self._lidar is not None or self._navigation_map is not None or self._workbench_depth is not None

    def enqueue(self, asset: BulkAsset) -> None:
        key = asset.kind, asset.ref["id"]
        queued = self._assets.get(key)
        if (self._current_asset == (*key, asset.ref["revision"])
                or (queued is not None and queued[0].ref["revision"] == asset.ref["revision"])):
            return
        self._latest[key] = asset.ref["revision"]
        self._latest.move_to_end(key)
        while len(self._latest) > 32:
            self._latest.popitem(last=False)
        self._assets[key] = asset, time.monotonic()
        self._assets.move_to_end(key)
        if len(self._assets) > 8:
            oldest = next(
                (item for item, (queued, _) in self._assets.items() if queued.recipient is None),
                next(iter(self._assets)),
            )
            self._assets.pop(oldest)
        self._wake.set()

    def lidar(
        self, data: bytes, *, shared_frame_id: str = "", source_generation: int | None = None
    ) -> None:
        if len(data) <= MAX_BULK_RECORD_BYTES:
            header: dict[str, Any] = {"shared_frame_id": shared_frame_id}
            if source_generation is not None:
                header["source_generation"] = source_generation
            self._lidar = (header, data)
            self._wake.set()

    def workbench_depth(self, header: dict[str, Any], data: bytes) -> None:
        if 0 < len(data) <= 2_048 * 12 and len(data) % 12 == 0:
            self._workbench_depth = (header, data)
            self._wake.set()

    def clear_workbench_depth(self) -> None:
        self._workbench_depth = None

    def set_navigation_map(self, request: NavigationMapRequest) -> None:
        current = self.navigation_map_request
        if current is not None and current.subscription_id == request.subscription_id:
            if request.sequence <= current.sequence:
                return
        elif not request.enabled:
            return
        if not request.enabled or current is None or current.subscription_id != request.subscription_id:
            self._acknowledged_map_grid = None
            self._offered_map_grid = None
        self.navigation_map_request = request if request.enabled else None
        self._navigation_map = self._last_navigation_map = None

    def acknowledge_navigation_map_grid(self, subscription_id: str, grid_id: str) -> None:
        request = self.navigation_map_request
        if request and request.subscription_id == subscription_id and self._offered_map_grid == (subscription_id, grid_id):
            self._acknowledged_map_grid = grid_id

    def navigation_map(self, request: NavigationMapRequest, header: dict[str, Any], data: bytes) -> None:
        if self.navigation_map_request is request and len(data) <= MAX_BULK_RECORD_BYTES:
            cell_count = header["width"] * header["height"]
            identity = [header["odom_reference_id"], header["source_generation"], header["width"],
                        header["height"], header["resolution"], header["origin"]]
            grid_id = hashlib.sha256(dumps(identity).encode() + data[:cell_count]).hexdigest()
            header = {**header, "grid_id": grid_id}
            comparable = {key: value for key, value in header.items() if key != "snapshot_sequence"}, data
            if comparable == self._last_navigation_map and self._acknowledged_map_grid == grid_id:
                return
            self._last_navigation_map = comparable
            self._navigation_map = (header, data)
            self._wake.set()

    async def _send_binary(self, kind: str, header: dict[str, Any], payload: bytes) -> None:
        self._serial = (self._serial + 1) % 2**32
        await self._send(dumps({"type": "bulk_binary_begin", "kind": kind, "epoch": self.epoch,
                               "id": self._serial, "total_bytes": len(payload), **header}) + "\n")
        for chunk in binary_chunks(self._serial, payload):
            if kind == "workbench_depth" and self._assets:
                # A retained trajectory may preempt this optional sample.
                break
            await self._send(chunk)

    async def consume(self, size: int) -> None:
        if not 0 <= size <= min(MAX_BULK_RECORD_BYTES, self.budget.capacity):
            raise ValueError("bulk record exceeds the available burst capacity")
        priority_deadline = asyncio.get_running_loop().time() + CONTROL_PRIORITY_GRACE_S
        while True:
            self._local.rate = BULK_BYTES_PER_SECOND / max(1, self._active())
            self.budget.take(0)
            self._local.take(0)
            if ((not self._controls_pending()
                 or asyncio.get_running_loop().time() >= priority_deadline)
                    and self.budget.tokens >= size
                    and self._local.tokens >= size):
                self.budget.take(size)
                self._local.take(size)
                break
            await asyncio.sleep(0.005)

    async def _send(self, value: str | bytes) -> None:
        size = len(value.encode()) if isinstance(value, str) else len(value)
        await self.consume(size)
        async with asyncio.timeout(2):
            await self.websocket.send(value)
        await asyncio.sleep(0)

    async def run(self) -> None:
        while True:
            if (not self._assets and self._lidar is None and self._navigation_map is None
                    and self._workbench_depth is None):
                self._wake.clear()
                await self._wake.wait()
            self._current = True
            try:
                if self._assets:
                    key = next(
                        (item for item, (asset, _) in self._assets.items()
                         if asset.recipient is not None),
                        next(iter(self._assets)),
                    )
                    asset, queued_at = self._assets.pop(key)
                    started = time.monotonic()
                    self._current_asset = (*key, asset.ref["revision"])
                    for record in asset.records:
                        if self._latest.get(key) != asset.ref["revision"]:
                            break
                        await self._send(record)
                    else:
                        if asset.recipient is not None:
                            logger.info(
                                "Retained preview bulk sent", asset_id=asset.ref["id"],
                                queue_ms=round(1000 * (started - queued_at), 2),
                                send_ms=round(1000 * (time.monotonic() - started), 2),
                            )
                elif self._navigation_map is not None and (
                    self._lidar is None or self._last_sensor == "lidar"
                ):
                    (header, payload), self._navigation_map = self._navigation_map, None
                    self._last_sensor = "navigation_map"
                    included = self._acknowledged_map_grid != header["grid_id"]
                    if included:
                        self._acknowledged_map_grid = None
                        self._offered_map_grid = (header["subscription_id"], header["grid_id"])
                    else:
                        payload = payload[header["width"] * header["height"]:]
                    await self._send_binary("navigation_map", {**header, "grid_included": included}, payload)
                elif self._workbench_depth is not None and (
                    self._lidar is None or self._last_sensor != "workbench_depth"
                ):
                    (header, payload), self._workbench_depth = self._workbench_depth, None
                    self._last_sensor = "workbench_depth"
                    await self._send_binary("workbench_depth", header, payload)
                elif self._lidar is not None:
                    (header, payload), self._lidar = self._lidar, None
                    self._last_sensor = "lidar"
                    await self._send_binary("lidar", header, payload)
            finally:
                self._current_asset = None
                self._current = False
