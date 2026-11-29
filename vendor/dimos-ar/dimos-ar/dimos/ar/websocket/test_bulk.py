from __future__ import annotations

import asyncio
from contextlib import AsyncExitStack
import json
import time

import pytest
import websockets

from dimos.ar.websocket.bulk import (
    CHUNK_BYTES,
    BulkAssetStore,
    BulkPeer,
    BulkUpload,
    TokenBucket,
    binary_chunks,
)
from dimos.ar.websocket.protocol import NavigationMapRequest
from test_support.websocket import (
    TYPESCRIPT_LOCA_ONE,
    ServerHarness,
    _encode_localization_observations_frame,
    _send_hello_request,
)


def _plan(count: int = 8192) -> dict:
    return {"plan_id": "checked-1", "group_id": "arm", "target_revision": 7,
            "joint_names": [f"j{i}" for i in range(24)], "duration": count / 100,
            "trajectory": [{"time": i / 100, "positions": [i / 10000] * 24}
                           for i in range(count)]}


@pytest.mark.asyncio
async def test_navigation_map_grid_ack_bounds_bandwidth_and_survives_viewport_changes() -> None:
    peer = BulkPeer(None, "epoch", TokenBucket(1_048_576, 65_536), lambda: 1, lambda: False)
    frames: asyncio.Queue[tuple[dict, bytes]] = asyncio.Queue()

    async def capture(kind: str, header: dict, payload: bytes) -> None:
        assert kind == "navigation_map"
        await frames.put((header, payload))

    peer._send_binary = capture
    task = asyncio.create_task(peer.run())
    request = NavigationMapRequest("view", 0, True, None)
    peer.set_navigation_map(request)
    header = {"width": 2, "height": 1, "resolution": 1.0, "origin": (0, 0),
              "odom_reference_id": "odom", "source_generation": 0, "subscription_id": "view",
              "snapshot_sequence": 1, "robot": (0, 0, 0)}
    try:
        peer.navigation_map(request, header, b"\x00\x01dynamic")
        first, data = await asyncio.wait_for(frames.get(), 1)
        assert first["grid_included"] and data == b"\x00\x01dynamic"
        peer.acknowledge_navigation_map_grid("other", first["grid_id"])
        peer.acknowledge_navigation_map_grid("view", "f" * 64)
        peer.navigation_map(request, {**header, "snapshot_sequence": 2}, b"\x00\x01dynamic")
        again, _ = await asyncio.wait_for(frames.get(), 1)
        assert again["grid_included"]  # no acknowledgement: repeat the keyframe
        peer.acknowledge_navigation_map_grid("view", first["grid_id"])
        peer.navigation_map(request, {**header, "snapshot_sequence": 3, "robot": (1, 0, 0)}, b"\x00\x01dynamic")
        delta, data = await asyncio.wait_for(frames.get(), 1)
        assert not delta["grid_included"] and data == b"dynamic"
        request = NavigationMapRequest("view", 1, True, (1, 0))
        peer.set_navigation_map(request)
        peer.navigation_map(request, {**header, "snapshot_sequence": 4}, b"\x00\x01dynamic")
        same, data = await asyncio.wait_for(frames.get(), 1)
        assert not same["grid_included"] and data == b"dynamic"
        peer.navigation_map(request, {**header, "snapshot_sequence": 5}, b"\x00\x02dynamic")
        changed, data = await asyncio.wait_for(frames.get(), 1)
        assert changed["grid_included"] and data == b"\x00\x02dynamic"
        # A full grid replaces the client's cache, so returning to A before B is
        # acknowledged must send A in full again.
        peer.navigation_map(request, {**header, "snapshot_sequence": 6}, b"\x00\x01dynamic")
        returned, _ = await asyncio.wait_for(frames.get(), 1)
        assert returned["grid_included"]
        replacement = NavigationMapRequest("new-view", 0, True, None)
        peer.set_navigation_map(replacement)
        peer.navigation_map(replacement, {**header, "subscription_id": "new-view", "snapshot_sequence": 7}, b"\x00\x01dynamic")
        reopened, _ = await asyncio.wait_for(frames.get(), 1)
        assert reopened["grid_included"]
    finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)


def test_maximum_trajectory_is_incremental_and_not_repeated_in_control() -> None:
    store = BulkAssetStore()
    plan = _plan()
    compact = store.compact({"type": "manipulation_state", "plan": plan})
    assert "plan" not in compact
    assert len(json.dumps(compact)) < 1024
    asset = store.get("trajectory", compact["plan_ref"])
    assert asset is not None
    assert all(len(part.encode()) <= CHUNK_BYTES for part in asset.records)
    assert sum(len(json.loads(part)["data"].get("points", [])) for part in asset.records) == 8192
    assert store.compact({"plan": plan})["plan_ref"] == compact["plan_ref"]
    assert store.get("trajectory", compact["plan_ref"]) is asset
    assert store.get("trajectory", {**compact["plan_ref"], "epoch": "retired"}) is None


def test_model_and_nested_routes_use_revision_references() -> None:
    store = BulkAssetStore()
    model = {"revision": "model-1", "root": "base", "links": [{"name": "base"}], "joints": []}
    result = store.compact({"model": model, "preview": {"type": "nav_goal", "path_poses": [[1, 2, 3, 4]], "ts": 1}})
    assert "model" not in result
    assert "path_poses" not in result["preview"]
    assert store.get("model", result["model_ref"]) is not None
    assert store.get("route", result["preview"]["route_ref"]) is not None


def test_active_model_stays_fetchable_after_many_plans_and_routes() -> None:
    store = BulkAssetStore()
    compact = store.compact({"model": {"revision": "unchanged", "links": [], "joints": []}})
    for index in range(70):
        plan = _plan(3)
        plan["plan_id"] = f"plan-{index}"
        store.compact({"plan": plan, "active_goal": {"path_poses": [[index, 0, 0, 0]], "ts": index}})
    assert len(store._assets) <= 32
    assert store.get("model", compact["model_ref"]) is not None


def test_repromoted_cached_route_is_pinned_during_preview_churn() -> None:
    store = BulkAssetStore()
    original = {"path_poses": [[0, 0, 0, 0]], "ts": 1}
    ref = store.compact(original)["route_ref"]
    store.compact({"path_poses": [[1, 1, 0, 0]], "ts": 2})
    store.compact(original)
    for index in range(50):
        store.compact({"path_poses": [[index, 1, 0, 0]], "ts": index, "preview": True})
    assert store.get("route", ref) is not None


def test_bulk_upload_rejects_reordering_oversize_and_expiry(monkeypatch) -> None:
    data = b"x" * 40_000
    chunks = list(binary_chunks(5, data))
    assert all(len(chunk) <= CHUNK_BYTES for chunk in chunks)
    upload = BulkUpload(5, len(data))
    assert upload.append(chunks[0]) is None
    with pytest.raises(ValueError, match="offset"):
        upload.append(chunks[0])
    assert upload.append(chunks[1]) is None
    assert upload.append(chunks[2]) == data
    with pytest.raises(ValueError):
        BulkUpload(1, 4_194_305)
    expired = BulkUpload(5, len(data))
    monkeypatch.setattr("dimos.ar.websocket.bulk.time.monotonic", lambda: expired.started + 16)
    with pytest.raises(ValueError, match="expired"):
        expired.append(chunks[0])


async def _attach(stack: AsyncExitStack, harness: ServerHarness, hello: dict):
    bulk = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{harness.port}{hello['bulk_url']}"))
    await bulk.send(json.dumps({"type": "bulk_hello_request", "protocol_version": 2,
                               "client_id": hello["client_id"], "token": hello["bulk_token"]}))
    ready = json.loads(await asyncio.wait_for(bulk.recv(), 1))
    assert ready["epoch"] == hello["bulk_epoch"]
    return bulk


@pytest.mark.asyncio
async def test_map_grid_ack_round_trip_on_real_bulk_socket() -> None:
    h = ServerHarness()
    h.start()
    try:
        async with AsyncExitStack() as stack:
            control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
            hello = await _send_hello_request(control)
            bulk = await _attach(stack, h, hello)
            peer = h._server._connection(hello["client_id"]).bulk_peer
            request = NavigationMapRequest("view", 0, True, None)
            h.loop.call_soon_threadsafe(peer.set_navigation_map, request)
            header = {"subscription_id": "view", "sequence": 0, "snapshot_sequence": 1,
                      "odom_reference_id": "odom", "source_generation": 0, "shared_frame_id": "shared",
                      "map_odom_rotation": [0, 0, 0, 1], "width": 2, "height": 1, "resolution": 1,
                      "origin": [0, 0], "robot": [0, 0, 0], "target": None, "height_count": 0, "route_count": 0}
            h.loop.call_soon_threadsafe(peer.navigation_map, request, header, b"\x00\x01")
            full = json.loads(await asyncio.wait_for(bulk.recv(), 2))
            assert full["grid_included"] and full["total_bytes"] == 2
            assert isinstance(await asyncio.wait_for(bulk.recv(), 2), bytes)
            await bulk.send(json.dumps({"type": "navigation_map_grid_ack", "subscription_id": "view", "grid_id": full["grid_id"]}))
            for _ in range(100):
                if peer._acknowledged_map_grid == full["grid_id"]:
                    break
                await asyncio.sleep(.01)
            assert peer._acknowledged_map_grid == full["grid_id"]
            h.loop.call_soon_threadsafe(peer.navigation_map, request,
                                       {**header, "snapshot_sequence": 2, "robot": [1, 0, 0]}, b"\x00\x01")
            delta = json.loads(await asyncio.wait_for(bulk.recv(), 2))
            assert not delta["grid_included"] and delta["total_bytes"] == 0
    finally:
        h.stop()


async def _capture(harness: ServerHarness, control, hello: dict) -> str:
    harness._server.schedule_send_to_client(hello["client_id"], json.dumps({
        "type": "localization_observations_request", "capture_policy": "any_angle", "observation_count": 1}) + "\n")
    while True:
        request = json.loads(await control.recv())
        if request["type"] == "localization_observations_request":
            return request["capture_id"]


@pytest.mark.asyncio
async def test_bulk_pairing_never_counts_as_control_and_stale_tokens_cannot_reattach() -> None:
    h = ServerHarness()
    h.start()
    try:
        async with AsyncExitStack() as stack:
            control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
            hello = await _send_hello_request(control)
            bulk = await _attach(stack, h, hello)
            assert h._server.connection_count == 1
            assert not control.protocol.extensions
            await bulk.close()
            assert h._server.connection_count == 1
            await control.close()
        async with websockets.connect(f"ws://127.0.0.1:{h.port}/ws/bulk") as stale:
            await stale.send(json.dumps({"type": "bulk_hello_request", "protocol_version": 2,
                                        "client_id": hello["client_id"], "token": hello["bulk_token"]}))
            with pytest.raises(websockets.ConnectionClosed):
                await stale.recv()
        assert h._server.connection_count == 0
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_five_peers_keep_controls_live_during_trajectory_and_jpeg_bulk() -> None:
    uploads = []
    h = ServerHarness(on_localization_observations=lambda observations, client, _sync: uploads.append(client))
    h._handler_kwargs["on_state_request"] = lambda _request, socket: h._server.schedule_send_to(
        socket, '{"type":"agent_message","text":"ack"}\n')
    h.start()
    try:
        async with AsyncExitStack() as stack:
            controls, bulks, hellos = [], [], []
            for _ in range(5):
                control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
                hello = await _send_hello_request(control)
                controls.append(control)
                hellos.append(hello)
                bulks.append(await _attach(stack, h, hello))
            h._server.schedule_broadcast_text(json.dumps({"type": "manipulation_state", "plan": _plan()}) + "\n")
            # One receiver deliberately leaves its bulk socket unread. Control
            # acknowledgments still use five independent small bounded queues.
            for peer in controls:
                await peer.send('{"type":"state_request"}')
            started = time.monotonic()
            for peer in controls:
                while True:
                    frame = json.loads(await asyncio.wait_for(peer.recv(), 1))
                    if frame.get("text") == "ack":
                        break
            assert time.monotonic() - started < 1
            assert h._server.connection_count == 5
            capture_id = await _capture(h, controls[0], hellos[0])
            await bulks[0].send(json.dumps({"type": "bulk_upload_begin", "kind": "localization",
                                           "upload_id": 4, "total_bytes": len(TYPESCRIPT_LOCA_ONE),
                                           "capture_id": capture_id}))
            while json.loads(await asyncio.wait_for(bulks[0].recv(), 2)).get("type") != "bulk_upload_ready":
                pass
            for chunk in binary_chunks(4, TYPESCRIPT_LOCA_ONE):
                await bulks[0].send(chunk)
            while json.loads(await asyncio.wait_for(bulks[0].recv(), 2)).get("type") != "bulk_upload_result":
                pass
            assert uploads == [hellos[0]["client_id"]]
            assert h._server.connection_count == 5
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_invalid_control_batch_retires_only_its_source() -> None:
    h = ServerHarness()
    h.start()
    try:
        async with websockets.connect(f"ws://127.0.0.1:{h.port}") as offender:
            await _send_hello_request(offender)
            async with websockets.connect(f"ws://127.0.0.1:{h.port}") as observer:
                await _send_hello_request(observer)
                await offender.send('{"type":"state_request"}\n' * 33)
                with pytest.raises(websockets.ConnectionClosed):
                    await offender.recv()
                await observer.send('{"type":"localization_start_request"}')
                for _ in range(20):
                    if h.localization_start_requests:
                        break
                    await asyncio.sleep(0.01)
                assert len(h.localization_start_requests) == 1
                assert h._server.connection_count == 1
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_maximum_jpeg_upload_does_not_block_control_stop() -> None:
    received, stops = [], []
    h = ServerHarness(
        on_localization_observations=lambda values, _client, _sync: received.append(len(values[0].jpeg)),
        on_estop_request=lambda *_args: stops.append(time.monotonic()),
    )
    intrinsics = json.dumps({"fx": 100, "fy": 100, "cx": 50, "cy": 50,
                             "width": 100, "height": 100,
                             "distortion_model": "none", "distortion": []}).encode()
    overhead = len(_encode_localization_observations_frame(b"", intrinsics))
    payload = _encode_localization_observations_frame(b"x" * (4_194_304 - overhead), intrinsics)
    h.start()
    try:
        async with AsyncExitStack() as stack:
            control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
            hello = await _send_hello_request(control)
            bulk = await _attach(stack, h, hello)
            capture_id = await _capture(h, control, hello)
            await bulk.send(json.dumps({"type": "bulk_upload_begin", "kind": "localization",
                                       "upload_id": 9, "total_bytes": len(payload),
                                       "capture_id": capture_id}))
            assert json.loads(await bulk.recv())["type"] == "bulk_upload_ready"

            first_chunk, continue_upload = asyncio.Event(), asyncio.Event()

            async def upload() -> None:
                for index, chunk in enumerate(binary_chunks(9, payload)):
                    await bulk.send(chunk)
                    if index == 0:
                        first_chunk.set()
                        await continue_upload.wait()

            uploading = asyncio.create_task(upload())
            await first_chunk.wait()
            await control.send('{"type":"estop_request"}')
            for _ in range(50):
                if stops:
                    break
                await asyncio.sleep(0.01)
            assert stops and not received
            continue_upload.set()
            await uploading
            response = json.loads(await asyncio.wait_for(bulk.recv(), 8))
            assert response["status"] == "accepted"
            assert received == [4_194_304 - overhead]
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_five_maximum_jpegs_ignore_empty_download_budget_and_yield_to_control_stop() -> None:
    received, stops = [], []
    h = ServerHarness(
        on_localization_observations=lambda values, client, _sync: received.append(client),
        on_estop_request=lambda *_args: stops.append(time.monotonic()),
    )
    intrinsics = json.dumps({"fx": 100, "fy": 100, "cx": 50, "cy": 50,
                             "width": 100, "height": 100,
                             "distortion_model": "none", "distortion": []}).encode()
    overhead = len(_encode_localization_observations_frame(b"", intrinsics))
    payload = _encode_localization_observations_frame(b"x" * (4_194_304 - overhead), intrinsics)
    h.start()
    try:
        h._server._bulk_budget.tokens = 0
        h._server._bulk_budget.rate = 0
        async with AsyncExitStack() as stack:
            controls, bulks, captures = [], [], []
            for _ in range(5):
                control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
                hello = await _send_hello_request(control)
                controls.append(control)
                bulks.append(await _attach(stack, h, hello))
                captures.append(await _capture(h, control, hello))
            admitted = [asyncio.Event() for _ in range(5)]
            resume = asyncio.Event()

            async def upload(index: int) -> None:
                bulk = bulks[index]
                await bulk.send(json.dumps({"type": "bulk_upload_begin", "kind": "localization",
                                           "upload_id": index, "total_bytes": len(payload),
                                           "capture_id": captures[index]}))
                assert json.loads(await bulk.recv())["type"] == "bulk_upload_ready"
                for part, chunk in enumerate(binary_chunks(index, payload)):
                    await bulk.send(chunk)
                    if part == 0:
                        admitted[index].set()
                        await resume.wait()
                assert json.loads(await bulk.recv())["status"] == "accepted"

            tasks = [asyncio.create_task(upload(index)) for index in range(5)]
            try:
                await asyncio.wait_for(asyncio.gather(*(event.wait() for event in admitted)), 1)
                await controls[0].send('{"type":"estop_request"}')
                for _ in range(50):
                    if stops:
                        break
                    await asyncio.sleep(0.01)
                assert stops and not received
                started = time.monotonic()
                resume.set()
                await asyncio.wait_for(asyncio.gather(*tasks), 2)
                assert time.monotonic() - started < 2
                assert len(set(received)) == 5
                assert h._server.connection_count == 5
                assert h._server._bulk_budget.tokens == 0
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_polled_plan_cannot_interrupt_an_exact_preview_transfer() -> None:
    store = BulkAssetStore()
    plan = _plan(250)
    preview = store.compact({"type": "motion_preview", "plan_id": plan["plan_id"], "trajectory": plan})
    polled = store.compact({"type": "manipulation_state", "plan": plan})
    preview_asset = store.get("trajectory", preview["trajectory_ref"])
    polled_asset = store.get("trajectory", polled["plan_ref"])
    assert preview_asset is not None and len(preview_asset.records) > 1
    assert polled_asset is not None

    sent: asyncio.Queue[dict] = asyncio.Queue()
    release = asyncio.Event()

    class Socket:
        async def send(self, value: str) -> None:
            await sent.put(json.loads(value))
            await release.wait()

    peer = BulkPeer(Socket(), store.epoch, TokenBucket(1e9, 1e9), lambda: 1, lambda: False)
    peer.enqueue(preview_asset)
    worker = asyncio.create_task(peer.run())
    try:
        first = await asyncio.wait_for(sent.get(), 1)
        peer.enqueue(polled_asset)
        release.set()
        records = [first] + [
            await asyncio.wait_for(sent.get(), 1)
            for _ in range(len(preview_asset.records) + len(polled_asset.records) - 1)
        ]
        assert records == [json.loads(record) for record in (*preview_asset.records, *polled_asset.records)]
        assert records[0]["data"]["metadata"]["plan_id"] == plan["plan_id"]
    finally:
        worker.cancel()
        await asyncio.gather(worker, return_exceptions=True)


@pytest.mark.asyncio
async def test_inflight_asset_requests_deduplicate_but_new_revision_replaces() -> None:
    class Socket:
        def __init__(self):
            self.entered, self.release = asyncio.Event(), asyncio.Event()
            self.sent = []

        async def send(self, value):
            self.entered.set()
            await self.release.wait()
            self.sent.append(json.loads(value))

    store = BulkAssetStore()
    first = store.put("route", "active", "first", {"path_poses": [[1, 0, 0, 0]], "ts": 1})
    second = store.put("route", "active", "second", {"path_poses": [[2, 0, 0, 0]], "ts": 2})
    socket = Socket()
    peer = BulkPeer(socket, store.epoch, TokenBucket(1_048_576, 65_536), lambda: 1, lambda: False)
    peer.enqueue(store.get("route", first))
    task = asyncio.create_task(peer.run())
    try:
        await asyncio.wait_for(socket.entered.wait(), 1)
        peer.enqueue(store.get("route", first))
        peer.enqueue(store.get("route", first))
        assert len(peer._assets) == 0
        peer.enqueue(store.get("route", second))
        assert len(peer._assets) == 1
        socket.release.set()
        for _ in range(20):
            if len(socket.sent) == 2:
                break
            await asyncio.sleep(0.01)
        assert [record["revision"] for record in socket.sent] == ["first", "second"]
        peer.enqueue(store.get("route", second))
        for _ in range(20):
            if len(socket.sent) == 3:
                break
            await asyncio.sleep(0.01)
        assert len(socket.sent) == 3
    finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)


@pytest.mark.asyncio
async def test_preview_and_active_route_both_complete_without_replacing_each_other() -> None:
    store = BulkAssetStore()
    state = store.compact({"type": "interaction_state",
                           "preview": {"path_poses": [[1, 0, 0, 0]] * 400, "ts": 1},
                           "active_goal": {"path_poses": [[2, 0, 0, 0]] * 400, "ts": 2}})
    assert state["preview"]["route_ref"]["id"] != state["active_goal"]["route_ref"]["id"]
    sent = []

    class Socket:
        async def send(self, value):
            sent.append(json.loads(value))

    peer = BulkPeer(Socket(), store.epoch, TokenBucket(1_048_576, 65_536), lambda: 1, lambda: False)
    for field in ("preview", "active_goal"):
        peer.enqueue(store.get("route", state[field]["route_ref"]))
    task = asyncio.create_task(peer.run())
    try:
        for _ in range(30):
            if len({record["id"] for record in sent}) == 2:
                break
            await asyncio.sleep(0.01)
        assert {record["id"] for record in sent} == {"route:preview", "route:active_goal"}
        assert sum(len(record["data"].get("points", [])) for record in sent) == 800
    finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)


@pytest.mark.asyncio
async def test_capture_restart_retires_old_bulk_completion_without_clock_thresholds() -> None:
    received = []
    h = ServerHarness(on_localization_observations=lambda values, *_args: received.append(values))
    intrinsics = json.dumps({"fx": 100, "fy": 100, "cx": 50, "cy": 50,
                             "width": 100, "height": 100,
                             "distortion_model": "none", "distortion": []}).encode()
    payload = _encode_localization_observations_frame(b"x" * 40_000, intrinsics)
    h.start()
    try:
        async with AsyncExitStack() as stack:
            control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
            hello = await _send_hello_request(control)
            bulk = await _attach(stack, h, hello)
            old = await _capture(h, control, hello)
            await bulk.send(json.dumps({"type": "bulk_upload_begin", "kind": "localization",
                                       "upload_id": 7, "total_bytes": len(payload), "capture_id": old}))
            assert json.loads(await bulk.recv())["type"] == "bulk_upload_ready"
            chunks = list(binary_chunks(7, payload))
            await bulk.send(chunks[0])
            await control.send('{"type":"localization_start_request"}')
            for _ in range(50):
                if h.localization_start_requests:
                    break
                await asyncio.sleep(0.01)
            assert h.localization_start_requests
            for chunk in chunks[1:]:
                await bulk.send(chunk)
            rejected = json.loads(await bulk.recv())
            assert rejected["status"] == "rejected" and rejected["code"] == "capture_retired"
            assert not received
            current = await _capture(h, control, hello)
            assert current != old
            await bulk.send(json.dumps({"type": "bulk_upload_begin", "kind": "localization",
                                       "upload_id": 8, "total_bytes": len(TYPESCRIPT_LOCA_ONE),
                                       "capture_id": current}))
            assert json.loads(await bulk.recv())["type"] == "bulk_upload_ready"
            await bulk.send('{"type":"bulk_upload_cancel","upload_id":7}')
            assert json.loads(await bulk.recv())["upload_id"] == 7
            for chunk in binary_chunks(8, TYPESCRIPT_LOCA_ONE):
                await bulk.send(chunk)
            assert json.loads(await bulk.recv())["status"] == "accepted"
            assert len(received) == 1
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_upload_cancel_is_idempotent_and_bulk_cache_error_identifies_reference() -> None:
    h = ServerHarness()
    h.start()
    try:
        async with AsyncExitStack() as stack:
            control = await stack.enter_async_context(websockets.connect(f"ws://127.0.0.1:{h.port}/ws"))
            hello = await _send_hello_request(control)
            bulk = await _attach(stack, h, hello)
            capture_id = await _capture(h, control, hello)
            await bulk.send(json.dumps({"type": "bulk_upload_begin", "kind": "localization",
                                       "upload_id": 1, "total_bytes": 30_000, "capture_id": capture_id}))
            assert json.loads(await bulk.recv())["type"] == "bulk_upload_ready"
            await bulk.send(next(iter(binary_chunks(1, bytes(30_000)))))
            for _ in range(2):
                await bulk.send('{"type":"bulk_upload_cancel","upload_id":1}')
                assert json.loads(await bulk.recv())["status"] == "cancelled"
            ref = {"kind": "trajectory", "epoch": hello["bulk_epoch"],
                   "id": "missing", "revision": "retired"}
            await bulk.send(json.dumps({"type": "bulk_get", **ref}))
            response = json.loads(await bulk.recv())
            assert response == {"type": "bulk_error", "code": "asset_unavailable", **ref}
            assert h._server.connection_count == 1
    finally:
        h.stop()


@pytest.mark.asyncio
async def test_largest_lidar_record_progresses_despite_continuous_control_pressure():
    from unittest.mock import AsyncMock

    socket = AsyncMock()
    checks = 0

    def controls_pending():
        nonlocal checks
        checks += 1
        return True

    peer = BulkPeer(socket, "epoch", TokenBucket(1_048_576, 65_536),
                    lambda: 1, controls_pending)
    payload = bytes(65_536)
    await asyncio.wait_for(peer._send(payload), 2)
    socket.send.assert_awaited_once_with(payload)
    assert checks > 1


@pytest.mark.asyncio
async def test_impossible_bulk_record_fails_instead_of_waiting_forever():
    from unittest.mock import AsyncMock

    peer = BulkPeer(AsyncMock(), "epoch", TokenBucket(1_048_576, 65_536),
                    lambda: 1, lambda: False)
    with pytest.raises(ValueError, match="burst capacity"):
        await peer.consume(65_537)


def _retained_preview(hello: dict) -> dict:
    return {
        "type": "motion_preview", "plan_id": "checked-1", "preview_id": "preview-1",
        "actor_session": hello["client_id"], "connection_id": hello["bulk_token"],
        "bulk_epoch": hello["bulk_epoch"], "trajectory": _plan(4),
    }


@pytest.mark.asyncio
async def test_retained_preview_routes_asset_and_recovery_to_actor_only() -> None:
    harness = ServerHarness()
    harness.start()
    try:
        async with AsyncExitStack() as stack:
            uri = f"ws://127.0.0.1:{harness.port}/ws"
            actor = await stack.enter_async_context(websockets.connect(uri))
            viewer = await stack.enter_async_context(websockets.connect(uri))
            actor_hello = await _send_hello_request(actor)
            viewer_hello = await _send_hello_request(viewer)
            actor_bulk = await _attach(stack, harness, actor_hello)
            viewer_bulk = await _attach(stack, harness, viewer_hello)
            server = harness._server
            queued = asyncio.run_coroutine_threadsafe(
                server.send_retained_motion_preview(_retained_preview(actor_hello), lambda: True),
                harness.loop,
            )
            await asyncio.wrap_future(queued)
            envelope = json.loads(await asyncio.wait_for(actor.recv(), 2))
            offered = json.loads(await asyncio.wait_for(actor_bulk.recv(), 2))
            ref = envelope["trajectory_ref"]
            assert envelope["type"] == "motion_preview"
            assert offered["id"] == ref["id"]
            assert offered["data"]["points"] == _plan(4)["trajectory"]

            # A viewer with a copied ref must still get no trajectory, while
            # the originating connection can recover an evicted client copy.
            request = json.dumps({"type": "bulk_get", "kind": "trajectory", **ref})
            await viewer_bulk.send(request)
            rejected = json.loads(await asyncio.wait_for(viewer_bulk.recv(), 2))
            assert rejected["code"] == "asset_unavailable"
            await actor_bulk.send(request)
            assert json.loads(await asyncio.wait_for(actor_bulk.recv(), 2)) == offered
            with pytest.raises(TimeoutError):
                await asyncio.wait_for(viewer.recv(), .05)
    finally:
        harness.stop()


@pytest.mark.asyncio
async def test_retained_preview_rechecks_connection_after_encoder_yields() -> None:
    from types import SimpleNamespace
    from unittest.mock import Mock

    from dimos.ar.websocket.server import WebSocketServer

    hello = {"client_id": "actor", "bulk_token": "old-token", "bulk_epoch": "epoch"}
    store = BulkAssetStore()
    store.epoch = hello["bulk_epoch"]
    original = SimpleNamespace(retired=False, bulk_peer=Mock(), bulk_token="old-token")
    successor = SimpleNamespace(retired=False, bulk_peer=Mock(), bulk_token="new-token")
    connections = {"actor": original}

    async def encode(operation):
        result = operation()
        connections["actor"] = successor
        return result

    server = SimpleNamespace(
        bulk=store, _encoder=SimpleNamespace(run=encode),
        _connection=connections.get, schedule_send_to=Mock(),
    )
    await WebSocketServer.send_retained_motion_preview(
        server, _retained_preview(hello), lambda: True,
    )
    original.bulk_peer.enqueue.assert_not_called()
    successor.bulk_peer.enqueue.assert_not_called()
    server.schedule_send_to.assert_not_called()


@pytest.mark.asyncio
async def test_retained_preview_asset_precedes_queued_advisory_assets() -> None:
    store = BulkAssetStore()
    peer = BulkPeer(None, store.epoch, TokenBucket(1_048_576, 65_536), lambda: 1, lambda: False)
    records: asyncio.Queue[dict] = asyncio.Queue()

    async def send(record):
        records.put_nowait(json.loads(record))

    peer._send = send
    plan = _plan(4)
    advisory = store.put("trajectory", "advisory", "one", plan)
    exact = store.put("trajectory", "exact", "one", plan, recipient=("actor", "token"))
    peer.enqueue(store.get("trajectory", advisory))
    peer.enqueue(store.get("trajectory", exact, recipient=("actor", "token")))
    run = asyncio.create_task(peer.run())
    try:
        assert (await asyncio.wait_for(records.get(), 2))["id"] == "exact"
        assert (await asyncio.wait_for(records.get(), 2))["id"] == "advisory"
    finally:
        run.cancel()
        with pytest.raises(asyncio.CancelledError):
            await run
