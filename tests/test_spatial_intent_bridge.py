"""Exercise AR actor fencing, durable Place admission and native dependency discovery."""

import asyncio
from dataclasses import asdict, replace
import json
import time
from types import SimpleNamespace

import numpy as np

from dimos.ar.replication.interaction import InteractionCoordinator, InteractionRequest
from dimos.ar.replication.spatial_intent import SpatialIntentBridge
from dimos.ar.replication.spatial_objects import MotionPreviewReceiptRequest, SpatialIntentRequest
from dimos.protocol.rpc.rpc_utils import RemoteError


def bridge():
    owner = InteractionCoordinator(clock=lambda: 100.0)
    owner.connect("a")
    owner.connect("b")
    app = SpatialIntentBridge()
    app._initialize_spatial_intents()
    app._safety = SimpleNamespace(stopped=False)
    sent, admitted, receipts = [], [], []
    clients = {
        actor: SimpleNamespace(active=True, alignment=object(), seen_at=time.monotonic())
        for actor in ("a", "b")
    }
    connections = {
        actor: SimpleNamespace(retired=False, bulk_token=f"connection-{actor}", bulk_peer=object())
        for actor in ("a", "b")
    }
    app._localization = SimpleNamespace(
        _clients=clients,
        frames=SimpleNamespace(
            shared_frame_id="map", odom_reference_id="odom", T_map_native=np.eye(4)
        ),
    )
    app._interaction_controller = SimpleNamespace(state=owner, arm_quiescent=True)
    app._ws_server = SimpleNamespace(
        _connection=lambda actor: connections.get(actor),
        bulk=SimpleNamespace(epoch="bulk"),
        schedule_send_to_client=lambda actor, body: sent.append((actor, json.loads(body))),
    )

    def admit(staged, admission):
        admitted.append((staged, admission))
        return {"status": "accepted", "task_id": "task-1"}

    app._spatial_intent = SimpleNamespace(
        ar_spatial_admit=admit,
        ar_motion_preview_receipt=lambda *args: receipts.append(args) or True,
    )
    app._spatial_objects["cup"] = {
        "object_id": "cup",
        "observation_revision": 1,
        "label": "Cup",
        "position": [0, 0, 1],
        "orientation": [0, 0, 0, 1],
        "size": [0.1, 0.1, 0.2],
    }
    return app, owner, sent, admitted, receipts


def test_expected_preview_failure_keeps_traceback_off_the_headset():
    app, _, sent, _, _ = bridge()

    def no_grasp(*args):
        raise RemoteError("ValueError", "builtins", ("No clear grasp found",), "diagnostic stack")

    async def run(work):
        return work()

    app._spatial_intent.ar_spatial_preview_placement = no_grasp
    app._spatial_scan_worker = SimpleNamespace(run=run)
    request = SpatialIntentRequest("preview", "cup", 1, 0, "map", "odom", "epoch", "preview_pickup")

    asyncio.run(app._preview_spatial_placement(request, "a", {}, {}))

    assert sent == [("a", {
        "type": "spatial_intent_result", "request_id": "preview",
        "status": "rejected", "reason": "No clear grasp found",
    })]


def stage(owner):
    grant = owner.handle(
        "a",
        InteractionRequest(
            "grab",
            "acquire",
            owner.epoch,
            kind="object_placement",
            object_id="cup",
            acquisition_id="grab",
            position=(1.0, 2.0, 3.0),
            orientation=(0.0, 0.0, 0.0, 1.0),
        ),
    )
    assert grant.status == "accepted"
    released = owner.handle(
        "a",
        InteractionRequest(
            "release",
            "release",
            owner.epoch,
            lease_id=grant.lease_id,
            sequence=1,
        ),
    )
    assert released.status == "accepted"
    target = owner.target_for("object", "cup")
    return SpatialIntentRequest("place", "cup", 1, target.revision, "map", "odom", owner.epoch)


def test_staged_preparation_is_reused_only_with_fresh_exact_native_facts():
    app, owner, sent, admitted, _ = bridge()
    app._spatial_objects["cup"]["label"] = "apple"
    request = stage(owner)
    target = owner.target_for("object", "cup")
    prepared = []
    native = {"joints": {"joint": 0.0}, "scene": "checked", "generation": 1}
    app._spatial_intent.ar_spatial_placement_preview_state = lambda: native

    def plan(staged, admission, *, speculative):
        assert speculative is True
        prepared.append((staged, admission))
        return {"plan_id": "prepared", "_prepared_state": dict(native)}

    async def run():
        app._loop = asyncio.get_running_loop()
        app._spatial_intent.ar_spatial_preview_placement = plan
        app._prepare_released_placement("a", target)
        await app._placement_preparation
        staged, admission = prepared[-1]
        assert staged["target_revision"] == request.target_revision
        assert admission["control_epoch"] == request.epoch
        native["scene"] = "different"
        assert await app._ready_placement("a", staged, admission) is None
        native["scene"] = "checked"
        assert await app._ready_placement("b", staged, admission) is None
        assert await app._ready_placement("a", staged, admission) == {"plan_id": "prepared"}
        assert await app._ready_placement("a", staged, admission) is None
        app._prepare_released_placement("a", target)
        await app._placement_preparation
        app._retire_spatial_task("stop", "a")
        assert await app._ready_placement("a", staged, admission) is None
        assert admitted == sent == []

    app._spatial_intent.ar_spatial_stop = lambda *_: None
    try:
        asyncio.run(run())
    finally:
        app._placement_prepare_worker.close()


def test_running_preparation_never_delays_explicit_lookup_after_reset():
    from threading import Event

    app, owner, _, _, _ = bridge()
    app._spatial_objects["cup"]["label"] = "apple"
    request = stage(owner)
    target = owner.target_for("object", "cup")
    entered, finish = Event(), Event()

    def plan(*args, **kwargs):
        entered.set()
        assert finish.wait(2)
        return {"plan_id": "stale", "_prepared_state": {}}

    async def run():
        app._loop = asyncio.get_running_loop()
        app._spatial_intent.ar_spatial_preview_placement = plan
        app._prepare_released_placement("a", target)
        job = app._placement_preparation
        assert await asyncio.to_thread(entered.wait, 1)
        staged, admission = app._placement_admission(
            request, "a", target, app._spatial_objects["cup"],
        )
        assert await app._ready_placement("a", staged, admission) is None
        app._broadcast_interaction = lambda: None
        app._on_spatial_intent_request(replace(request, action="reset"), "a")
        finish.set()
        await asyncio.gather(job, return_exceptions=True)
        assert await app._ready_placement("a", staged, admission) is None

    try:
        asyncio.run(run())
    finally:
        finish.set()
        app._placement_prepare_worker.close()


def test_place_uses_actor_and_freezes_full_pose_once():
    app, owner, sent, admitted, _ = bridge()
    request = stage(owner)
    app._on_spatial_intent_request(request, "b")
    assert sent[-1][1]["status"] == "stale"
    assert not admitted
    app._on_spatial_intent_request(request, "a")
    assert sent[-1][1]["task_id"] == "task-1"
    assert admitted[0][0]["actor_session"] == "a"
    assert np.allclose(np.asarray(admitted[0][0]["object_pose"])[:3, 3], [1, 2, 3])
    app._on_spatial_intent_request(replace(request, request_id="duplicate"), "a")
    assert len(admitted) == 1
    assert sent[-1][1]["task_id"] == "task-1"


def test_duplicate_place_retains_task_after_observation_refresh():
    app, owner, sent, admitted, _ = bridge()
    request = stage(owner)
    app._on_spatial_intent_request(request, "a")
    app._spatial_objects["cup"]["observation_revision"] = 2
    app._on_spatial_intent_request(replace(request, request_id="duplicate"), "a")
    assert sent[-1][1]["status"] == "accepted"
    assert sent[-1][1]["task_id"] == "task-1"
    assert len(admitted) == 1


def test_receipts_bind_connection_actor_and_all_retained_plan_references():
    app, _, _, _, receipts = bridge()
    receipt = MotionPreviewReceiptRequest(
        "preview",
        "plan",
        "task",
        2,
        3,
        4,
        5,
        "model",
        "bulk",
        "completed",
    )
    identity = {key: value for key, value in asdict(receipt).items() if key != "status"}
    identity.update(actor_session="a", connection_id="connection-a")
    app._spatial_previews["preview"] = identity
    app._on_motion_preview_receipt(receipt, "b")
    app._on_motion_preview_receipt(replace(receipt, plan_id="different-plan"), "a")
    assert not receipts
    connection = app._ws_server._connection("a")
    connection.bulk_token = "reconnected"
    app._on_motion_preview_receipt(receipt, "a")
    assert not receipts
    connection.bulk_token = "connection-a"
    app._on_motion_preview_receipt(receipt, "a")
    assert len(receipts) == 1 and receipts[0][0] == identity
    assert "preview" not in app._spatial_previews


def test_suspended_or_incomplete_bulk_cannot_provide_successful_evidence():
    app, _, _, _, receipts = bridge()
    receipt = MotionPreviewReceiptRequest(
        "preview",
        "plan",
        "task",
        2,
        3,
        4,
        5,
        "model",
        "bulk",
        "completed",
    )
    identity = {key: value for key, value in asdict(receipt).items() if key != "status"}
    identity.update(actor_session="a", connection_id="connection-a")
    app._spatial_previews["preview"] = identity
    app._localization._clients["a"].active = False
    app._ws_server._connection("a").bulk_peer = None
    app._on_motion_preview_receipt(receipt, "a")
    assert receipts[0][2:] == (False, False, False)


def test_inherited_optional_intent_spec_is_discovered_by_native_blueprint():
    from dimos.ar.module import ARModule
    from dimos.ar.replication.spatial_intent import ARSpatialIntentSpec
    from dimos.core.coordination.blueprints import BlueprintAtom
    from dimos.spec.utils import spec_annotation_compliance
    from openyam_coordinator_agentic.intent_module import ManipulationIntentModule

    atom = BlueprintAtom.create(ARModule, {})
    refs = [ref for ref in atom.module_refs if ref.name == "_spatial_intent"]
    assert len(refs) == 1 and refs[0].optional
    assert refs[0].spec is ARSpatialIntentSpec
    assert spec_annotation_compliance(ManipulationIntentModule, ARSpatialIntentSpec)
    from typing_extensions import get_protocol_members

    assert get_protocol_members(ARSpatialIntentSpec) <= set(ManipulationIntentModule.rpcs)


def test_unrelated_client_retirement_preserves_initiating_preview():
    app, _, _, _, _ = bridge()
    retired = []
    app._spatial_intent.ar_spatial_stop = lambda reason, actor=None: retired.append((reason, actor))
    app._spatial_previews = {
        "preview-a": {"actor_session": "a"},
        "preview-b": {"actor_session": "b"},
    }
    app._retire_spatial_task("client disconnected", "b")
    assert retired == [("client disconnected", "b")]
    assert "preview-a" in app._spatial_previews
    assert "preview-b" not in app._spatial_previews


def test_complete_ar_blueprint_resolves_intent_and_owner_dependencies(monkeypatch):
    from pathlib import Path

    from dimos.core.coordination.module_coordinator import resolve_module_refs

    monkeypatch.setenv(
        "OPENYAM_WORKSPACE_CONFIG", str(Path("workspace-config/openyam_bench.json").resolve())
    )
    from openyam_coordinator_agentic.blueprints.ar import make_openyam_ar_grasp_agent
    from openyam_coordinator_agentic.config import load_workspace_config

    blueprint = make_openyam_ar_grasp_agent(load_workspace_config()).solidify()
    refs = resolve_module_refs(blueprint)
    assert refs["armodule", "_spatial_intent"] == "manipulationintentmodule"
    assert refs["manipulationintentmodule", "_spatial_presenter"] == "armodule"
    assert refs["manipulationintentmodule", "_task_runtime"] == "archeckedmanipulationmodule"
    assert refs["taskboundpickandplacemodule", "_scene"] == "denseobjectsceneregistrationmodule"
    owner = next(
        atom for atom in blueprint.active_blueprints if atom.name == "archeckedmanipulationmodule"
    )
    loaded = owner.kwargs["model"].model.load()
    assert "arm/yam_joint4" in {joint.name for joint in loaded.joints}


def test_scene_projects_native_geometry_using_one_frame_snapshot():
    app, _, _, _, _ = bridge()
    frames = app._localization.frames
    frames.T_map_native[:3, 3] = [10, 20, 30]
    reads = []

    class Localization:
        @property
        def frames(self):
            reads.append(True)
            assert len(reads) == 1, "scene projection and frame IDs need one snapshot"
            return frames

    app._localization = Localization()
    published = []
    app._schedule_spatial = lambda body, actor=None: published.append(body)
    app.ar_publish_spatial_scene(
        [
            {
                "object_id": "cup",
                "observation_revision": 1,
                "label": "cup",
                "position": [1, 2, 3],
                "orientation": [0, 0, 0, 1],
                "size": [0.1, 0.2, 0.3],
                "timestamp": 12.0,
                "state": "observed",
            },
        ],
        [{"object_id": "cup", "position": [0, 0, 0], "height_m": 0.02}],
    )
    assert published[0]["objects"][0]["position"] == [11, 22, 33]
    assert published[0]["points"] == [
        {"object_id": "cup", "position": [10, 20, 30], "height_m": 0.02}
    ]
    assert published[0]["shared_frame_id"] == "map"
    assert app._native_spatial_objects[0]["position"] == [1, 2, 3]


def test_spatial_progress_schedules_busy_union_on_event_loop():
    app, owner, _, _, _ = bridge()
    callbacks, published = [], []
    app._loop = SimpleNamespace(call_soon_threadsafe=callbacks.append)
    app._schedule_spatial = lambda body, actor=None: published.append(body)
    app._broadcast_interaction = lambda: None
    app._agent_service = SimpleNamespace(idle=True)
    app.ar_publish_spatial_task({"tasks": [{"task_id": "task", "outcome": None, "revision": 0}]})
    assert not owner.agent_busy
    callbacks.pop()()
    assert owner.agent_busy
    # An agent idle transition between legs cannot release the macro reservation.
    app._update_spatial_agent_busy()
    assert owner.agent_busy
    app.ar_publish_spatial_task(
        {"tasks": [{"task_id": "task", "outcome": "cancelled", "uncertain": True, "revision": 1}]}
    )
    callbacks.pop()()
    assert owner.agent_busy
    app.ar_publish_spatial_task(
        {"tasks": [{"task_id": "task", "outcome": "done", "uncertain": False, "revision": 2}]}
    )
    app._agent_service.idle = False
    callbacks.pop()()
    assert owner.agent_busy
    app._agent_service.idle = True
    app._update_spatial_agent_busy()
    assert not owner.agent_busy
    assert [item["type"] for item in published] == ["spatial_task"] * 3


def test_reconnect_reconciles_consumed_revision_without_resubmitting():
    app, owner, sent, admitted, _ = bridge()
    request = stage(owner)
    app._on_spatial_intent_request(request, "a")
    assert admitted[0][1]["mode"] == "manual"
    owner.disconnect("a")
    app._on_spatial_intent_request(request, "b")
    assert sent[-1][1]["status"] == "rejected"

    updates = []
    def status(epoch, object_id, revision):
        assert (epoch, object_id, revision) == (request.epoch, request.object_id, request.target_revision)
        return {"task_id": "task-1", "phase": "terminal", "outcome": "cancelled", "revision": 2}

    app._spatial_intent.ar_spatial_admission_status = status
    app._schedule_spatial = lambda body, actor: updates.append((actor, body))
    app._on_spatial_intent_request(replace(request, request_id="query", action="status"), "b")
    assert sent[-1][1] == {
        "type": "spatial_intent_result", "request_id": "query", "status": "accepted", "task_id": "task-1"
    }
    assert len(admitted) == 1
    assert updates[0][0] == "b"
    assert updates[0][1]["outcome"] == "cancelled"


def test_cancel_acquisition_discards_exact_unconsumed_stage_when_release_won():
    _, owner, _, _, _ = bridge()
    request = stage(owner)
    assert owner.staged_object("cup", request.target_revision, "a", owner.epoch) is not None
    cancelled = owner.handle(
        "a", InteractionRequest(
            "reset", "cancel_acquire", owner.epoch, acquisition_id="grab"
        ),
    )
    assert cancelled.status == "accepted"
    assert owner.staged_object("cup", request.target_revision, "a", owner.epoch) is None


def test_pickup_admits_observed_object_without_creating_a_stage():
    app, owner, sent, admitted, _ = bridge()
    request = SpatialIntentRequest(
        "pick", "cup", 1, 0, "map", "odom", owner.epoch,
        "pickup", "pick-attempt",
    )
    app._interaction_controller.arm_quiescent = False
    app._on_spatial_intent_request(request, "a")
    assert sent[-1][1]["status"] == "busy"
    assert not admitted
    app._interaction_controller.arm_quiescent = True
    app._on_spatial_intent_request(request, "a")
    assert sent[-1][1]["status"] == "accepted"
    assert admitted[0][0]["attempt_id"] == "pick-attempt"
    assert admitted[0][0]["object_pose"] == admitted[0][0]["observed_box_pose"]
    assert owner.staged_object("cup", 0, "a", owner.epoch) is None
    app._on_spatial_intent_request(request, "a")
    assert len(admitted) == 1
    assert sent[-1][1]["task_id"] == "task-1"


def test_pickup_preview_plans_from_observation_without_staging_or_admitting_motion():
    app, owner, sent, admitted, _ = bridge()
    previews, planned = [], []
    request = SpatialIntentRequest(
        "show-pickup", "cup", 1, 0, "map", "odom", owner.epoch, "preview_pickup",
    )

    def plan(staged, admission):
        planned.append((staged, admission))
        return {"plan_id": "plan", "duration": 1.5}

    async def run(work):
        return work()

    async def publish(payload, client_id):
        previews.append((payload, client_id))

    async def simulate():
        app._loop = asyncio.get_running_loop()
        app._spatial_intent.ar_spatial_preview_placement = plan
        app._spatial_scan_worker = SimpleNamespace(run=run)
        app._send_spatial_payload = publish
        app._on_spatial_intent_request(SpatialIntentRequest.decode(asdict(request)), "a")
        await app._advisory_previews["a"]

    asyncio.run(simulate())

    assert not admitted
    assert not owner.agent_busy
    assert planned[0][0]["target_revision"] == 0
    assert planned[0][0]["object_pose"] == planned[0][0]["observed_box_pose"]
    assert previews[0][0]["advisory"]
    assert previews[0][0]["task_id"] == request.request_id
    assert previews[0][1] == "a"
    assert sent[-1][1]["status"] == "accepted"


def test_latest_request_reuses_stop_and_ignores_pickup_retransmissions():
    app, owner, sent, admitted, _ = bridge()
    first = SpatialIntentRequest("first", "cup", 1, 0, "map", "odom", owner.epoch, "pickup", "p1")
    next_request = replace(first, request_id="second", attempt_id="p2")
    latest = replace(first, request_id="third", attempt_id="p3")
    stops = []

    def stop(reason, client_id):
        stops.append((reason, client_id))
        app._loop.call_soon_threadsafe(stopped)

    def stopped():
        app._spatial_task_owners.clear()
        owner.set_agent_busy(False)

    async def simulate():
        app._loop = asyncio.get_running_loop()
        app._spatial_intent.ar_spatial_stop = stop
        app._spatial_intent.ar_spatial_quiescent = lambda: True
        app._on_spatial_intent_request(first, "a")
        app._on_spatial_intent_request(next_request, "a")
        app._on_spatial_intent_request(next_request, "a")
        app._on_spatial_intent_request(
            replace(next_request, action="status", request_id="lookup"), "a"
        )
        app._on_spatial_intent_request(replace(first, request_id="first-retry"), "a")
        app._on_spatial_intent_request(latest, "a")
        await asyncio.wait_for(app._spatial_replacement_workers["a"], timeout=2)

    asyncio.run(simulate())

    assert stops == [("Replaced by newer request", "a")]
    assert [staged["attempt_id"] for staged, _ in admitted] == ["p1", "p3"]
    assert [(reply["request_id"], reply["status"]) for _, reply in sent] == [
        ("first", "accepted"), ("lookup", "accepted"), ("first-retry", "accepted"),
        ("second", "rejected"), ("third", "accepted"),
    ]


def test_stale_destination_cannot_cancel_a_running_pickup():
    app, owner, sent, admitted, _ = bridge()
    pickup = SpatialIntentRequest("first", "cup", 1, 0, "map", "odom", owner.epoch, "pickup", "p1")
    app._on_spatial_intent_request(pickup, "a")
    app._on_spatial_intent_request(
        replace(pickup, request_id="invalid", action="execute", attempt_id=None, target_revision=3),
        "a",
    )

    assert len(admitted) == 1
    assert not app._spatial_replacements
    assert sent[-1][1]["status"] == "stale"


def test_physical_replacement_waits_for_fresh_native_safety_observation():
    app, owner, _, admitted, _ = bridge()
    first = SpatialIntentRequest("first", "cup", 1, 0, "map", "odom", owner.epoch, "pickup", "p1")
    latest = replace(first, request_id="latest", attempt_id="p2")

    async def simulate():
        app._loop = asyncio.get_running_loop()
        checking = asyncio.Event()
        app._manipulation_service = SimpleNamespace(
            has_fresh_safety_observation=False,
            require_fresh_safety_observation=checking.set,
        )

        def stopped():
            app._spatial_task_owners.clear()
            owner.set_agent_busy(False)

        app._spatial_intent.ar_spatial_stop = lambda *_: app._loop.call_soon_threadsafe(stopped)
        app._spatial_intent.ar_spatial_quiescent = lambda: True
        app._on_spatial_intent_request(first, "a")
        app._on_spatial_intent_request(latest, "a")
        await asyncio.wait_for(checking.wait(), timeout=2)
        assert len(admitted) == 1
        app._safety.stopped = True
        app._manipulation_service.has_fresh_safety_observation = True
        assert not app._spatial_replacement_ready("a", advisory=False)
        assert app._spatial_replacement_ready("a", advisory=True)
        app._safety.stopped = False
        await asyncio.wait_for(app._spatial_replacement_workers["a"], timeout=2)

    asyncio.run(simulate())

    assert [staged["attempt_id"] for staged, _ in admitted] == ["p1", "p2"]
