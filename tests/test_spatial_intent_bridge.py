"""Exercise AR actor fencing, durable Place admission and native dependency discovery."""

from dataclasses import asdict, replace
import json
import time
from types import SimpleNamespace

import numpy as np

from dimos.ar.replication.interaction import InteractionCoordinator, InteractionRequest
from dimos.ar.replication.spatial_intent import SpatialIntentBridge
from dimos.ar.replication.spatial_objects import MotionPreviewReceiptRequest, SpatialIntentRequest


def bridge():
    owner = InteractionCoordinator(clock=lambda: 100.0)
    owner.connect("a")
    owner.connect("b")
    app = SpatialIntentBridge()
    app._initialize_spatial_intents()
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
    app._interaction_controller = SimpleNamespace(state=owner)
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
        "position": [0, 0, 1],
        "orientation": [0, 0, 0, 1],
        "size": [0.1, 0.1, 0.2],
    }
    return app, owner, sent, admitted, receipts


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
        [[0, 0, 0]],
    )
    assert published[0]["objects"][0]["position"] == [11, 22, 33]
    assert published[0]["points"] == [[10, 20, 30]]
    assert published[0]["shared_frame_id"] == "map"
    assert app._native_spatial_objects[0]["position"] == [1, 2, 3]


def test_spatial_progress_schedules_busy_union_on_event_loop():
    app, owner, _, _, _ = bridge()
    callbacks, published = [], []
    app._loop = SimpleNamespace(call_soon_threadsafe=callbacks.append)
    app._schedule_spatial = lambda body, actor=None: published.append(body)
    app._broadcast_interaction = lambda: None
    app._agent_service = SimpleNamespace(idle=True)
    app.ar_publish_spatial_task({"tasks": [{"task_id": "task", "outcome": None}]})
    assert not owner.agent_busy
    callbacks.pop()()
    assert owner.agent_busy
    # An agent idle transition between legs cannot release the macro reservation.
    app._update_spatial_agent_busy()
    assert owner.agent_busy
    app.ar_publish_spatial_task(
        {"tasks": [{"task_id": "task", "outcome": "cancelled", "uncertain": True}]}
    )
    callbacks.pop()()
    assert owner.agent_busy
    app.ar_publish_spatial_task(
        {"tasks": [{"task_id": "task", "outcome": "done", "uncertain": False}]}
    )
    app._agent_service.idle = False
    callbacks.pop()()
    assert owner.agent_busy
    app._agent_service.idle = True
    app._update_spatial_agent_busy()
    assert not owner.agent_busy
    assert [item["type"] for item in published] == ["spatial_task"] * 3
