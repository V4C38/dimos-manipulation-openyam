"""Admission crosses the live module's agent/native reservation and stream ports."""

from dataclasses import replace
import json
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from dimos.ar.manipulation.task import TaskTermination
from openyam_coordinator_agentic.intent_module import ManipulationIntentModule
from openyam_coordinator_agentic.manipulation_intent import HeldObject, PublicationNotStarted
from openyam_coordinator_agentic.outcomes import WorkflowOutcome


@pytest.fixture
def intent_module(monkeypatch):
    module = ManipulationIntentModule()
    module._task_runtime = SimpleNamespace(
        ar_task_reserve=Mock(), ar_task_retire=Mock(),
        ar_reconcile_empty_payload=Mock(return_value=False),
    )
    module._task_agent = SimpleNamespace(ar_agent_reserve_task=Mock(), ar_agent_release_task=Mock())
    module._spatial_presenter = SimpleNamespace(ar_publish_spatial_task=Mock())
    published = []
    monkeypatch.setattr(module.human_input, "publish", published.append)
    try:
        yield module, published
    finally:
        module.stop()


def _admission():
    matrix = np.eye(4).tolist()
    staged = dict(
        object_id="observed-a",
        observation_revision=1,
        target_revision=1,
        actor_session="xr-a",
        shared_frame_id="map",
        odom_reference_id="odom",
        object_pose=matrix,
        observed_box_pose=matrix,
        box_size=[0.1, 0.2, 0.3],
    )
    admission = dict(
        actor_session="xr-a",
        group_id="arm",
        control_epoch="epoch",
        shared_frame_id="map",
        odom_reference_id="odom",
        native_from_shared=matrix,
        observation_revision=1,
    )
    return staged, admission


def test_actual_intent_rpc_reserves_once_and_publishes_only_immutable_reference(intent_module):
    module, published = intent_module
    staged, admission = _admission()
    accepted = module.ar_spatial_admit(staged, admission)
    repeated = module.ar_spatial_admit(staged, admission)
    assert repeated == accepted
    assert accepted["status"] == "accepted"
    assert [json.loads(value) for value in published] == [
        {"type": "spatial_task", "task_id": accepted["task_id"]}
    ]
    module._task_agent.ar_agent_reserve_task.assert_called_once_with(accepted["task_id"])
    module._task_runtime.ar_task_reserve.assert_called_once()
    context = module._task_runtime.ar_task_reserve.call_args.args[0]
    assert context.task_id == accepted["task_id"]
    assert context.actor_session == "xr-a"
    # Mutation of caller-owned data cannot rewrite the submitted destination.
    staged["object_pose"][0][3] = 99
    assert module.ledger.resolve(accepted["task_id"]).native_destination[0][3] == 0


def test_native_reset_open_retires_late_attachment_updates(intent_module):
    module, _ = intent_module
    task = module.ar_spatial_admit(*_admission())["task_id"]
    held = HeldObject.after_closure(module.ledger.resolve(task), np.eye(4), 1)
    module.ar_record_held_object(task, held)
    assert module.ar_reset_held_object()[0] == held

    module.ar_confirm_reset_open(time.monotonic())
    module.ar_record_held_object(task, held)

    assert module.ar_reset_held_object()[0] is None


def test_retired_operation_cannot_replace_attachment_recorded_by_successor(intent_module):
    module, _ = intent_module
    staged, admission = _admission()
    retired = module.ar_spatial_admit(staged, admission)["task_id"]
    module.ar_spatial_stop("stop", "xr-a")
    successor = module.ar_spatial_admit({**staged, "target_revision": 2}, admission)["task_id"]
    current = HeldObject.after_closure(module.ledger.resolve(successor), np.eye(4), 2)
    delayed = HeldObject.after_closure(module.ledger.resolve(retired), np.eye(4), 1)

    module.ar_record_held_object(successor, current)
    module.ar_record_held_object(retired, delayed)

    assert module.ar_reset_held_object()[0] == current


def test_admitted_preview_uses_exact_plan_without_blocking_on_presentation(intent_module):
    module, _ = intent_module
    task = module.ar_spatial_admit(*_admission())["task_id"]
    entered = threading.Event()
    release = threading.Event()
    sent = threading.Event()

    def context(actor_session):
        entered.set()
        assert release.wait(2)
        return {
            "connection_id": "connection", "bulk_epoch": "bulk",
            "active_localized_xr": True, "complete_bulk": True,
        }

    def present(*args):
        sent.set()

    module._spatial_presenter.ar_spatial_actor_context = context
    present_mock = Mock(side_effect=present)
    module._spatial_presenter.ar_present_motion_preview = present_mock
    plan = {"plan_id": "retained", "scene_revision": 17, "attachment_revision": 3,
            "model_signature": "model", "trajectory": [{"time": 0}, {"time": 8.2}]}

    try:
        module.ar_present_retained_plan(task, "operation", plan)
        assert entered.wait(1)
        assert not sent.is_set()
        module.ar_record_retained_arrival(task, "operation")
        status = module.ledger.snapshot()[0]
        assert status.phase == "executing" and status.arrived_operation_id == "operation"
    finally:
        release.set()
    assert sent.wait(1)
    identity, sent_plan, duration = present_mock.call_args.args
    assert identity["operation_id"] == "operation"
    assert (identity["scene_revision"], identity["attachment_revision"], identity["model_signature"]) == (
        17, 3, "model",
    )
    assert sent_plan == plan and duration == 8.2


@pytest.mark.parametrize("expired", [False, True])
def test_heartbeat_retires_the_task_and_releases_agent_slot(intent_module, expired):
    from dataclasses import replace

    module, _ = intent_module
    staged, admission = _admission()
    task_id = module.ar_spatial_admit(staged, admission)["task_id"]
    gateway = module._gateways[task_id]
    module._task_runtime.ar_task_heartbeat = Mock(return_value=False)
    if expired:
        gateway.context = replace(gateway.context, deadline=time.monotonic() - 1)

    module.ar_spatial_heartbeat("xr-a", "epoch", time.monotonic() + 5)

    progress = module.ledger.snapshot()[0]
    assert progress.outcome == "cancelled"
    assert not progress.uncertain
    assert module.ar_spatial_quiescent()
    module._task_runtime.ar_task_retire.assert_called_once_with(gateway.context)
    module._task_agent.ar_agent_release_task.assert_called_once_with(task_id)


def test_late_grip_evidence_does_not_reopen_a_cancelled_native_task(intent_module):
    module, _ = intent_module
    task_id = module.ar_spatial_admit(*_admission())["task_id"]
    intent = module.ledger.resolve(task_id)
    module.ar_spatial_stop("stop", "xr-a")

    module.ar_record_held_object(task_id, HeldObject.after_closure(intent, np.eye(4), 1))

    progress = module.ledger.snapshot()[0]
    assert progress.outcome == "cancelled" and not progress.uncertain
    assert module.ar_spatial_snapshot()["held_object"]["state"] == "uncertain"


@pytest.mark.parametrize(("held", "empty"), [(False, False), (True, False), (True, True)])
def test_confirmed_native_resume_resolves_motion_independently_of_payload(intent_module, held, empty):
    module, _ = intent_module
    staged, admission = _admission()
    task_id = module.ar_spatial_admit(staged, admission)["task_id"]
    module._gateways[task_id].retire()
    module.ledger.finish(task_id, "failed", "Effect status unknown", uncertain=True)
    if held:
        intent = module.ledger.resolve(task_id)
        module._held = replace(HeldObject.after_closure(intent, np.eye(4), 1), state="uncertain")
    module._task_runtime.ar_reconcile_empty_payload.return_value = empty

    module.ar_spatial_resolve_stopped_motion()

    assert not module.ledger.snapshot()[0].uncertain
    if held and not empty:
        assert module._held is not None
    else:
        assert module._held is None
        next_task = module.ar_spatial_admit({**staged, "target_revision": 2}, admission)
        assert next_task["status"] == "accepted"


def test_resume_revisits_uncertain_payload_when_fresh_empty_feedback_arrives(intent_module):
    module, _ = intent_module
    staged, admission = _admission()
    task_id = module.ar_spatial_admit(staged, admission)["task_id"]
    module._gateways[task_id].retire()
    module.ledger.finish(task_id, "failed", "Effect status unknown", uncertain=True)
    intent = module.ledger.resolve(task_id)
    module._held = replace(HeldObject.after_closure(intent, np.eye(4), 1), state="uncertain")
    module._task_runtime.ar_reconcile_empty_payload.side_effect = [False, True]

    module.ar_spatial_resolve_stopped_motion()

    deadline = time.monotonic() + 1
    while module._held is not None and time.monotonic() < deadline:
        time.sleep(.01)
    assert not module.ledger.snapshot()[0].uncertain and module._held is None
    assert module._task_runtime.ar_reconcile_empty_payload.call_count == 2


@pytest.mark.parametrize(
    "mode", ["resting", "ambiguous", "initial_ambiguity", "missing", "airborne", "native_reject"]
)
def test_reset_scan_reconciles_only_corroborated_resting_payload(intent_module, mode):
    module, _ = intent_module
    staged, admission = _admission()
    task_id = module.ar_spatial_admit(
        {**staged, "label": "apple", "unique_label_observation": mode != "initial_ambiguity"},
        admission,
    )["task_id"]
    module._gateways[task_id].retire()
    module.ledger.finish(task_id, "cancelled", "Controlled stop")
    intent = module.ledger.resolve(task_id)
    module._held = replace(HeldObject.after_closure(intent, np.eye(4), 1), state="uncertain")
    module._task_runtime.ar_reconcile_empty_payload.return_value = mode != "native_reject"
    row = {
        "object_id": "fresh-apple", "state": "observed", "frame_id": "world",
        "label": "apple", "timestamp": time.time(), "size": intent.box_size,
        "position": (0.30, 0.10, 0.0),
    }
    if mode == "missing":
        del row["timestamp"]
    elif mode == "airborne":
        row["position"] = (0.30, 0.10, 0.15)
    objects = [row] if mode != "ambiguous" else [row, {**row, "object_id": "other"}]

    module.ar_spatial_reconcile_reset_scan(staged["object_id"], 1, objects)

    assert (module._held is None) is (mode == "resting")
    if mode in {"resting", "native_reject"}:
        group, identifier, revision, evidence = (
            module._task_runtime.ar_reconcile_empty_payload.call_args.args
        )
        assert (group, identifier, revision) == ("arm", staged["object_id"], 1)
        assert evidence["position"] == (0.30, 0.10, 0.0)
        assert evidence["timestamp"] == row["timestamp"]
    else:
        module._task_runtime.ar_reconcile_empty_payload.assert_not_called()


def test_actual_failed_publication_releases_agent_and_native_but_does_not_reconsume(
    intent_module,
    monkeypatch,
):
    module, published = intent_module

    def fail(value):
        raise PublicationNotStarted("stream not connected; no input delivered")

    monkeypatch.setattr(module.human_input, "publish", fail)
    staged, admission = _admission()
    accepted = module.ar_spatial_admit(staged, admission)
    assert accepted["status"] == "accepted"
    task_id = accepted["task_id"]
    module._task_agent.ar_agent_release_task.assert_called_once_with(task_id)
    module._task_runtime.ar_task_retire.assert_called_once()
    assert module.ar_spatial_admit(staged, admission) == accepted
    assert module.ledger.snapshot()[0].outcome == "failed"
    assert published == []
    module._task_runtime.ar_task_reserve.assert_called_once()


def test_ambiguous_stream_failure_keeps_replay_and_new_task_retires_old_reservation(
    intent_module,
    monkeypatch,
):
    module, published = intent_module

    def uncertain(value):
        published.append(value)
        raise RuntimeError("delivery acknowledgement lost")

    monkeypatch.setattr(module.human_input, "publish", uncertain)
    staged, admission = _admission()
    accepted = module.ar_spatial_admit(staged, admission)
    module._task_agent.ar_agent_release_task.assert_not_called()
    module._task_runtime.ar_task_retire.assert_not_called()
    assert module.ar_spatial_admit(staged, admission) == accepted
    assert len(published) == 1
    state = module.ledger.snapshot()[0]
    assert state.outcome == "delivery_uncertain" and state.uncertain
    staged["target_revision"] = 2
    assert module.ar_spatial_admit(staged, admission)["status"] == "accepted"
    module._task_runtime.ar_task_retire.assert_called_once()

def test_manual_execute_dispatches_the_fenced_workflow_once_without_agent_input(intent_module):
    module, published = intent_module
    finished = threading.Event()
    module._task_runtime.ar_task_retire.side_effect = lambda context: finished.set()
    run = Mock(return_value=(WorkflowOutcome.ok("Placed"), None))
    module._task_workflow = SimpleNamespace(run_accepted_intent=run)
    staged, admission = _admission()
    admission["mode"] = "manual"

    accepted = module.ar_spatial_admit(staged, admission)
    assert accepted["status"] == "accepted"
    assert finished.wait(2)
    assert module.ar_spatial_admit(staged, admission) == accepted
    run.assert_called_once()
    intent, context, held = run.call_args.args
    assert held is None
    assert intent.task_id == context.task_id == accepted["task_id"]
    assert module.ar_spatial_admission_status("epoch", "observed-a", 1)["outcome"] == "completed"
    module._task_runtime.ar_task_reserve.assert_called_once()
    module._task_agent.ar_agent_reserve_task.assert_not_called()
    assert published == []


def test_failed_task_requests_native_recovery_and_keeps_verified_release(intent_module):
    module, _ = intent_module
    task = module.ar_spatial_admit(*_admission())["task_id"]
    outcome = WorkflowOutcome.fail("RESET_FAILED", "Object released. Reset incomplete.")
    outcome.metadata.update(object_release_verified=True, placement_verified=True,
                            arm_recovery_verified=False,
                            resting_observation={"object_id": "observed-a", "observation_revision": 7})
    module._task_workflow = SimpleNamespace(run_accepted_intent=Mock(return_value=(outcome, None)))

    module.execute_manipulation_task(task)

    module._task_runtime.ar_task_retire.assert_called_once_with(
        module._gateways[task].context, TaskTermination.FAILED,
    )
    progress = module.ledger.snapshot()[0]
    assert progress.outcome == "failed"
    assert progress.object_release_verified and progress.placement_verified
    assert progress.arm_recovery_verified is False
    assert progress.resting_observation == {"object_id": "observed-a", "observation_revision": 7}


def test_agent_displacement_checks_the_selected_instance_without_reserving_motion(intent_module):
    module, published = intent_module
    source = {
        "object_id": "observed-a", "label": "cup", "state": "observed", "revision": 8,
        "position": [.1, -.3, .04], "quaternion_xyzw": [0, 0, 0, 1],
        "size": [.05, .06, .08], "frame_id": "world",
    }
    candidate = np.eye(4)
    candidate[:3, 3] = [.18, -.3, .04]
    observations = Mock(return_value=[source, dict(source, object_id="observed-b")])
    module._placement_observations = SimpleNamespace(get_objects=observations)
    preview = Mock(return_value={
        "status": "rejected", "reason": "Distance is outside the workbench",
        "closest_feasible": {"destination": candidate.tolist()},
    })
    module._task_workflow = SimpleNamespace(preview_displacement=preview)

    result = module.preview_object_displacement("observed-a", .10, 0, (.09, .11))

    assert result.metadata["error_code"] == "INFEASIBLE_PLACEMENT"
    assert result.metadata["closest_feasible_m"] == [.18, -.3, .04]
    object_id, revision, group, pose, request, size, label = preview.call_args.args
    assert (object_id, revision, group, size, label) == (
        "observed-a", 8, "manipulator", (.05, .06, .08), "cup",
    )
    assert np.asarray(pose)[:3, 3] == pytest.approx(source["position"])
    assert request.range_m == (.09, .11)
    assert not published
    module._task_runtime.ar_task_reserve.assert_not_called()

    observations.return_value = [source, source]
    result = module.preview_object_displacement("observed-a", .10)
    assert result.metadata["error_code"] == "PLACEMENT_PREVIEW_FAILED"
    assert preview.call_count == 1


def test_agent_displacement_receipt_binds_offset_to_source_revision_and_box_basis(intent_module):
    module, _ = intent_module
    source = {
        "object_id": "observed-a", "label": "cup", "state": "observed", "revision": 8,
        "position": [.1, -.3, .04],
        "quaternion_xyzw": [0, 0, np.sqrt(.5), np.sqrt(.5)],
        "size": [.05, .06, .08], "frame_id": "world",
    }
    module._placement_observations = SimpleNamespace(get_objects=Mock(return_value=[source]))
    candidate = np.eye(4)
    candidate[:3, 3] = [.2, -.3, .04]
    preview = Mock(return_value={
        "status": "previewed", "destination": candidate.tolist(), "duration": 5.2, "speed_scale": .75,
    })
    module._task_workflow = SimpleNamespace(preview_displacement=preview)

    stale = module.preview_object_displacement("observed-a", .10, observation_revision=7)
    assert stale.metadata["success"] is False
    preview.assert_not_called()

    result = module.preview_object_displacement("observed-a", .10, observation_revision=8)
    assert result.metadata["success"] is True
    assert result.metadata["object_id"] == "observed-a"
    assert result.metadata["observation_revision"] == 8
    assert result.metadata["object_offset_m"] == pytest.approx([0, -.10, 0])
    assert result.metadata["workbench_offset_m"] == pytest.approx([.10, 0, 0])
    assert result.metadata["speed_scale"] == .75
    module._task_runtime.ar_task_reserve.assert_not_called()

    bounded = module.preview_object_displacement(
        "observed-a", .10, observation_revision=8,
        placement_bounds=((.49, .49, .03), (.51, .51, .05)),
        localized_source_position=(.5, .6, .04),
        localized_source_orientation=(0, 0, 0, 1),
    )
    assert bounded.metadata["success"] is True
    region = preview.call_args.args[4].region
    assert region.contains(candidate.tolist())
    assert not region.contains(preview.call_args.args[3])

    module._placement_observations.get_objects.side_effect = [[source], [dict(source, revision=9)]]
    changed = module.preview_object_displacement("observed-a", .10, observation_revision=8)
    assert changed.metadata["success"] is False
    assert "changed during displacement preview" in changed.message
    assert "destination_m" not in changed.metadata
