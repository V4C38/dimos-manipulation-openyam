"""Admission crosses the live module's agent/native reservation and stream ports."""

import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from openyam_coordinator_agentic.intent_module import ManipulationIntentModule
from openyam_coordinator_agentic.manipulation_intent import PublicationNotStarted


@pytest.fixture
def intent_module(monkeypatch):
    module = ManipulationIntentModule()
    module._task_runtime = SimpleNamespace(ar_task_reserve=Mock(), ar_task_retire=Mock())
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


def test_ambiguous_stream_failure_keeps_reservations_and_same_consumed_task(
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
    assert module.ar_spatial_admit(staged, admission)["status"] == "busy"
