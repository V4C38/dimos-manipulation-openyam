"""Admission and presentation races that must never create a second physical task."""

from dataclasses import replace
import threading

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openyam_coordinator_agentic.manipulation_intent import (
    HeldObject,
    IntentLedger,
    PublicationNotStarted,
    StagedTarget,
    rigid_matrix,
)


def target(revision=1):
    pose = np.eye(4)
    pose[:3, 3] = [0.2, -0.1, 0.4]
    return StagedTarget(
        "cup", 1, revision, "actor", "map", "odom", pose, np.eye(4), (0.05, 0.06, 0.1)
    )


def admit(ledger, staged=None, **kwargs):
    return ledger.admit(
        staged or target(),
        actor_session="actor",
        group_id="manipulator",
        control_epoch="control",
        shared_frame_id="map",
        odom_reference_id="odom",
        native_from_shared=np.eye(4),
        observation_revision=1,
        reserve=kwargs.pop("reserve", lambda _: None),
        publish=kwargs.pop("publish", lambda _: None),
        **kwargs,
    )


def test_duplicate_revision_returns_same_task_after_terminal_and_new_staging():
    ledger = IntentLedger()
    published = []
    first = admit(ledger, publish=published.append)
    ledger.finish(first.task_id, "completed")
    second = admit(ledger, target(2), publish=published.append)
    duplicate = admit(ledger, publish=published.append)
    assert first == duplicate
    assert second.task_id != first.task_id
    assert len(published) == 2


def test_parallel_place_consumes_one_target():
    ledger = IntentLedger()
    published = []
    results = []
    threads = [
        threading.Thread(target=lambda: results.append(admit(ledger, publish=published.append)))
        for _ in range(12)
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert len({result.task_id for result in results}) == 1
    assert len(published) == 1


def test_repeated_executing_phase_keeps_revision_and_checks_terminal():
    ledger = IntentLedger()
    task = admit(ledger)
    executing = ledger.progress(task.task_id, "executing")
    assert executing is not None
    assert ledger.progress(task.task_id, "executing") is None
    assert ledger.snapshot() == (executing,)
    ledger.finish(task.task_id, "completed")
    with pytest.raises(RuntimeError, match="terminal"):
        ledger.progress(task.task_id, "executing")


def test_publication_compensates_reservation_without_reusing_revision():
    ledger = IntentLedger()
    retired = []

    def failed(_):
        raise PublicationNotStarted("not queued")

    first = admit(ledger, publish=failed, compensate=lambda i: retired.append(i.task_id))
    assert retired == [first.task_id]
    assert ledger.snapshot()[0].outcome == "failed"
    assert admit(ledger).task_id == first.task_id
    assert admit(ledger, target(2)).status == "accepted"


def test_uncertain_delivery_does_not_block_new_task_admission():
    ledger = IntentLedger()

    def uncertain(_):
        raise TimeoutError("delivery may have occurred")

    first = admit(ledger, publish=uncertain)
    assert ledger.snapshot()[0].uncertain
    other = replace(target(2), object_id="bowl")
    second = admit(ledger, other)
    assert second.status == "accepted"
    assert second.task_id != first.task_id


def test_duplicate_cannot_cross_actor_identity():
    ledger = IntentLedger()
    admit(ledger)
    foreign = replace(target(), actor_session="foreign")
    result = ledger.admit(
        foreign,
        actor_session="foreign",
        group_id="manipulator",
        control_epoch="control",
        shared_frame_id="map",
        odom_reference_id="odom",
        native_from_shared=np.eye(4),
        observation_revision=1,
        reserve=lambda _: None,
        publish=lambda _: None,
    )
    assert result.status == "rejected"
    assert result.task_id is None


def test_full_pose_payload_composition_and_frozen_intent():
    ledger = IntentLedger()
    staged = target()
    accepted = admit(ledger, staged)
    intent = ledger.resolve(accepted.task_id)
    measured = np.eye(4)
    measured[:3, :3] = Rotation.from_euler("xyz", [0.2, 0.4, -0.3]).as_matrix()
    measured[:3, 3] = [0.1, 0.2, 0.3]
    held = HeldObject.after_closure(intent, measured, 1)
    tcp_goal = np.asarray(held.placement_tcp(intent))
    assert np.allclose(tcp_goal @ held.tcp_from_object, intent.native_destination)
    assert not np.allclose(tcp_goal[:3, :3], np.eye(3))
    # Caller-owned arrays have been copied, not retained by reference.
    assert isinstance(intent.native_destination, tuple)
    with pytest.raises(ValueError, match="scaling"):
        rigid_matrix(np.diag([2, 2, 2, 1]))



def test_arrival_advances_progress_once_per_native_operation():
    ledger = IntentLedger()
    accepted = admit(ledger)
    task_id = accepted.task_id
    assert task_id is not None
    first = ledger.progress(task_id, "executing", arrived_operation_id="operation-1")
    assert first is not None and first.arrived_operation_id == "operation-1"
    assert ledger.progress(task_id, "executing", arrived_operation_id="operation-1") is None
    second = ledger.progress(task_id, "executing", arrived_operation_id="operation-2")
    assert second is not None
    assert second.revision == first.revision + 1
    assert second.phase == "executing" and second.arrived_operation_id == "operation-2"


def test_release_acknowledged_after_retirement_preserves_cancelled_outcome():
    ledger = IntentLedger()
    task = admit(ledger).task_id
    cancelled = ledger.finish(task, "cancelled", "Reset took ownership", uncertain=True)

    updated = ledger.finish(task, "completed", object_release_verified=True)
    repeated = ledger.finish(task, "failed", object_release_verified=False)

    assert updated == repeated
    assert updated.revision == cancelled.revision + 1
    assert updated.outcome == "cancelled"
    assert updated.reason == "Reset took ownership"
    assert updated.uncertain
    assert updated.object_release_verified is True
    assert updated.arm_recovery_verified is None
