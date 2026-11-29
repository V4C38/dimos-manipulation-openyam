"""Admission and presentation races that must never create a second physical task."""

from dataclasses import replace
import threading

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openyam_coordinator_agentic.manipulation_intent import (
    ExactPlanPreview,
    HeldObject,
    IntentLedger,
    PreviewIdentity,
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


def test_uncertain_delivery_keeps_robot_occupied():
    ledger = IntentLedger()

    def uncertain(_):
        raise TimeoutError("delivery may have occurred")

    first = admit(ledger, publish=uncertain)
    assert ledger.snapshot()[0].uncertain
    other = replace(target(2), object_id="bowl")
    assert admit(ledger, other).task_id == first.task_id
    assert admit(ledger, other).status == "busy"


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


def identity():
    return PreviewIdentity(
        "preview", "plan", "task", 4, 2, 8, 3, "model", "actor", "connection", "bulk"
    )


def test_receipt_requires_exact_actor_epoch_and_running_xr():
    preview = ExactPlanPreview(duration_s=0.01, timeout_s=0.5)
    key = identity()
    observed = []

    def publish(actual, trajectory, duration):
        flags = dict(
            completed=True, active_localized_xr=True, complete_bulk=True, frame_loop_running=True
        )
        observed.append(preview.receipt(replace(actual, connection_id="reconnected"), **flags))
        observed.append(preview.receipt(actual, **(flags | {"frame_loop_running": False})))
        observed.append(preview.receipt(actual, **(flags | {"complete_bulk": False})))
        observed.append(preview.receipt(actual, **flags))

    assert preview.present(key, [1, 2], publish, lambda: True)
    assert observed == [False, False, False, True]
    assert not preview.receipt(
        key, completed=True, active_localized_xr=True, complete_bulk=True, frame_loop_running=True
    )


def test_stop_during_preview_does_not_wait_for_deadline():
    preview = ExactPlanPreview(duration_s=0.01, timeout_s=0.5)
    assert not preview.present(
        identity(), [1], lambda *_: preview.cancel_task("task"), lambda: True
    )


def test_preview_deadline_expires_without_dispatch_or_late_receipt():
    preview = ExactPlanPreview(duration_s=0.001, timeout_s=0.01)
    key = identity()
    published = []
    assert not preview.present(key, [1, 2], lambda *args: published.append(args), lambda: True)
    assert len(published) == 1
    assert not preview.receipt(
        key,
        completed=True,
        active_localized_xr=True,
        complete_bulk=True,
        frame_loop_running=True,
    )
