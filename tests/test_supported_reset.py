"""Routine WebXR Reset opens at verified support before any home motion."""

import threading
from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from openyam_coordinator_agentic.manipulation_intent import HeldObject, rigid_matrix
from openyam_coordinator_agentic.outcomes import WorkflowOutcome
from openyam_coordinator_agentic.placement_preview import released_box
from openyam_coordinator_agentic.task_workflow import (
    TaskBoundPickAndPlaceModule,
    pose_matrix,
    reset_support_targets,
)
from openyam_coordinator_agentic.workspace_geometry import WorkspaceBoxConfig


def bench():
    return WorkspaceBoxConfig(
        name="bench", center_m=(0., 0., -0.02), size_m=(0.5, 0.6, 0.04),
        quaternion_xyzw=(0., 0., 0., 1.),
    )


def test_reset_candidates_start_at_nearest_in_bounds_and_preserve_box_rotation():
    carried = np.eye(4)
    carried[:3, 3] = [.4, .11, .13]
    bounds = (.12, .06, .08)

    targets = reset_support_targets(carried, bounds, bench(), .018, .01)

    assert targets[0][:3, 3] == pytest.approx((.18, .11, .06))
    assert np.allclose(carried[:3, :3], targets[0][:3, :3])
    distances = [np.linalg.norm(t[:2, 3] - carried[:2, 3]) for t in targets]
    assert distances == sorted(distances)


@pytest.mark.parametrize("case", ["supported", "no_support", "missed", "failed_open"])
def test_uncertain_attachment_uses_measured_support_before_opening(case):
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        support_plane_z_m=-.020, planning_frame="world", pregrasp_offset=.06,
        grasp_verification=SimpleNamespace(closed_position=0, settle_tolerance=.005),
    )
    engine._task_runtime = object()
    engine._reset_jaw_evidence = Mock(return_value=.624)
    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.06, .06, .044), 2, state="uncertain")
    reached = PoseStamped(frame_id="world", position=[-.034, -.365, .056])
    source = np.eye(4)
    source[2, 3] = .02765
    engine._fresh_group_pose = Mock(return_value=reached)
    engine._scene = SimpleNamespace(clear_support_locations=Mock(
        return_value=[] if case == "no_support" else [0, 1],
    ))
    actions = Mock()
    engine._attach_payload = actions.attach
    engine._servo = actions.move
    engine._release_at_placement = actions.open
    engine._retreat_after_release = actions.retreat
    actions.move.return_value = None
    actions.open.return_value = (
        WorkflowOutcome.fail("GRIPPER_OPEN_FAILED", "Open failed") if case == "failed_open" else None
    )
    actions.retreat.return_value = None
    runtime = Mock()
    runtime.ar_task_read.return_value = SimpleNamespace(deadline=float("inf"))
    runtime.ar_task_command = actions.native
    actions.native.return_value = {"status": "completed"}
    engine._task_runtime = runtime

    def measured(place, group, attachment):
        outcome = pose_matrix(place)
        if case == "missed":
            outcome[2, 3] += .02
        return place, outcome, None

    engine._measure_release_pose = measured
    context = SimpleNamespace(group_id="arm")
    recovery_bench = bench().model_copy(update={"center_m": (0., -.2, -.04)})
    outcome, obstacle = engine.prepare_supported_reset(
        context, held, recovery_bench, rigid_matrix(source),
    )

    assert outcome.success is (case == "supported")
    if case == "no_support":
        actions.move.assert_not_called()
    if case in {"no_support", "missed"}:
        actions.open.assert_not_called()
    if case == "supported":
        assert obstacle == "placed:apple"
        assert [event[0] for event in actions.mock_calls] == [
            "attach", "move", "open", "native", "retreat",
        ]
        placed = actions.native.call_args.args[2]["obstacle"]
        assert placed.pose.z == pytest.approx(.02965)
    else:
        actions.native.assert_not_called()
        actions.retreat.assert_not_called()


def test_fresh_open_jaws_reconcile_an_uncertain_attachment_without_motion():
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(grasp_verification=SimpleNamespace(
        closed_position=0, settle_tolerance=.005,
    ))
    engine._reset_jaw_evidence = Mock(return_value=.99)
    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.06, .06, .06), 2, state="uncertain")
    engine._set_down_for_reset = Mock()
    engine._open_for_reset = Mock()
    runtime = Mock()
    context = SimpleNamespace(group_id="arm", deadline=float("inf"))
    runtime.ar_task_read.return_value = context
    runtime.ar_task_command.return_value = {"status": "completed"}
    engine._task_runtime = runtime

    assert engine.prepare_supported_reset(context, held, bench(), None)[0].success

    assert runtime.ar_task_command.call_args == call(context, "set_payload", {"payload": None})
    engine._open_for_reset.assert_not_called()
    engine._set_down_for_reset.assert_not_called()


def test_released_obstacle_is_kept_through_reset_until_camera_corroboration(monkeypatch):
    from pathlib import Path

    monkeypatch.setenv(
        "OPENYAM_WORKSPACE_CONFIG",
        str(Path(__file__).resolve().parents[1] / "docs/workspace/openyam_bench.json"),
    )
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationModule

    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.06, .06, .06), 2)
    runtime = Mock()
    runtime.lock = threading.RLock()
    runtime.operation.id = runtime.session.token = runtime.following_tail = None
    runtime._pending_native = runtime._return_thread = None
    runtime.tasks.current = None
    runtime.planning.locked.return_value = False
    attachment = Mock()
    attachment.ar_spatial_quiescent.return_value = True
    attachment.ar_reset_held_object.side_effect = [(held, None), (None, None)]
    prepare = Mock(side_effect=[
        (WorkflowOutcome.ok("Set down"), "placed:apple"),
        (WorkflowOutcome.ok("Jaws clear"), None),
    ])
    world_monitor = Mock()
    world_monitor.world.get_obstacles.return_value = [
        released_box("apple", held.box_size, "world", np.eye(4)),
    ]
    evidence = Mock()
    evidence.corroborate_released_footprints.side_effect = [[], ["placed:apple"], ["placed:apple"]]
    owner = SimpleNamespace(
        config=SimpleNamespace(obstacles=[bench()]),
        _runtime=runtime,
        _adapter=SimpleNamespace(payload=None),
        _world_monitor=world_monitor,
        _reset_workflow=SimpleNamespace(prepare_supported_reset=prepare),
        _reset_attachment=attachment,
        _released_footprint_evidence=evidence,
        require_reset_release=Mock(),
    )
    method = ARCheckedManipulationModule.prepare_routine_zero
    first_zero = Mock(side_effect=ValueError("Could not reach Reset"))
    with pytest.raises(ValueError, match="Could not reach Reset"):
        method(owner, "operator", "arm", "epoch", first_zero)
    owner._world_monitor.remove_obstacle.assert_not_called()
    attachment.ar_record_reset_release.assert_called_once_with(held)

    done = method(owner, "operator", "arm", "epoch", lambda: {"status": "completed"})

    assert done["status"] == "completed"
    owner._world_monitor.remove_obstacle.assert_not_called()

    reconcile = ARCheckedManipulationModule.ar_reconcile_released_scene
    reconcile(owner)
    owner._world_monitor.remove_obstacle.assert_not_called()
    runtime.operation.id = "competing-motion"
    reconcile(owner)
    owner._world_monitor.remove_obstacle.assert_not_called()
    runtime.operation.id = None
    reconcile(owner)
    owner._world_monitor.remove_obstacle.assert_called_once_with("placed:apple")
