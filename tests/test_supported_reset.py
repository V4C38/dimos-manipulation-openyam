"""Routine WebXR Reset opens at verified support before any home motion."""

import threading
import time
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
    matrix_pose,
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


@pytest.mark.parametrize("contact", [None, "placed:apple"])
def test_native_commanded_reset_does_not_wait_for_retired_application(monkeypatch, contact):
    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationModule

    actions = Mock()
    runtime = actions.runtime
    runtime.fresh_gripper.side_effect = lambda _: (time.time(), 1.0)
    runtime.task_command.side_effect = [{"status": "completed"}, {"status": "absent"}, {"status": "completed"}]
    runtime.task_read.side_effect = [None, contact]
    actions.zero.return_value = {"status": "completed"}
    owner = SimpleNamespace(
        _runtime=runtime, _adapter=SimpleNamespace(payload=object()),
        _recover_open_pickup_contact=actions.pickup_contact, require_reset_release=actions.verify,
        _withdraw_commanded_reset_contact=actions.withdraw,
        _publish_commanded_reset_open=actions.publish,
        reset_recovery_ready=Mock(side_effect=AssertionError("retired application gate")),
    )

    assert ARCheckedManipulationModule.prepare_commanded_zero(
        owner, "operator", "arm", None, actions.zero, speed_scale=0.75,
    ) == {"status": "completed"}

    names = [entry[0] for entry in actions.mock_calls]
    assert names == [
        "runtime.reserve_task", "runtime.task_command", "runtime.task_read", "runtime.fresh_gripper",
        "publish",
        "runtime.task_command", "runtime.task_command", "pickup_contact", "runtime.task_read",
        *(["withdraw"] if contact else []),
        "runtime.retire_task", "zero", "verify",
    ]


@pytest.mark.parametrize("case", [
    "supported", "no_support", "missed", "rotated", "alternate_support", "alternate_occupied",
    "alternate_height", "blocked_exit", "failed_open", "blocked_route",
])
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
    engine._scene = SimpleNamespace(
        clear_support_locations=Mock(side_effect=[
            [] if case == "no_support" else [0, 1],
            [] if case in {"alternate_occupied", "blocked_route"} else [0],
        ]),
        placement_area_error=Mock(return_value=None), record_released_object=Mock(),
    )
    actions = Mock()
    engine._attach_payload = actions.attach
    engine._servo = actions.move
    engine._placement_preview = SimpleNamespace(ar_check_release_exit=actions.exit)
    engine._release_at_placement = actions.open
    def checked_exit(context, obstacle, target, _release, *, prepare, **_options):
        if case == "blocked_exit":
            raise ValueError("Joint limit prevents withdrawal")
        assert prepare
        actions.native(context, "prepare_payload_release", {"obstacle": obstacle})
        return target

    actions.exit.side_effect = checked_exit
    engine._retreat_after_release = actions.retreat
    actions.move.return_value = (
        WorkflowOutcome.fail("PLANNING_FAILED", "Collision post-validation rejected set-down")
        if case == "blocked_route" else None
    )
    actions.open.return_value = (
        WorkflowOutcome.fail("GRIPPER_OPEN_FAILED", "Open failed") if case == "failed_open" else None
    )
    actions.retreat.return_value = None
    runtime = Mock()
    runtime.ar_task_read.return_value = SimpleNamespace(deadline=float("inf"))
    runtime.ar_task_command = actions.native
    actions.native.return_value = {"status": "completed", "obstacle": "placed:apple"}
    engine._task_runtime = runtime

    def measured(place, group, attachment):
        outcome = pose_matrix(place)
        if case == "missed" or (case == "alternate_height" and actions.move.call_count == 1):
            outcome[2, 3] += .02
        alternate = case in {"alternate_support", "alternate_occupied"}
        if case == "rotated" or (alternate and actions.move.call_count == 1):
            diagonal = np.sqrt(.5)
            outcome[:2, :2] = [[diagonal, -diagonal], [diagonal, diagonal]]
        return matrix_pose(outcome, "world"), outcome, None

    engine._measure_release_pose = measured
    context = SimpleNamespace(group_id="arm", task_id="reset", task_generation=0)
    recovery_bench = bench().model_copy(update={"center_m": (0., -.2, -.04)})
    outcome, obstacle = engine.prepare_supported_reset(
        context, held, recovery_bench, rigid_matrix(source),
    )

    assert outcome.success is (case in {"supported", "alternate_support", "alternate_height"})
    if case == "no_support":
        actions.move.assert_not_called()
    if case == "alternate_occupied":
        actions.move.assert_called_once()
        assert outcome.message == "Alternate set-down support is no longer clear"
    if case == "blocked_route":
        actions.move.assert_called_once()
        assert outcome.error_code == "RESET_BLOCKED"
        assert "Collision post-validation rejected set-down" in outcome.message
    if case in {"no_support", "missed", "rotated", "alternate_occupied", "blocked_exit", "blocked_route"}:
        actions.open.assert_not_called()
    if case == "supported":
        assert obstacle == "placed:apple"
        assert [event[0] for event in actions.mock_calls] == [
            "attach", "move", "exit", "native", "open", "native", "retreat",
        ]
        placed = actions.native.call_args_list[0].args[2]["obstacle"]
        assert placed.pose.z == pytest.approx(.02965)
    elif case in {"alternate_support", "alternate_height"}:
        assert obstacle == "placed:apple"
        assert [event[0] for event in actions.mock_calls] == [
            "attach", "move", "move", "exit", "native", "open", "native", "retreat",
        ]
        first_goal = actions.move.call_args_list[0].args[1]
        second_start = actions.move.call_args_list[1].args[0]
        if case == "alternate_height":
            assert second_start.position.z == pytest.approx(first_goal.position.z + .02)
        else:
            assert second_start.position == first_goal.position
            assert not np.allclose(pose_matrix(second_start)[:2, :2], pose_matrix(first_goal)[:2, :2])
    else:
        if case == "failed_open":
            assert actions.native.call_args.args[1] == "prepare_payload_release"
        else:
            actions.native.assert_not_called()
        actions.retreat.assert_not_called()


def test_released_contact_recovery_checks_vertical_separation_after_tool_axis_is_blocked():
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(pregrasp_offset=.06)
    reached = PoseStamped(frame_id="world", position=[.1, -.3, .04])
    tool_exit = PoseStamped(frame_id="world", position=[.16, -.3, .04])
    upward = PoseStamped(frame_id="world", position=[.1, -.3, .1])
    engine._task_current = lambda: True
    engine._fresh_group_pose = Mock(return_value=reached)
    engine._offset_pose = Mock(return_value=tool_exit)
    engine._retreat_after_release = Mock(return_value=None)
    context = object()
    engine._manipulation = SimpleNamespace(read=Mock(return_value=False), context=context)
    check = Mock(side_effect=[ValueError("Tool-axis separation blocked"), upward])
    engine._placement_preview = SimpleNamespace(ar_check_release_exit=check)

    assert engine._recover_released_contact("arm", "placed:cup") is None
    assert check.call_count == 2
    assert check.call_args.args[2].position.to_list() == pytest.approx(upward.position.to_list())
    engine._retreat_after_release.assert_called_once_with(reached, upward, "arm", "placed:cup")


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
    context = SimpleNamespace(
        group_id="arm", task_id="reset", task_generation=0, deadline=float("inf"),
    )
    runtime.ar_task_read.side_effect = lambda _, action, _body: context if action == "task_context" else None
    runtime.ar_task_command.side_effect = [
        {"status": "absent"}, {"status": "completed"},
    ]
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
    from openyam_coordinator_agentic.dense_scene_registration import ReleasedFootprintEvidence

    held = HeldObject("apple", 1, rigid_matrix(np.eye(4)), (.06, .06, .06), 2)
    runtime = Mock()
    runtime.lock = threading.RLock()
    runtime.operation.id = runtime.session.token = runtime.following_tail = None
    runtime._pending_native = runtime._return_thread = runtime._retreat_contact = None
    runtime.tasks.current = None
    runtime.planning.locked.return_value = False
    attachment = Mock()
    attachment.ar_spatial_quiescent.return_value = True
    attachment.ar_reset_held_object.side_effect = [(held, None), (None, None)]
    prepare = Mock(side_effect=[
        (WorkflowOutcome.ok("Set down", object_release_verified=True), "placed:apple"),
        (WorkflowOutcome.ok("Jaws clear"), None),
    ])
    world_monitor = Mock()
    world_monitor.world.get_obstacles.return_value = [
        released_box("apple", held.box_size, "world", np.eye(4)),
    ]
    evidence = Mock()
    empty = ReleasedFootprintEvidence("placed:apple", None)
    evidence.corroborate_released_footprints.side_effect = [[], [empty], [empty]]
    owner = SimpleNamespace(
        config=SimpleNamespace(obstacles=[bench()]),
        _runtime=runtime,
        _adapter=SimpleNamespace(payload=None, scene_update_lock=threading.RLock()),
        _world_monitor=world_monitor,
        _reset_workflow=SimpleNamespace(prepare_supported_reset=prepare),
        _recover_open_pickup_contact=Mock(),
        _reset_attachment=attachment,
        reset_recovery_ready=attachment.ar_spatial_quiescent,
        _released_footprint_evidence=evidence,
        require_reset_release=Mock(),
    )
    method = ARCheckedManipulationModule.prepare_routine_zero
    first_zero = Mock(side_effect=ValueError("Could not reach Reset"))
    with pytest.raises(ValueError, match="Could not reach Reset"):
        method(owner, "operator", "arm", "epoch", first_zero, speed_scale=.4)
    owner._world_monitor.remove_obstacle.assert_not_called()
    attachment.ar_record_reset_release.assert_called_once_with(held)
    assert evidence.record_released_object.call_args.args[:3] == (
        "apple", (0.0, 0.0, 0.0), held.box_size,
    )

    done = method(owner, "operator", "arm", "epoch", lambda: {"status": "completed"}, speed_scale=.4)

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


@pytest.mark.parametrize("changed", [None, "scene", "arm", "ownership"])
@pytest.mark.parametrize("home_only", [False, True])
def test_checked_release_prepares_only_from_the_attained_snapshot(monkeypatch, changed, home_only):
    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from openyam_coordinator_agentic.blueprints import ar

    context = SimpleNamespace(group_id="arm", identity=("release", 1))
    pose = PoseStamped(frame_id="world")
    target = PoseStamped(frame_id="world", position=[0, 0, .06])
    obstacle = released_box("object", (.04, .05, .06), "world", np.eye(4))
    arm = [
        SimpleNamespace(joints=SimpleNamespace(name=["j1"], position=[angle]))
        for angle in (.25, .28 if changed == "arm" else .25)
    ]
    reset_target = SimpleNamespace(name=["j1"], position=[.6])
    ready_target = SimpleNamespace(name=["j1"], position=[.4])
    runtime = SimpleNamespace(
        zero=SimpleNamespace(target=Mock(return_value=reset_target)),
        lock=threading.RLock(),
        config=SimpleNamespace(default_speed_scale=.35),
        task_read=Mock(side_effect=[
            context, ValueError("Native task retired") if changed == "ownership" else context,
        ]),
        task_command=Mock(return_value={"status": "completed"}),
        fresh=Mock(side_effect=arm),
    )
    adapter = SimpleNamespace(
        scene_snapshot=Mock(side_effect=[b"original", b"changed" if changed == "scene" else b"original"]),
        _get_worker=Mock(),
    )
    owner = SimpleNamespace(
        _runtime=runtime, _adapter=adapter, config=SimpleNamespace(model=object()),
        _placement_rest=Mock(return_value=ready_target),
        _reset_release_speed=(context, .55),
    )
    def checked_plan(_worker, _model, feedback, *_args, retain, retain_return, return_speed_scale, rest, **_kwargs):
        assert return_speed_scale == (.55 if home_only else .35)
        assert rest is (reset_target if home_only else ready_target)
        retain_return(object(), feedback, b"unloaded")
        retain(object(), feedback, b"scoped")
        return target, None, None

    monkeypatch.setattr(ar, "plan_release_exit", checked_plan)

    def check():
        return ar.ARCheckedManipulationModule.ar_check_release_exit(
            owner, context, obstacle, target, pose, prepare=True, home_only=home_only,
        )

    if changed:
        with pytest.raises(ValueError):
            check()
        runtime.task_command.assert_not_called()
    else:
        assert check() is target
        assert owner._checked_rest.context is context
        assert owner._checked_rest.evidence[2] == b"unloaded"
        runtime.task_command.assert_called_once_with(
            context, "prepare_payload_release", {"obstacle": obstacle, "release_start": {"j1": .25}},
        )

        result = ar.ARCheckedManipulationModule.ar_task_command(
            owner, context, "plan_to_joints", {"joints": {"j1": .6 if home_only else .4}, "speed_scale": .55 if home_only else .35},
        )
        assert result["status"] == "completed"
        assert runtime.task_command.call_args.kwargs["checked_transit"]()[2] == b"unloaded"
        assert owner._checked_rest is None


def test_checked_withdrawal_is_single_use_and_bound_to_its_target(monkeypatch):
    from dataclasses import replace
    import time

    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from dimos.ar.manipulation.task import TaskContext
    from openyam_coordinator_agentic.blueprints.ar import (
        ARCheckedManipulationModule,
        CheckedWithdrawal,
    )

    owner = object.__new__(ARCheckedManipulationModule)
    owner._runtime = SimpleNamespace(lock=threading.RLock(), task_command=Mock())
    context = TaskContext("task", 7, "actor", "arm", "epoch", time.monotonic() + 5)
    pose = PoseStamped(frame_id="world", position=[0, 0, .06])
    body = {"obstacle": "placed:cup", "position": pose.position.to_list(),
            "orientation": pose.orientation.to_list()}
    evidence = object(), object(), b"scene"
    owner._checked_withdrawal = CheckedWithdrawal(context, "placed:cup", pose, evidence)

    owner.ar_task_command(replace(context, task_generation=8), "plan_retreat_after_release", body)
    assert owner._runtime.task_command.call_args.kwargs == {}

    owner.ar_task_command(context, "plan_retreat_after_release", body)
    assert owner._runtime.task_command.call_args.kwargs["checked_transit"]() is evidence
    assert owner._checked_withdrawal is None

    owner.ar_task_command(context, "plan_retreat_after_release", body)
    assert owner._runtime.task_command.call_args.kwargs == {}


def test_occupied_release_installs_observed_collision_box_before_retiring_proxy(monkeypatch):
    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationModule
    from openyam_coordinator_agentic.dense_scene_registration import (
        ObservedFootprint,
        ReleasedFootprintEvidence,
    )

    release = released_box("object", (.06, .06, .06), "world", np.eye(4))
    pose = np.eye(4)
    pose[0, 3] = .015
    proof = ObservedFootprint("object", 5, rigid_matrix(pose), (.06, .05, .06), release.pose.ts + 1)
    monitor = Mock()
    monitor.world.get_obstacles.return_value = [release]
    monitor.add_obstacle.return_value = "observed:object"
    runtime = Mock()
    runtime.lock = threading.RLock()
    runtime.tasks.current = runtime.operation.id = runtime.session.token = None
    runtime.following_tail = runtime._pending_native = runtime._return_thread = runtime._retreat_contact = None
    runtime.planning.locked.return_value = False
    owner = SimpleNamespace(
        _runtime=runtime, _world_monitor=monitor,
        _adapter=SimpleNamespace(scene_update_lock=threading.RLock()),
        _released_footprint_evidence=SimpleNamespace(
            corroborate_released_footprints=lambda _: [ReleasedFootprintEvidence(release.name, proof)],
        ),
    )
    ARCheckedManipulationModule.ar_reconcile_released_scene(owner)

    actions = [item for item in monitor.mock_calls if item[0] in {"add_obstacle", "remove_obstacle"}]
    assert [item[0] for item in actions] == ["add_obstacle", "remove_obstacle"]
    replacement = actions[0].args[0]
    assert replacement.name == "observed:object"
    assert replacement.pose.x == pytest.approx(.015)
    assert replacement.pose.ts == proof.timestamp
    assert replacement.touch_links == ()
    assert actions[1].args == (release.name,)


def test_attachment_scene_replaces_only_the_corresponding_observed_source(monkeypatch):
    import pickle

    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from dimos.ar.manipulation.adapter import DimOSManipulationAdapter
    from openyam_coordinator_agentic.blueprints.ar import OpenYamSceneAdapter

    source = released_box("object", (.06, .06, .06), "world", np.eye(4))
    source.name = "observed:object"
    neighbor = released_box("other", (.06, .06, .06), "world", np.eye(4))
    neighbor.name = "observed:other"
    module = object.__new__(OpenYamSceneAdapter)
    module.scene_update_lock = threading.RLock()
    attachment = SimpleNamespace(object_id="object")
    raw = ([source, neighbor], attachment)
    monkeypatch.setattr(DimOSManipulationAdapter, "scene_snapshot", lambda _: pickle.dumps(raw))
    objects, _ = pickle.loads(module.scene_snapshot())
    assert [item.name for item in objects] == ["observed:other"]
    assert [item.name for item in raw[0]] == ["observed:object", "observed:other"]


@pytest.mark.parametrize("unrelated_collision", [False, True])
def test_reset_inherits_only_confirmed_open_pickup_contact(monkeypatch, unrelated_collision):
    import pickle
    import time

    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from dimos.ar.manipulation.task import TaskContext
    from openyam_coordinator_agentic.blueprints import ar

    deadline = time.monotonic() + 1
    old = TaskContext("pickup", 5, "old-client", "arm", "epoch", deadline)
    reset = TaskContext("reset", 6, "native", "arm", "epoch", deadline)
    source = released_box("object", (.04, .05, .06), "world", np.eye(4))
    source.name = "observed:object"
    scene = pickle.dumps(([source], None), protocol=5)
    worker = Mock()
    worker.call.side_effect = [False, not unrelated_collision]
    runtime = SimpleNamespace(
        lock=threading.RLock(), _retreat_contact=None,
        fresh_gripper=Mock(return_value=(time.time(), .99)),
        fresh=Mock(return_value=SimpleNamespace(joints=SimpleNamespace(name=["j1"], position=[.2]))),
        task_read=Mock(return_value=reset),
    )
    adapter = SimpleNamespace(
        payload=None, scene_snapshot=Mock(return_value=scene), _get_worker=Mock(return_value=worker),
    )
    owner = SimpleNamespace(
        _pickup_contact=(old, source), _runtime=runtime, _adapter=adapter,
        config=SimpleNamespace(model=object()),
    )
    monkeypatch.setattr(ar, "split_finger_sweeps", lambda model: (model, ("finger",)))

    ar.ARCheckedManipulationModule._recover_open_pickup_contact(owner, reset)

    if unrelated_collision:
        assert runtime._retreat_contact is None
    else:
        assert runtime._retreat_contact.context is reset
        assert runtime._retreat_contact.geometry is source
        assert runtime._retreat_contact.links == ("finger",)
        assert owner._pickup_contact is None
    scoped, _ = pickle.loads(worker.call.call_args.kwargs["scene"])
    assert scoped[0].touch_links == ("finger",)


@pytest.mark.parametrize("covered", [False, True])
def test_lift_retires_source_box_only_with_covered_empty_evidence(monkeypatch, covered):
    import time

    monkeypatch.setenv("OPENYAM_WORKSPACE_CONFIG", "docs/workspace/openyam_bench.json")
    from dimos.ar.manipulation.task import TaskContext
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationModule

    context = TaskContext("task", 4, "actor", "arm", "epoch", time.monotonic() + 1)
    source = released_box("object", (.04, .05, .06), "world", np.eye(4))
    source.name = "observed:object"
    after = source.pose.ts + 1
    monitor = Mock()
    monitor.world.get_obstacles.return_value = [source]
    owner = SimpleNamespace(
        _pickup_contact=(context, source), _world_monitor=monitor,
        _released_footprint_evidence=SimpleNamespace(
            source_support_clear=Mock(return_value=covered),
        ),
        _runtime=SimpleNamespace(lock=threading.RLock(), task_read=Mock(return_value=context)),
        _adapter=SimpleNamespace(
            scene_update_lock=threading.RLock(),
            payload=SimpleNamespace(object_id="object"),
        ),
    )
    ARCheckedManipulationModule._retire_observed_source(owner, context, after)
    assert owner._released_footprint_evidence.source_support_clear.call_args.kwargs == {
        "full_coverage_after": after,
    }
    if covered:
        monitor.remove_obstacle.assert_called_once_with("observed:object")
        assert owner._pickup_contact is None
    else:
        monitor.remove_obstacle.assert_not_called()
        assert owner._pickup_contact == (context, source)
