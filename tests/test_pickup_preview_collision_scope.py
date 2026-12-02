"""Pickup preview contact scope stays bound to the selected source."""

from collections import OrderedDict
from dataclasses import replace
import pickle
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from dimos.manipulation.manipulation_spec import PlanResult, PlanStatus
from dimos.manipulation.planning.spec.models import GeneratedPlan
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from openyam_coordinator_agentic import placement_preview


@pytest.mark.parametrize(("at_contact", "duplicate"), [
    (False, False), (False, True), (True, False), (True, True),
])
def test_preview_only_allows_selected_fingers_on_selected_source_during_pickup(
    monkeypatch, at_contact, duplicate,
):
    def pose(z):
        return PoseStamped(frame_id="world", position=[0, 0, z])

    def obstacle(name):
        box = placement_preview.released_box(name, (.04,) * 3, "world", np.eye(4))
        box.name = name
        return box

    def plan(action, state, *_args, **_kwargs):
        if action == "check_configuration":
            return True
        start = state.position[0]
        goal = JointState(name=["joint"], position=[start + .01])
        trajectory = JointTrajectory(joint_names=["joint"], points=[
            TrajectoryPoint(0.0, [start], [0.0]),
            TrajectoryPoint(.5, goal.position, [0.0]),
        ])
        return PlanResult(
            PlanStatus.SUCCEEDED, "",
            GeneratedPlan(("arm",), trajectory, path=[state, goal]),
        )

    source, neighbor, bench = map(obstacle, ("observed:source", "observed:neighbor", "bench"))
    obstacles = [source, neighbor, bench]
    if duplicate:
        obstacles.append(obstacle(source.name))
    original = pickle.dumps((obstacles, None), protocol=5)
    native = Mock(side_effect=plan)
    adapter = SimpleNamespace(
        feedback=JointState(ts=time.time(), name=["joint"], position=[0.0]),
        scene_snapshot=lambda: original,
        config=SimpleNamespace(model=object()),
        _get_worker=lambda **_: SimpleNamespace(call=native),
        list_planning_groups=lambda: [SimpleNamespace(id="arm", tip_frame="tip")],
    )
    fingers = ("left-sweep", "right-sweep")
    monkeypatch.setattr(placement_preview, "split_finger_sweeps", lambda model: (model, fingers))
    monkeypatch.setattr(placement_preview.PayloadBox, "model_config", lambda *args: object())
    monkeypatch.setattr(placement_preview, "soft_joint_limits", lambda _: {"joint": (-1, 1)})
    path = placement_preview.PlacementPath(
        None if at_contact else pose(.11), pose(.05), pose(.095), pose(.12), pose(.06),
        "source", (.04,) * 3, np.eye(4), starts_at_contact=at_contact,
    )
    retain = Mock()

    if duplicate:
        with pytest.raises(ValueError, match="Pickup collision proxy is ambiguous"):
            placement_preview.preview_placement_path(
                adapter, "arm", [path], retain_pickup=retain, rest=adapter.feedback,
            )
        native.assert_not_called()
        retain.assert_not_called()
        return
    placement_preview.preview_placement_path(
        adapter, "arm", [path], retain_pickup=retain, rest=adapter.feedback,
    )

    scenes = [pickle.loads(call.kwargs["scene"]) for call in native.call_args_list]
    if not at_contact:
        approach, insertion, *scenes = scenes
        assert approach == insertion
        assert {box.name: box.touch_links for box in insertion[0]} == {
            source.name: fingers, neighbor.name: (), bench.name: (),
        }
        _, _, retained_scene, joined = retain.call_args.args
        assert joined and pickle.loads(retained_scene) == insertion
    else:
        retain.assert_not_called()
    for obstacles, payload in scenes[:3]:
        assert {box.name: box.touch_links for box in obstacles} == {neighbor.name: (), bench.name: ()}
        assert payload.object_id == "source"
    for (obstacles, payload), touch_links in zip(scenes[3:], (fingers, (), ()), strict=True):
        assert {box.name: box.touch_links for box in obstacles} == {
            neighbor.name: (), bench.name: (), "placed:source": touch_links,
        }
        assert payload is None
    assert adapter.scene_snapshot() == original

    if not at_contact:
        cache = OrderedDict()
        preview = placement_preview.preview_placement_path
        native.reset_mock()
        preview(adapter, "arm", [path], pickup_cache=cache, rest=adapter.feedback)
        assert native.call_count == 8
        native.reset_mock()
        target = PoseStamped(frame_id="world", position=[.01, 0, .06])
        other_bearing = replace(path, place=target)
        preview(adapter, "arm", [other_bearing], pickup_cache=cache, rest=adapter.feedback)
        assert [call.args[0] for call in native.call_args_list] == [
            "plan_to_poses", "plan_absolute_cartesian", "plan_absolute_cartesian",
            "check_configuration", "plan_to_joints",
        ]
        assert native.call_args_list[1].args[2] is target

        native.reset_mock()
        adapter.feedback = JointState(ts=time.time(), name=["joint"], position=[.001])
        preview(adapter, "arm", [path], pickup_cache=cache, rest=adapter.feedback)
        assert native.call_count == 8

        native.reset_mock()
        original = pickle.dumps(([*obstacles, obstacle("added")], None), protocol=5)
        preview(adapter, "arm", [path], pickup_cache=cache, rest=adapter.feedback)
        assert native.call_count == 8
