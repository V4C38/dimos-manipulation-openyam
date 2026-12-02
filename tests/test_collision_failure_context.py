"""Collision rejection diagnostics retain a minimal reproducible native scene."""

import pickle

import numpy as np

from openyam_coordinator_agentic.placement_preview import collision_failure_context, released_box


def test_collision_failure_context_records_scene_and_start_without_inventing_pairs():
    box = released_box("object", (.04, .05, .06), "world", np.eye(4))
    box.touch_links = ("arm/tip_left", "arm/tip_right")
    scene = pickle.dumps(([box], None), protocol=5)
    result = collision_failure_context(scene, {"arm/yam_joint1": .5})
    assert len(result["scene_sha256"]) == 64
    assert result["start_joints_rad"] == {"arm/yam_joint1": .5}
    assert result["collision_pairs"] is None
    assert result["payload"] is None
    assert result["obstacles"][0]["name"] == "placed:object"
    assert result["obstacles"][0]["touch_links"] == ["arm/tip_left", "arm/tip_right"]
    assert result["obstacles"][0]["dimensions_m"] == [.04, .05, .06]
