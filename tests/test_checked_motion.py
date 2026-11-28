"""OpenYAM's alternate IK seed uses the calibrated base and respects its limits."""

from types import SimpleNamespace

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.checked_motion import CheckedManipulationModule
from openyam_coordinator_agentic.model_roles import COMMAND_JOINTS


@pytest.mark.parametrize("limit, expected", [(-2.6, -np.pi / 2), (-1.5, None)])
def test_base_aligned_ik_seed_uses_robot_frame_and_does_not_change_feedback(limit, expected):
    base = PoseStamped(
        frame_id="world", position=[0.1, 0.2, 0],
        orientation=Quaternion(0, 0, np.sqrt(0.5), np.sqrt(0.5)),
    )
    coordinate = SimpleNamespace(lower=limit, upper=3.14)
    world = SimpleNamespace(
        get_prepared_model=lambda: SimpleNamespace(
            joint_space=SimpleNamespace(coordinate=lambda _: coordinate)
        ),
    )
    module = SimpleNamespace(
        _world_monitor=SimpleNamespace(world=world),
        config=SimpleNamespace(
            model=SimpleNamespace(base_pose=base), grasp_joint_limit_margin_rad=0.05
        ),
    )
    feedback = JointState(name=list(COMMAND_JOINTS), position=[0, 0.05, 0.06, 0, 0, 0], ts=1.0)
    target = PoseStamped(frame_id="world", position=[0.5, 0.2, 0.15])
    seed = CheckedManipulationModule._base_aligned_ik_seed(module, feedback, target)
    assert feedback.position == [0, 0.05, 0.06, 0, 0, 0]
    if expected is None:
        assert seed is None
    else:
        assert seed is not None
        assert seed.name == feedback.name
        assert seed.ts == feedback.ts
        assert seed.position == pytest.approx([expected, *feedback.position[1:]])
