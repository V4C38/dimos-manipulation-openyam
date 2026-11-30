"""OpenYAM's alternate IK seed uses the calibrated base and respects its limits."""

from collections import OrderedDict
from pathlib import Path
from threading import Lock
from types import SimpleNamespace

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.checked_motion import CheckedManipulationModule
from openyam_coordinator_agentic.model_roles import COMMAND_JOINTS


def test_measured_history_preserves_exact_native_fk_and_joint_samples(monkeypatch):
    from dimos.manipulation.planning.factory import create_planning_specs, create_world
    from openyam_coordinator_agentic.blueprints.ar import (
        ARCheckedManipulationConfig,
        make_openyam_ar_grasp_agent,
    )
    from openyam_coordinator_agentic.config import load_workspace_config

    workspace = load_workspace_config(Path("docs/workspace/openyam_bench.json"))
    blueprint = make_openyam_ar_grasp_agent(workspace).solidify()
    atom = next(item for item in blueprint.active_blueprints
                if item.module.__name__ == "ARCheckedManipulationModule")
    config = ARCheckedManipulationConfig(**atom.kwargs)
    world = create_world(backend=config.world_backend, visualization=config.visualization)
    specs = create_planning_specs(
        world=world,
        world_backend=config.world_backend,
        planner=config.planner,
        kinematics=config.kinematics,
        trajectory_parametrization=config.trajectory_parametrization,
    )
    monitor = specs.world_monitor
    monitor.load_model(config.model)
    monitor.finalize()
    group = next(item for item in config.model.planning_groups if item.name == "manipulator")
    names = list(config.model.joint_names)
    samples = [
        JointState(
            ts=100.0 + index / 100,
            frame_id="measured",
            name=names,
            position=[.02 * joint + .0001 * (index // 3) for joint in range(len(names))],
            velocity=[.001 * index] * len(names),
        )
        for index in range(48)
    ]
    module = SimpleNamespace(
        _world_monitor=monitor,
        _contact_trace_lock=Lock(),
        _measured_feedback=samples,
        _feedback_pose_world=None,
        _feedback_pose_cache=OrderedDict(),
        config=config,
        list_planning_groups=lambda: [
            SimpleNamespace(id=group.name, joint_names=group.joint_names)
        ],
    )
    requested = samples[1:]
    expected = [monitor.get_group_ee_pose(group.name, sample) for sample in requested]
    from unittest.mock import Mock

    calculate = Mock(wraps=world.get_group_ee_pose)
    monkeypatch.setattr(world, "get_group_ee_pose", calculate)
    raw = CheckedManipulationModule.measured_group_joints(module, group.name, samples[0].ts)
    calculate.assert_not_called()
    observed = CheckedManipulationModule.measured_group_samples(module, group.name, samples[0].ts)
    assert [sample.lcm_encode() for sample in raw] == [sample.lcm_encode() for sample, _ in observed]
    assert calculate.call_count == len({tuple(sample.position) for sample in requested})
    repeated = CheckedManipulationModule.measured_group_samples(module, group.name, samples[0].ts)
    assert calculate.call_count == 16
    assert [pose.lcm_encode() for _, pose in repeated] == [pose.lcm_encode() for pose in expected]

    assert [pose.lcm_encode() for _, pose in observed] == [pose.lcm_encode() for pose in expected]
    indices = [names.index(name) for name in group.joint_names]
    for (joints, _), original in zip(observed, requested, strict=True):
        assert joints.ts == original.ts
        assert joints.frame_id == original.frame_id
        assert joints.name == list(group.joint_names)
        assert joints.position == [original.position[index] for index in indices]
        assert joints.velocity == [original.velocity[index] for index in indices]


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
