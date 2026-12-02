"""Inspect the actual AR blueprint before any process or hardware is started."""

from collections import deque
import inspect
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.ar.manipulation.module import ARManipulationModule
from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from openyam_coordinator_agentic.config import load_workspace_config


def _blueprint(monkeypatch):
    monkeypatch.setenv(
        "OPENYAM_WORKSPACE_CONFIG",
        str(Path(__file__).resolve().parents[1] / "docs/workspace/openyam_bench.json"),
    )
    from openyam_coordinator_agentic.blueprints.ar import make_openyam_ar_grasp_agent

    blueprint = make_openyam_ar_grasp_agent(load_workspace_config()).solidify()
    from dimos.core.coordination.module_coordinator import resolve_module_refs

    # Resolve the real native Spec bindings, catching missing/ambiguous owners.
    resolve_module_refs(blueprint)
    return blueprint


def test_planning_model_respects_native_controller_joint_limits(monkeypatch):
    import xml.etree.ElementTree as ET

    from dimos.robot.assets.model import RobotModel
    from dimos.utils.data import LfsPath
    blueprint = _blueprint(monkeypatch)
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationModule

    owner = next(atom for atom in blueprint.active_blueprints
                 if atom.module is ARCheckedManipulationModule)
    planning = ET.fromstring(owner.kwargs["model"].model.load().xml)
    hardware = ET.fromstring(RobotModel.from_file(
        LfsPath("yam_description") / "urdf/yam_gripper_gravity.urdf"
    ).load().xml)
    for n in range(1, 7):
        planning_limit = planning.find(f"./joint[@name='arm/yam_joint{n}']/limit")
        hardware_limit = hardware.find(f"./joint[@name='yam_joint{n}']/limit")
        assert planning_limit is not None and hardware_limit is not None
        assert float(planning_limit.get("lower")) >= float(hardware_limit.get("lower"))
        assert float(planning_limit.get("upper")) <= float(hardware_limit.get("upper"))
    assert float(planning.find("./joint[@name='arm/yam_joint6']/limit").get("upper")) == pytest.approx(1.8326)


def _atoms(monkeypatch):
    return _blueprint(monkeypatch).active_blueprints


def test_live_intent_composes_camera_and_arm_in_one_session(monkeypatch):
    from dimos.ar.module import ARModule
    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule,
    )
    from openyam_coordinator_agentic.spatial_scan import SpatialScanModule

    modules = {atom.module for atom in _atoms(monkeypatch)}
    assert {SpatialScanModule, ARModule, DenseObjectSceneRegistrationModule} <= modules
    assert any(issubclass(module, OpenYamConnection) for module in modules)


def test_ar_composition_has_one_native_execution_and_hardware_owner(monkeypatch):
    atoms = _atoms(monkeypatch)
    manipulation = [atom for atom in atoms if issubclass(atom.module, ManipulationModule)]
    connections = [atom for atom in atoms if issubclass(atom.module, OpenYamConnection)]
    coordinators = [atom for atom in atoms if issubclass(atom.module, TaskOpenYamCoordinator)]
    assert len(manipulation) == len(connections) == len(coordinators) == 1
    assert issubclass(manipulation[0].module, ARManipulationModule)
    options = manipulation[0].kwargs
    profile = load_workspace_config()
    assert options["default_speed_scale"] == options["linear_speed_scale"] == 0.75
    assert options["approach_speed_m_s"] == pytest.approx(
        profile.approach_planning.approach_speed_m_s * 0.75
    )
    assert options["approach_acceleration_m_s2"] == pytest.approx(
        profile.approach_planning.approach_acceleration_m_s2 * 0.75**2
    )
    worker = options["planning_worker_spec"]
    assert worker.execution_payload_overlay
    assert worker.resolve().__module__.startswith("openyam_coordinator_agentic.")
    assert worker.configuration["approach_speed_m_s"] == options["approach_speed_m_s"]
    assert worker.configuration["approach_acceleration_m_s2"] == options["approach_acceleration_m_s2"]
    # The selected class is planning policy only, never another blueprint owner.
    assert all(atom.module is not worker.resolve() for atom in atoms)


@pytest.mark.parametrize("opening", [.002, .61])
def test_cached_connection_read_cannot_certify_empty_clear_or_hold(monkeypatch, opening):
    blueprint = _blueprint(monkeypatch)

    from dimos.ar.manipulation import adapter as adapter_module
    from dimos.msgs.sensor_msgs.JointState import JointState
    from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
    from openyam_coordinator_agentic import pick_and_place_module, task_workflow
    from openyam_coordinator_agentic.blueprints import ar

    owner = next(atom for atom in blueprint.active_blueprints if atom.module is ar.ARCheckedManipulationModule)
    connection = next(atom for atom in blueprint.active_blueprints if issubclass(atom.module, OpenYamConnection))
    assert blueprint.remapping_map[owner.name, "coordinator_joint_state"] == "joint_state"
    publisher_names = [
        atom.name for atom in blueprint.active_blueprints for port in atom.streams
        if port.direction == "out" and port.type is JointState
        and blueprint.remapping_map.get((atom.name, port.name), port.name) == "joint_state"
    ]
    assert publisher_names == [connection.name]
    config = ar.ARCheckedManipulationConfig(**owner.kwargs)
    travel = connection.kwargs["robot_definition"].gripper_travel()
    assert config.gripper_feedback_travel == travel[OPENYAM_GRIPPER_JOINT.split("/", 1)[1]]

    class Clock:
        now = 100.0

        def time(self):
            return self.now

        def monotonic(self):
            return self.now

        def sleep(self, duration):
            self.now += duration

    clock = Clock()
    for module in (ar, adapter_module, pick_and_place_module, task_workflow):
        monkeypatch.setattr(module, "time", clock)
    group = SimpleNamespace(id="manipulator")
    source = SimpleNamespace(
        config=config,
        _jaw_feedback_lock=Lock(),
        _jaw_feedback=deque(),
        _group_gripper_task=lambda _: "arm_gripper",
        _control_coordinator=SimpleNamespace(protection_status=dict),
        _refresh_execution_status=lambda: None,
        _world_monitor=SimpleNamespace(planning_groups=SimpleNamespace(list=lambda: [group])),
    )
    source._get_group_gripper_measurement = (
        lambda group: ar.ARCheckedManipulationModule._get_group_gripper_measurement(source, group)
    )
    adapter = adapter_module.DimOSManipulationAdapter(source)
    adapter.task_invoke = lambda *_: {"holding_endpoint": False}
    closed, opened = config.gripper_feedback_travel
    acquisition = JointState(
        ts=clock.now, name=[OPENYAM_GRIPPER_JOINT], position=[closed + opening * (opened - closed)]
    )

    def poll_cached(*_):
        ar.ARCheckedManipulationModule._record_jaw_acquisition(source, acquisition)
        adapter.refresh_auxiliary()
        result = adapter.gripper_measurements["manipulator"]
        assert result[0] == acquisition.ts
        assert result[1] == pytest.approx(opening)
        history = ar.ARCheckedManipulationModule._get_group_gripper_measurements_since
        assert history(source, group, acquisition.ts - .1) == [result]
        assert history(source, group, acquisition.ts) == []
        return result

    engine = SimpleNamespace(
        config=SimpleNamespace(
            grasp_verification=SimpleNamespace(
                held_low=.1, held_high=.95, closed_position=0., settle_tolerance=.005,
            ),
            hold_verification_s=.4, max_joint_state_age_s=.7, max_hold_aperture_change=.05,
        ),
        _hold_feedback=poll_cached,
    )
    if opening < .005:
        commands = Mock()
        engine._manipulation = SimpleNamespace(
            effect_uncertain=False, current=lambda: True, command=commands, read=poll_cached,
        )
        engine._held_context = object()
        assert not task_workflow.TaskBoundPickAndPlaceModule._clear_payload_if_jaws_fully_closed(engine)
        commands.assert_not_called()
    else:
        result = pick_and_place_module.OpenYamPickAndPlaceModule._verify_lift(
            engine, "manipulator", opening,
        )
        assert result.error_code == "HOLD_VERIFICATION_FAILED"


def test_raw_arm_acquisition_ignores_out_of_order_and_incomplete_samples(monkeypatch):
    from dimos.msgs.sensor_msgs.JointState import JointState
    from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
    from openyam_coordinator_agentic.blueprints import ar

    atom = next(atom for atom in _atoms(monkeypatch) if atom.module is ar.ARCheckedManipulationModule)
    owner = atom.module(**atom.kwargs)
    names = list(owner.config.model.joint_names)
    positions = [0.2] * len(names)
    clock = SimpleNamespace(now=100.0)
    wall = SimpleNamespace(time=lambda: clock.now)
    monkeypatch.setattr(ar, "time", wall)

    def feedback(stamp, positions=positions, names=names):
        return JointState(
            ts=stamp,
            name=[*names, OPENYAM_GRIPPER_JOINT],
            position=[*positions, float("nan")],
            velocity=[0.0] * (len(names) + 1),
        )

    original = feedback(clock.now)
    owner._on_joint_state(original)
    assert dict(zip(owner._measured_feedback[-1].name, owner._measured_feedback[-1].position, strict=True)) == dict(zip(names, positions, strict=True))
    clock.now += .1
    owner._on_joint_state(feedback(clock.now))
    owner._on_joint_state(original)
    owner._on_joint_state(feedback(clock.now + .01, positions[:-1], names[:-1]))
    owner._on_joint_state(feedback(clock.now + .02, [float("nan"), *positions[1:]]))
    assert [sample.ts for sample in owner._measured_feedback] == [original.ts, clock.now]


def test_calibrated_display_and_planner_apply_the_same_encoder_offsets(monkeypatch):
    import numpy as np
    from scipy.spatial.transform import Rotation

    from dimos.ar.manipulation.model import describe_model
    from dimos.ar.manipulation.model_config import make_ar_openyam_model

    atom = next(atom for atom in _atoms(monkeypatch) if issubclass(atom.module, ARManipulationModule))
    visible = describe_model(atom.kwargs["display_model"].load().xml, None)
    factory = describe_model(make_ar_openyam_model().model.load().xml, None)

    assert atom.kwargs["model_asset_signature"] == factory["visual_signature"]
    assert visible["revision"] != factory["revision"]
    offsets = load_workspace_config().planning_joint_zero_offsets_rad
    nominal_joints = {joint["name"]: joint for joint in factory["joints"]}
    calibrated_joints = {joint["name"]: joint for joint in visible["joints"]}
    assert len(offsets) == 6
    for joint_name, offset in offsets.items():
        nominal = nominal_joints[f"arm/{joint_name}"]
        calibrated = calibrated_joints[f"arm/{joint_name}"]
        expected = Rotation.from_quat(nominal["origin"]["orientation"]) * Rotation.from_rotvec(
            np.asarray(nominal["axis"]) * offset
        )
        assert calibrated["origin"]["position"] == nominal["origin"]["position"]
        assert calibrated["origin"]["orientation"] == pytest.approx(expected.as_quat())



def test_checked_adapter_exposes_native_home_without_live_feedback(monkeypatch):
    from dimos.ar.manipulation.adapter import DimOSManipulationAdapter
    from dimos.manipulation.manipulation_spec import ExecutionStatus

    atom = next(atom for atom in _atoms(monkeypatch) if issubclass(atom.module, ARManipulationModule))
    native = atom.module(**atom.kwargs)
    definition = native.config.model.planning_groups[0]
    group = SimpleNamespace(
        id=definition.name, joint_names=tuple(definition.joint_names),
        base_link=definition.base_link, tip_link=definition.tip_link,
    )
    native._world_monitor = SimpleNamespace(planning_groups=SimpleNamespace(list=lambda: [group]))
    native._execution_manager = SimpleNamespace(status=ExecutionStatus.IDLE)

    state = DimOSManipulationAdapter(native).get_state().groups[group.id]
    assert state.joints is None
    home = state.joint_presets["home"]
    assert home.name == list(group.joint_names)
    home_positions = dict(zip(native.config.model.joint_names, native.config.model.home_joints))
    assert home.position == [home_positions[name] for name in group.joint_names]


def test_ar_skill_inventory_uses_spatial_tasks_or_fenced_arm_commands(monkeypatch):
    from dimos.ar.module import ARModule

    movement = []
    for atom in _atoms(monkeypatch):
        for name in dir(atom.module):
            method = inspect.getattr_static(atom.module, name, None)
            if getattr(method, "__skill__", False) and CAP_MOVEMENT in getattr(
                method, "__skill_uses__", ()
            ):
                movement.append((atom.module, name, method))
    assert movement, "AR agent needs a task-bound manipulation tool"
    for module, name, method in movement:
        if issubclass(module, ARModule) and name == "ar_arm_command":
            continue
        assert getattr(method, "__task_bound__", False), (
            f"{module.__name__}.{name} exposes movement outside TaskManipulationGateway; "
            "inspect inherited as well as explicitly declared skills"
        )
