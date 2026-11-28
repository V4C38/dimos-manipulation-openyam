"""Inspect the actual AR blueprint before any process or hardware is started."""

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
        str(Path(__file__).resolve().parents[1] / "workspace-config/openyam_bench.json"),
    )
    from openyam_coordinator_agentic.blueprints.ar import make_openyam_ar_grasp_agent

    blueprint = make_openyam_ar_grasp_agent(load_workspace_config()).solidify()
    from dimos.core.coordination.module_coordinator import resolve_module_refs

    # Resolve the real native Spec bindings, catching missing/ambiguous owners.
    resolve_module_refs(blueprint)
    return blueprint


def _atoms(monkeypatch):
    return _blueprint(monkeypatch).active_blueprints


def test_ar_composition_has_one_native_execution_and_hardware_owner(monkeypatch):
    atoms = _atoms(monkeypatch)
    manipulation = [atom for atom in atoms if issubclass(atom.module, ManipulationModule)]
    connections = [atom for atom in atoms if issubclass(atom.module, OpenYamConnection)]
    coordinators = [atom for atom in atoms if issubclass(atom.module, TaskOpenYamCoordinator)]
    assert len(manipulation) == len(connections) == len(coordinators) == 1
    assert issubclass(manipulation[0].module, ARManipulationModule)
    worker = manipulation[0].kwargs["planning_worker_spec"]
    assert worker.resolve().__module__.startswith("openyam_coordinator_agentic.")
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
    assert blueprint.remapping_map[owner.name, "gripper_feedback_joint_state"] == "joint_state"
    publisher_names = [
        atom.name for atom in blueprint.active_blueprints for port in atom.streams
        if port.direction == "out" and port.type is JointState
        and blueprint.remapping_map.get((atom.name, port.name), port.name) == "joint_state"
    ]
    assert publisher_names == [connection.name]
    assert (owner.name, "coordinator_joint_state") not in blueprint.remapping_map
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
        _jaw_feedback=(0., None),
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


def test_preview_worker_receives_checked_policy_and_exact_payload_model(monkeypatch):
    from dimos.ar.manipulation.module import ARManipulationModuleConfig
    from dimos.ar.manipulation.payload import PayloadBox
    from openyam_coordinator_agentic import placement_preview
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationConfig

    atom = next(atom for atom in _atoms(monkeypatch) if issubclass(atom.module, ARManipulationModule))
    config = ARCheckedManipulationConfig(**atom.kwargs)
    tip = config.model.planning_groups[0].tip_link
    payload = PayloadBox("apple", 1, tip, (.06, .055, .05), (0., 0., -.04), (0., 0., .2))
    worker_configs = []
    monkeypatch.setattr(placement_preview, "PlanningWorker", worker_configs.append)

    placement_preview._start_preview_worker(config, payload)
    placement_preview._start_preview_worker(config)

    assert [type(item) for item in worker_configs] == [ARManipulationModuleConfig] * 2
    loaded, unloaded = worker_configs
    assert loaded.model == payload.model_config(config.model)
    assert unloaded.model == config.model
    assert loaded.planning_worker_spec == unloaded.planning_worker_spec == config.planning_worker_spec
    fields = set(ARManipulationModuleConfig.model_fields) - {"model"}
    assert loaded.model_dump(include=fields) == config.model_dump(include=fields)
    assert unloaded.model_dump(include=fields) == config.model_dump(include=fields)


def test_ar_skill_inventory_contains_only_task_bound_movement_tools(monkeypatch):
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
        assert getattr(method, "__task_bound__", False), (
            f"{module.__name__}.{name} exposes movement outside TaskManipulationGateway; "
            "inspect inherited as well as explicitly declared skills"
        )
