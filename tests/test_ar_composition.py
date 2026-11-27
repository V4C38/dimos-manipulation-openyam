"""Inspect the actual AR blueprint before any process or hardware is started."""

import inspect
from pathlib import Path

from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.ar.manipulation.module import ARManipulationModule
from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from openyam_coordinator_agentic.config import load_workspace_config


def _atoms(monkeypatch):
    monkeypatch.setenv(
        "OPENYAM_WORKSPACE_CONFIG",
        str(Path(__file__).resolve().parents[1] / "workspace-config/openyam_bench.json"),
    )
    from openyam_coordinator_agentic.blueprints.ar import make_openyam_ar_grasp_agent

    blueprint = make_openyam_ar_grasp_agent(load_workspace_config()).solidify()
    from dimos.core.coordination.module_coordinator import resolve_module_refs

    # Resolve the real native Spec bindings, catching missing/ambiguous owners.
    resolve_module_refs(blueprint)
    return blueprint.active_blueprints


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
