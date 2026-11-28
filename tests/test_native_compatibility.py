"""Regression coverage for current native planning and proposal contracts."""

from contextlib import contextmanager
from types import SimpleNamespace

from openyam_coordinator_agentic.checked_motion import CheckedManipulationModule
from openyam_coordinator_agentic.grasping.grasp_gen_x.module import ConfiguredGraspGenXConfig
from openyam_coordinator_agentic.outcomes import WorkflowOutcome


def test_workflow_result_converts_at_tool_boundary():
    result = WorkflowOutcome.fail("PLANNING_FAILED", "Target infeasible")
    encoded = result.to_skill_result().to_json()
    assert encoded["message"] == "Target infeasible"
    assert encoded["metadata"]["success"] is False
    assert encoded["metadata"]["error_code"] == "PLANNING_FAILED"


def test_contact_request_uses_native_lifecycle_and_measured_start(monkeypatch):
    calls = []
    start = SimpleNamespace(ts=100)
    pose = object()
    target = object()
    result = SimpleNamespace(is_success=lambda: True, path=[start])

    @contextmanager
    def request(groups, speed):
        calls.append(("begin", groups, speed))
        yield 7, 1.0
        calls.append(("finish",))

    def plan_cartesian_path(**kwargs):
        assert kwargs["start"] is start
        assert kwargs["targets"] == {"manipulator": (pose, target)}
        assert kwargs["check_collision"] is True
        return result

    module = SimpleNamespace(
        _world_monitor=SimpleNamespace(world=object(), get_group_ee_pose=lambda *args: pose),
        _planner=SimpleNamespace(plan_cartesian_path=plan_cartesian_path),
        _planning_request=request,
        _resolve_group_plan_start=lambda groups, epoch: ("selection", start),
        _cartesian_config=lambda: "checked policy",
        _duration_failure=lambda outcome: None,
        _store_generated_plan=lambda groups, outcome, epoch, speed: (epoch, outcome),
    )
    monkeypatch.setattr("openyam_coordinator_agentic.checked_motion.time.time", lambda: 100)
    assert CheckedManipulationModule._generate_contact_plan(module, target, "manipulator") == (
        7,
        result,
    )
    assert calls == [("begin", ("manipulator",), 1.0), ("finish",)]


def test_all_samples_survive_native_candidate_capacity():
    import os
    from pathlib import Path

    from openyam_coordinator_agentic.config import load_workspace_config

    old = os.environ.get("OPENYAM_WORKSPACE_CONFIG")
    os.environ["OPENYAM_WORKSPACE_CONFIG"] = str(
        Path("workspace-config/openyam_bench.json").resolve()
    )
    try:
        config = load_workspace_config()
        sampling = ConfiguredGraspGenXConfig(
            gripper=config.gripper,
            num_samples=400,
            max_candidates=10,
        )
        assert sampling.max_candidates == 400
        assert "num_grasps" not in sampling.model_dump()
    finally:
        if old is None:
            os.environ.pop("OPENYAM_WORKSPACE_CONFIG", None)
        else:
            os.environ["OPENYAM_WORKSPACE_CONFIG"] = old


def test_connection_definition_survives_fresh_worker_import(tmp_path):
    """A class attribute in the composer cannot configure a spawned worker."""
    import json
    from pathlib import Path
    import pickle
    import subprocess
    import sys

    from dimos.robot.manipulators.damiao.damiao_blueprint import arm_connection
    from openyam_coordinator_agentic.config import load_workspace_config
    from openyam_coordinator_agentic.openyam_adapter import configured_connection

    config = load_workspace_config(Path("workspace-config/openyam_bench.json"))
    connection = configured_connection(config)
    blueprint = arm_connection(connection)
    atom = blueprint.active_blueprints[0]
    path = tmp_path / "connection.pkl"
    path.write_bytes(pickle.dumps(atom.kwargs | {"can_port": "can-test"}))
    report = tmp_path / "connection.json"
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
import json
import pickle
import sys
from pathlib import Path
from openyam_coordinator_agentic.openyam_adapter import DiagnosticOpenYamConnection

# A fresh worker imports the class with native defaults. Only explicit blueprint
# configuration can restore the measured gains and package-owned model roles.
kwargs = pickle.loads(Path(sys.argv[1]).read_bytes())
connection = DiagnosticOpenYamConnection(**kwargs)
Path(sys.argv[2]).write_text(json.dumps({"kp": connection.robot.buses[0].kp,
                                        "kd": connection.robot.buses[0].kd,
                                        "gravity": str(connection.robot.gravity_model._source_path)}))
""",
            str(path),
            str(report),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    restored = json.loads(report.read_text())
    assert restored["kp"] == list(config.arm_control.kp[:6])
    assert restored["kd"] == list(config.arm_control.kd[:6])
    assert restored["gravity"] == str(connection.robot.gravity_model._source_path)
    assert "workspace-config/gravity-model" in restored["gravity"]
