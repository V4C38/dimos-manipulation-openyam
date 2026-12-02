"""Offline Ready ranking evaluates each candidate against the same recorded pairs."""

import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np


def test_pickup_grid_marks_planner_value_error_unavailable(monkeypatch):
    path = Path(__file__).resolve().parents[1] / "tools/evaluate-openyam-ready.py"
    spec = importlib.util.spec_from_file_location("ready_eval_grid_test", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)

    def plan(_worker, _start, goal, _scene):
        if goal == "bad":
            raise ValueError("Joint limit")
        return 2.0

    monkeypatch.setattr(module, "pickup_duration", plan)
    assert module.pickup_timings(None, None, {(0., 0.): "bad", (1., 0.): "good"}, b"") == {
        (1., 0.): 2.0,
    }


def test_recorded_pair_ranking_uses_combined_route_and_checks_every_candidate(monkeypatch, tmp_path):
    path = Path(__file__).resolve().parents[1] / "tools/evaluate-openyam-ready.py"
    spec = importlib.util.spec_from_file_location("ready_eval_test", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "split_finger_sweeps", lambda model: (model, ("finger",)))
    monkeypatch.setattr(module, "retreat_contact_scene", lambda scene, *_args, **_kwargs: scene)
    monkeypatch.setattr(module, "duration", lambda _w, start, _action, goal, _scene:
                        1.0 if goal.position[0] == 1.0 else 4.0)
    monkeypatch.setattr(module, "pickup_duration", lambda _w, start, _goal, _scene:
                        5.0 if start.position[0] == 1.0 else 1.0)
    home = module.joint_state({"arm/joint": 0.0})
    def recorded(num):
        return module.Placement(num, home, np.eye(4), np.eye(4), np.eye(4), np.eye(4),
                                module.released_box("object", (.04, .05, .06), "world", np.eye(4)))
    report = {}
    output = tmp_path / "report.json"
    candidates = [(1., [1., 1.], {"arm/joint": 1.}), (2., [2., 2.], {"arm/joint": 2.})]
    module.rank_recorded_pairs(None, SimpleNamespace(model=object()), [recorded("01"), recorded("02")],
                               [], home, candidates, report, output)
    assert len(report["candidates"]) == 2
    assert report["candidate"]["joints"]["arm/joint"] == 2.0
    assert report["candidate"]["mean_combined_s"] == 5.0
    assert json.loads(output.read_text())["candidates"][-1]["valid"]
