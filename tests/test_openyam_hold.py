"""Diagnostics observe the native connection and never install another hold owner."""

import ast
from pathlib import Path


def test_no_competing_hold_or_adapter() -> None:
    source = Path("src/openyam_coordinator_agentic/openyam_adapter.py").read_text()
    tree = ast.parse(source)
    classes = {node.name: node for node in tree.body if isinstance(node, ast.ClassDef)}
    assert "OpenYamHoldTask" not in classes
    assert "TracedOpenYamAdapter" not in classes
    assert ast.unparse(classes["DiagnosticOpenYamConnection"].bases[0]) == "OpenYamConnection"
    assert "add_task" not in source
    assert "_create_whole_body_adapter" not in source
