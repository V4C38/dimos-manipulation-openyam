"""Regression evidence for portable authored geometry and operational home."""

import importlib.util
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(
        name, ROOT / "src/openyam_coordinator_agentic" / f"{name}.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


assets = load("model_assets")
roles = load("model_roles")
MODEL = ROOT / "workspace-config/yam_collision.urdf"


def test_authored_assets_are_portable_and_preserve_distal_extension():
    manifest = assets.verify_planning_assets(MODEL)
    assert manifest["finger_extension_m"] == 0.020
    assert manifest["geometry_structure_sha256"]
    assert len(manifest["mesh_sha256"]) == 6
    assert all(
        not Path(mesh.get("filename")).is_absolute() for mesh in ET.parse(MODEL).findall(".//mesh")
    )


def test_structure_digest_ignores_only_mesh_path_spelling():
    root = ET.parse(MODEL).getroot()
    original = assets.geometry_structure_digest(root)
    for mesh in root.findall(".//mesh"):
        mesh.set("filename", "/another/machine/" + Path(mesh.get("filename")).name)
    assert assets.geometry_structure_digest(root) == original
    root.find("joint[@name='gripper_tip_joint']/origin").set("xyz", "0 0 -0.121")
    assert assets.geometry_structure_digest(root) != original


def test_modified_mesh_fails_closed(tmp_path):
    copied = tmp_path / "bench"
    shutil.copytree(
        MODEL.parent, copied, ignore=shutil.ignore_patterns("temp", "calibration-records")
    )
    mesh = copied / "collision-meshes/tip_left_sweep_0.obj"
    mesh.write_bytes(mesh.read_bytes() + b"\n")
    with pytest.raises(ValueError, match="Planning mesh"):
        assets.verify_planning_assets(copied / MODEL.name)


def test_safe_home_uses_command_margin_and_narrowed_limits():
    home = roles.safe_home(MODEL, [0] * 6, limits={"yam_joint4": (-1.45, 1.5708)})
    assert home[1] == pytest.approx(roles.COMMAND_LIMIT_MARGIN_RAD, abs=1e-12)
    assert home[2] == pytest.approx(roles.COMMAND_LIMIT_MARGIN_RAD)
    assert home[0] == home[3] == home[4] == home[5] == 0
    with pytest.raises(ValueError):
        roles.safe_home(MODEL, [0] * 6, limits={"yam_joint4": (0, 1e-5)})


def test_ghost_signature_matches_selected_planning_model(tmp_path):
    report = assets.export_ar_ghost(MODEL, tmp_path)
    assert report["visual_signature"] == assets.visual_signature(MODEL)
    ghost = ET.parse(tmp_path / "openyam-planning-ghost.urdf").getroot()
    source = ET.parse(MODEL).getroot()
    assert assets.geometry_structure_digest(ghost) == assets.geometry_structure_digest(source)
    assert ghost.find("joint[@name='joint7']").get("type") == "fixed"


def test_selected_model_limits_and_names_bind_ghost_signature(tmp_path):
    root = ET.parse(MODEL).getroot()
    joint = root.find("joint[@name='yam_joint4']")
    joint.set("name", "arm/yam_joint4")
    joint.find("limit").set("lower", "-1.45")
    selected = ET.tostring(root, encoding="unicode")
    report = assets.export_ar_ghost(MODEL, tmp_path, model_xml=selected)
    assert report["visual_signature"] != assets.visual_signature(MODEL)
    assert report["visual_signature"] == assets.visual_signature(MODEL, model_xml=selected)
    ghost = ET.parse(tmp_path / "openyam-planning-ghost.urdf").getroot()
    assert ghost.find("joint[@name='arm/yam_joint4']/limit").get("lower") == "-1.45"


def test_gravity_model_preserves_every_joint_and_mass_element():
    source = ET.parse(ROOT / "workspace-config/gravity-model/source.urdf").getroot()
    mass = ET.parse(ROOT / "workspace-config/gravity-model/mass-model.urdf").getroot()
    for link in source.findall("link"):
        for child in list(link):
            if child.tag in {"visual", "collision"}:
                link.remove(child)
    ET.indent(source)
    ET.indent(mass)
    assert ET.tostring(source) == ET.tostring(mass)
    assert not mass.findall(".//mesh")
