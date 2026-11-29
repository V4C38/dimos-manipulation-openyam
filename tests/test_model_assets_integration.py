"""Integration evidence for native model assets; no robot modules are started."""

import importlib.util
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("dimos.ar")
ROOT = Path(__file__).resolve().parents[1]


def test_cold_hardware_cache_uses_committed_local_baseline(tmp_path):
    spec = importlib.util.spec_from_file_location(
        "prepare_model_assets", ROOT / "tools/prepare-model-assets.py"
    )
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    source = ROOT / ".cache/robot-assets/sources/fda783bf1bd92243/dim_description"
    if not source.exists():
        pytest.skip("Pinned source cache unavailable; run tools/prepare-model-assets.py first")
    copied = helper.prepare_hardware_source(tmp_path, source)
    assert copied.is_relative_to(tmp_path)
    assert copied != source
    assert helper.git("-C", str(copied), "rev-parse", "HEAD") == helper.HARDWARE_REVISION
    assert helper.git("-C", str(copied), "remote", "get-url", "origin") == helper.HARDWARE_URL


def test_glb_and_native_runtime_descriptors_have_identical_visual_identity():
    from dimos.ar.manipulation.model import describe_model
    from openyam_coordinator_agentic.collision_model import model_config
    from openyam_coordinator_agentic.config import load_workspace_config
    from openyam_coordinator_agentic.model_assets import prepare_ar_model_asset

    profile = load_workspace_config(ROOT / "workspace-config/openyam_bench.json")
    reference = profile.model_copy(update={"planning_joint_zero_offsets_rad": {}})
    selected = reference.planning_model(model_config(profile.collision_model, robot="arm").model)
    xml = selected.load().xml
    record = prepare_ar_model_asset(profile.collision_model, xml)
    expected = describe_model(xml, record["asset_url"], visual_profile="openyam_legacy")
    data = (ROOT / "workspace-config/ar-assets/openyam-legacy.glb").read_bytes()
    length, kind = struct.unpack_from("<II", data, 12)
    assert kind == 0x4E4F534A
    document = json.loads(data[20 : 20 + length])
    assert (
        document["scenes"][document["scene"]]["extras"]["visual_signature"]
        == expected["visual_signature"]
    )
    assert record["visual_signature"] == expected["visual_signature"]
    names = {node.get("name") for node in document["nodes"]}
    assert {link["name"] for link in expected["links"] if link["bounds"]}.issubset(names)
    public = ROOT / "vendor/dimos-ar/clients/webxr/public/models/openyam-legacy.glb"
    assert public.read_bytes() == data


def test_operational_home_is_inside_fork_command_envelope():
    from dimos.ar.manipulation.model_config import soft_joint_limits, validate_soft_endpoint
    from openyam_coordinator_agentic.collision_model import model_config
    from openyam_coordinator_agentic.config import load_workspace_config
    from openyam_coordinator_agentic.model_roles import safe_home

    profile = load_workspace_config(ROOT / "workspace-config/openyam_bench.json")
    selected = model_config(profile.collision_model, robot="arm")
    selected.model = profile.planning_model(selected.model)
    home = safe_home(
        profile.collision_model, profile.home_joints, limits=profile.planning_joint_limits_rad
    )
    target = dict(zip(selected.joint_names, home, strict=True))
    validate_soft_endpoint(selected, target)
    for name, (lower, upper) in soft_joint_limits(selected).items():
        assert lower <= target[name] <= upper


def test_calibrated_joint_origin_preserves_encoder_limits():
    from openyam_coordinator_agentic.collision_model import model_config
    from openyam_coordinator_agentic.config import load_workspace_config

    profile = load_workspace_config(ROOT / "workspace-config/openyam_bench.json")
    source = model_config(profile.collision_model, robot="arm").model
    nominal = profile.model_copy(update={"planning_joint_zero_offsets_rad": {}})
    raw = ET.fromstring(nominal.planning_model(source).load().xml)
    profile.planning_joint_zero_offsets_rad = {"yam_joint4": -0.32}
    calibrated = ET.fromstring(profile.planning_model(source).load().xml)
    old = raw.find("./joint[@name='arm/yam_joint4']")
    new = calibrated.find("./joint[@name='arm/yam_joint4']")
    old_origin = old.find("origin")
    new_origin = new.find("origin")
    axes = np.fromstring(old.find("axis").get("xyz"), sep=" ")
    old_rotation = Rotation.from_euler("xyz", np.fromstring(old_origin.get("rpy"), sep=" "))
    new_rotation = Rotation.from_euler("xyz", np.fromstring(new_origin.get("rpy"), sep=" "))
    assert np.allclose((old_rotation.inv() * new_rotation).as_rotvec(), -.32 * axes)
    assert new_origin.get("xyz") == old_origin.get("xyz")
    assert new.find("limit").attrib == old.find("limit").attrib
