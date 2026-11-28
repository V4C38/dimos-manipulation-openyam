"""Observed payloads extend the native worker model without changing its arm."""

import math
import xml.etree.ElementTree as ET

import pytest

from dimos.ar.manipulation.payload import PayloadBox
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import RobotModel


def test_native_payload_attachment_preserves_rotation_joints_and_palm_collisions():
    source = """<robot name="fixture">
      <link name="base"/><link name="palm"/><link name="finger"/>
      <joint name="arm_joint" type="revolute">
        <parent link="base"/><child link="palm"/><axis xyz="0 0 1"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/>
      </joint>
      <joint name="finger_mount" type="fixed">
        <parent link="palm"/><child link="finger"/>
      </joint>
    </robot>"""
    config = RobotModelConfig(
        model=RobotModel.from_urdf_string(source),
        joint_names=["arm_joint"],
        base_link="base",
        collision_exclusion_pairs=[("base", "palm")],
    )
    payload = PayloadBox(
        "object-a",
        4,
        "palm",
        (0.03, 0.08, 0.11),
        (0.01, 0.02, 0.12),
        (0.0, math.pi / 2, math.pi / 3),
        finger_links=("finger",),
    )
    attached = payload.model_config(config)
    root = ET.fromstring(attached.model.load().xml)
    mount = root.find("joint[@name='observed_payload_mount']")
    assert mount is not None
    assert mount.get("type") == "fixed"
    assert mount.find("parent").get("link") == "palm"
    assert mount.find("origin").get("xyz") == "0.01 0.02 0.12"
    assert [float(v) for v in mount.find("origin").get("rpy").split()] == pytest.approx(payload.rpy)
    box = root.find("link[@name='observed_payload_box']/collision/geometry/box")
    assert [float(v) for v in box.get("size").split()] == pytest.approx(payload.size)
    assert attached.joint_names == config.joint_names == ["arm_joint"]
    assert attached.collision_exclusion_pairs == [
        ("base", "palm"),
        ("finger", "observed_payload_box"),
    ]
    assert ("palm", "observed_payload_box") not in attached.collision_exclusion_pairs
    assert "observed_payload" not in config.model.load().xml


def test_committed_sweep_split_preserves_exact_geometry_and_identity_mounts():
    from pathlib import Path

    from dimos.ar.manipulation.payload import split_finger_sweeps
    from openyam_coordinator_agentic.collision_model import model_config

    path = Path(__file__).resolve().parents[1] / "workspace-config/yam_collision.urdf"
    config = model_config(path)
    before = ET.fromstring(config.model.load().xml)
    split, contacts = split_finger_sweeps(config)
    after = ET.fromstring(split.model.load().xml)

    def geometry(root):
        return {
            node.get("name"): ET.tostring(node).strip() for node in root.findall("link/collision")
        }

    assert geometry(after) == geometry(before)
    assert len(contacts) == 2
    palm = after.find("link[@name='gripper']")
    assert not any(node.get("name").startswith("tip_") for node in palm.findall("collision"))
    assert palm.findall("collision"), "Palm CAD must remain checked against the payload"
    for link in contacts:
        joint = after.find(f"joint[@name='{link}_mount']")
        assert joint.get("type") == "fixed"
        assert joint.find("parent").get("link") == "gripper"
        assert joint.find("origin").attrib == {"xyz": "0 0 0", "rpy": "0 0 0"}
    assert split.joint_names == config.joint_names
    again, same_contacts = split_finger_sweeps(split)
    assert again is split and same_contacts == contacts
