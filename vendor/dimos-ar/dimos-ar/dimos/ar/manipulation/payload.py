"""Observed rigid payload proxy attached through native robot-model semantics."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import pickle
from typing import Any
import xml.etree.ElementTree as ET

from dimos.robot.assets.model import RobotModel


def split_finger_sweeps(config: Any) -> tuple[Any, tuple[str, ...]]:
    """Move legacy swept meshes into rigid child links without changing geometry.

    Collision elements retain their exact mesh, scale and origin. Pairs inside
    each original rigid link remain excluded, matching its original semantics.
    """
    loaded = config.model.load()
    root = ET.fromstring(loaded.xml)
    contacts: list[str] = []
    exclusions = list(config.collision_exclusion_pairs)
    changed = False
    for parent in list(root.findall("link")):
        parent_name = parent.attrib["name"]
        children: list[str] = []
        for side in ("left", "right"):
            sweeps = [
                collision
                for collision in parent.findall("collision")
                if collision.get("name", "").startswith(f"tip_{side}_sweep_")
            ]
            if not sweeps:
                continue
            if parent_name.endswith(f"__payload_contact_{side}"):
                contacts.append(parent_name)
                continue
            name = f"{parent_name}__payload_contact_{side}"
            if root.find(f"link[@name='{name}']") is not None:
                raise ValueError("payload contact link already exists")
            child = ET.SubElement(root, "link", name=name)
            for collision in sweeps:
                parent.remove(collision)
                child.append(collision)
            joint = ET.SubElement(root, "joint", name=f"{name}_mount", type="fixed")
            ET.SubElement(joint, "parent", link=parent_name)
            ET.SubElement(joint, "child", link=name)
            ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
            contacts.append(name)
            children.append(name)
            changed = True
            exclusions.append((parent_name, name))
        exclusions.extend(
            (first, second) for i, first in enumerate(children) for second in children[i + 1 :]
        )
    if not changed:
        return config, tuple(contacts)
    model = RobotModel.from_urdf_string(
        ET.tostring(root, encoding="unicode"), package_paths=loaded.package_paths
    )
    return config.model_copy(
        update={"model": model, "collision_exclusion_pairs": exclusions}
    ), tuple(contacts)


def retreat_contact_scene(scene: bytes, name: str, contacts: tuple[str, ...]) -> bytes:
    """Scope the released-object finger exceptions to one planner snapshot."""
    obstacles, payload = pickle.loads(scene)
    if payload is not None or not contacts or sum(obstacle.name == name for obstacle in obstacles) != 1:
        raise ValueError("Released object is unavailable for retreat")
    return pickle.dumps((
        [replace(obstacle, touch_links=contacts) if obstacle.name == name else obstacle
         for obstacle in obstacles], None,
    ), protocol=5)


@dataclass(frozen=True)
class PayloadBox:
    object_id: str
    revision: int
    parent_link: str
    size: tuple[float, float, float]
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]
    finger_links: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if (
            not self.object_id
            or self.revision < 0
            or not self.parent_link
            or any(len(v) != 3 for v in (self.size, self.xyz, self.rpy))
            or not all(math.isfinite(x) for v in (self.size, self.xyz, self.rpy) for x in v)
            or any(x <= 0 for x in self.size)
        ):
            raise ValueError("invalid observed payload box")

    def model_config(self, config: Any) -> Any:
        config, sweep_links = split_finger_sweeps(config)
        contact_links = sweep_links or self.finger_links
        root = ET.Element("robot", name="observed_payload")
        link = ET.SubElement(root, "link", name="box")
        geometry = ET.SubElement(ET.SubElement(link, "collision"), "geometry")
        ET.SubElement(geometry, "box", size=" ".join(map(str, self.size)))
        proxy = RobotModel.from_urdf_string(ET.tostring(root, encoding="unicode"))
        model = config.model.with_attached_model(
            proxy,
            parent_link=self.parent_link,
            joint_name="observed_payload_mount",
            prefix="observed_payload_",
            xyz=self.xyz,
            rpy=self.rpy,
        )
        # Only intended finger contacts are excluded. Palm and arm remain checked.
        pairs = [
            *config.collision_exclusion_pairs,
            *((finger, "observed_payload_box") for finger in contact_links),
        ]
        return config.model_copy(update={"model": model, "collision_exclusion_pairs": pairs})


def configure_payload_collision_pairs(world: Any, config: Any) -> None:
    """Enable native payload/robot pairs, including rigidly connected palm links.

    RoboPlan omits same-joint pairs initially. A fixed payload must still collide
    with the palm, so explicitly enable native geometry pairs before applying
    the narrow configured contact exclusions. No distance or support exceptions.
    """
    root = ET.fromstring(config.model.load().xml)
    payload = "observed_payload_box"
    if root.find(f"link[@name='{payload}']") is None:
        return
    scene = getattr(world, "_scene", None)
    if scene is None or not hasattr(scene, "setCollisions"):
        raise ValueError("observed payload requires native collision-pair control")
    excluded = {frozenset(pair) for pair in config.collision_exclusion_pairs}
    for link in root.findall("link"):
        name = link.attrib["name"]
        if name != payload and link.find("collision") is not None:
            scene.setCollisions(name, payload, frozenset((name, payload)) not in excluded)
