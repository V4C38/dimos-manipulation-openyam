"""Observed rigid payload proxy attached through native robot-model semantics."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import pickle
from typing import Any
import xml.etree.ElementTree as ET

from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.assets.model import RobotModel

_PAYLOAD_LINK = "observed_payload_box"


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


def retreat_contact_scene(
    scene: bytes, name: str, contacts: tuple[str, ...], *, expected: Obstacle | None = None,
) -> bytes:
    """Scope the released-object finger exceptions to one planner snapshot."""
    obstacles, payload = pickle.loads(scene)
    matching = [obstacle for obstacle in obstacles if obstacle.name == name]
    if payload is not None or not contacts or len(matching) != 1:
        raise ValueError("Released object is unavailable for retreat")
    if expected is not None and (matching[0] != expected or matching[0].pose.ts != expected.pose.ts):
        raise ValueError("Released object geometry changed before retreat")
    return pickle.dumps((
        [replace(obstacle, touch_links=contacts) if obstacle.name == name else obstacle
         for obstacle in obstacles], None,
    ), protocol=5)


def extend_released_retreat(target: PoseStamped) -> PoseStamped:
    """Give a checked release retreat up to the transit tracking allowance."""
    return PoseStamped(
        frame_id=target.frame_id,
        position=target.position + target.orientation.rotate_vector(Vector3(0, 0, 0.025)),
        orientation=target.orientation,
    )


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
            *((finger, _PAYLOAD_LINK) for finger in contact_links),
        ]
        return config.model_copy(update={"model": model, "collision_exclusion_pairs": pairs})


def supports_preview_payload_overlay(config: Any) -> bool:
    """The advisory world must already have the collision links of the carried model."""
    split, _ = split_finger_sweeps(config)
    return split is config and ET.fromstring(config.model.load().xml).find(
        f"link[@name='{_PAYLOAD_LINK}']"
    ) is None


def install_preview_payload(world: Any, payload: PayloadBox, carried_model: Any) -> None:
    """Attach the exact box to RoboPlan's live TCP frame in a serialized preview worker."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    from dimos.manipulation.planning.world.roboplan_world import roboplan_core

    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("xyz", payload.rpy).as_matrix()
    transform[:3, 3] = payload.xyz
    world._scene.addBoxGeometry(
        _PAYLOAD_LINK,
        payload.parent_link,
        roboplan_core.Box(*payload.size),
        transform,
        np.array([1.0, 0.0, 0.0, 1.0]),
    )
    configure_payload_collision_pairs(world, carried_model)


def remove_preview_payload(world: Any) -> None:
    world._scene.removeGeometry(_PAYLOAD_LINK)


def configure_payload_collision_pairs(world: Any, config: Any) -> None:
    """Enable native payload/robot pairs, including rigidly connected palm links.

    RoboPlan omits same-joint pairs initially. A fixed payload must still collide
    with the palm, so explicitly enable native geometry pairs before applying
    the narrow configured contact exclusions. No distance or support exceptions.
    """
    root = ET.fromstring(config.model.load().xml)
    payload = _PAYLOAD_LINK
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
