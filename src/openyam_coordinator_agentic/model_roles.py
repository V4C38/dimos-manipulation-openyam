"""Explicit planning, hardware and gravity roles for the calibrated OpenYAM bench."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Mapping, Sequence
import xml.etree.ElementTree as ET

PLANNING_JOINTS = tuple(f"yam_joint{index}" for index in range(1, 7))
COMMAND_JOINTS = tuple(f"arm/{name}" for name in PLANNING_JOINTS)
JOINT_STATE_ALIASES = dict(zip(COMMAND_JOINTS, PLANNING_JOINTS, strict=True))
COMMAND_JOINT_NAMES = dict(zip(PLANNING_JOINTS, COMMAND_JOINTS, strict=True))
# Match the fork's command envelope (soft_joint_limits), including retry/home.
COMMAND_LIMIT_MARGIN_RAD = math.radians(3)


@dataclass(frozen=True)
class ModelRoles:
    """Keep legacy planning geometry separate from movable-jaw motor and mass models."""

    planning_path: Path
    hardware_model: object
    gravity_model: object


def safe_home(
    path: Path,
    reference: Sequence[float],
    *,
    limits: Mapping[str, tuple[float, float]] | None = None,
    margin: float = COMMAND_LIMIT_MARGIN_RAD,
) -> tuple[float, ...]:
    """Clamp the historical home reference to the normal command envelope."""
    if len(reference) != len(PLANNING_JOINTS) or not math.isfinite(margin) or margin < 0:
        raise ValueError("Home requires six joints and a finite nonnegative command margin")
    root = ET.parse(path).getroot()
    result = []
    for name, value in zip(PLANNING_JOINTS, reference, strict=True):
        if not math.isfinite(value):
            raise ValueError("Home joint values must be finite")
        element = root.find(f"joint[@name='{name}']/limit")
        if element is None:
            raise ValueError(f"Missing legacy planning joint: {name}")
        low, high = float(element.get("lower")), float(element.get("upper"))
        if limits and name in limits:
            low, high = max(low, limits[name][0]), min(high, limits[name][1])
        if not math.isfinite(low) or not math.isfinite(high) or low + margin > high - margin:
            raise ValueError(f"Command margin leaves no usable range: {name}")
        result.append(min(max(value, low + margin), high - margin))
    return tuple(result)


def select_model_roles(planning_path: Path, native_robot: object) -> ModelRoles:
    """Select the legacy planner alongside the native motor and mass models.

    Hardware and gravity models remain independent native inputs: neither is
    replaced with the conservative fixed-jaw planning collision geometry.
    """
    from openyam_coordinator_agentic.model_assets import verify_planning_assets

    verify_planning_assets(planning_path)
    hardware_model = getattr(native_robot, "model", None)
    gravity_model = getattr(native_robot, "gravity_model", None)
    if hardware_model is None or gravity_model is None or hardware_model is gravity_model:
        raise ValueError("Native movable-jaw hardware and separate gravity models are required")
    from dataclasses import replace
    import hashlib
    import json

    from dimos.robot.assets.git_cache import GitAssetCache
    from dimos.robot.assets.model import RobotModel
    from dimos.robot.assets.source import RobotDescriptionSource

    storage = planning_path.parent / "gravity-model"
    manifest = json.loads((storage / "manifest.json").read_text())
    source = storage / "source.urdf"
    mass_model = storage / "mass-model.urdf"
    expected = "96cd6085d9e61cbe77b010e083e0f74c52c9c1af6429e2939c4189ebc727ddbf"
    if hashlib.sha256(source.read_bytes()).hexdigest() != expected:
        raise ValueError("Native gravity source differs from the pinned mass-bearing model")
    if hashlib.sha256(mass_model.read_bytes()).hexdigest() != manifest["mass_model_sha256"]:
        raise ValueError("Package-owned gravity model differs from its manifest")
    gravity_model = RobotModel.from_file(mass_model)
    # Keep native managed hardware topology and transforms, but resolve its
    # pinned source lazily into integration-owned storage rather than ~/.cache.
    source_path = hardware_model._source_path
    provider = getattr(source_path, "_robot_description_source", None)
    relative = getattr(source_path, "_robot_description_relative_path", None)
    if provider is not None and relative is not None:
        provider = RobotDescriptionSource(
            provider.url,
            provider.ref,
            git_cache=GitAssetCache(planning_path.parent.parent / ".cache/robot-assets"),
        )
        cache = provider._git_cache
        asset_root = (
            cache.cache_root
            / "sources"
            / cache._source_key(provider.url, provider.ref)
            / cache._repo_slug(provider.url)
        )
        packages = []
        for name, package_path in hardware_model._package_paths:
            package_relative = getattr(package_path, "_robot_description_relative_path", None)
            packages.append(
                (
                    name,
                    asset_root / package_relative if package_relative is not None else package_path,
                )
            )
        # Serialize concrete package-owned paths: native source serialization
        # intentionally discards custom cache roots.
        hardware_model = replace(
            hardware_model,
            _source_path=asset_root / relative,
            _package_paths=tuple(packages),
        )
    return ModelRoles(planning_path, hardware_model, gravity_model)
