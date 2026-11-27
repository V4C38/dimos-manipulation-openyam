"""Verify authored bench geometry and export the matching legacy AR display model."""

from __future__ import annotations

from copy import deepcopy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def geometry_structure_digest(root: ET.Element) -> str:
    """Hash all topology, transforms and geometry independently of mesh path spelling."""
    normalized = deepcopy(root)
    for mesh in normalized.findall(".//mesh"):
        mesh.set("filename", Path(mesh.get("filename", "")).name)
    return hashlib.sha256(ET.tostring(normalized)).hexdigest()


def verify_planning_assets(path: Path) -> dict:
    """Fail closed on edited URDFs, authored sweeps or manufacturer meshes."""
    manifest = json.loads(path.with_suffix(".manifest.json").read_text())
    if sha256(path) != manifest["model_sha256"]:
        raise ValueError("Planning URDF does not match its manifest")
    root = ET.parse(path).getroot()
    if geometry_structure_digest(root) != manifest["geometry_structure_sha256"]:
        raise ValueError("Planning model geometry or structure changed")
    if manifest.get("finger_extension_m") != 0.020:
        raise ValueError("Authored 20 mm fingertip extension is required")
    records = {
        **{f"collision-meshes/{name}": value for name, value in manifest["mesh_sha256"].items()},
        **{
            f"manufacturer-meshes/{name}": value
            for name, value in manifest["manufacturer_mesh_sha256"].items()
        },
    }
    for relative, expected in records.items():
        asset = path.parent / relative
        if sha256(asset) != expected:
            raise ValueError(f"Planning mesh does not match its manifest: {relative}")
    for mesh in root.findall(".//mesh"):
        relative = mesh.get("filename", "")
        if relative not in records:
            raise ValueError(f"Unrecorded planning mesh: {relative}")
    return manifest


def visual_signature(path: Path, *, model_xml: str | None = None) -> str:
    manifest = verify_planning_assets(path)
    record = {
        key: manifest[key]
        for key in ("geometry_structure_sha256", "mesh_sha256", "manufacturer_mesh_sha256")
    }
    if model_xml is not None:
        record["selected_model_structure_sha256"] = geometry_structure_digest(
            ET.fromstring(model_xml)
        )
    return hashlib.sha256(json.dumps(record, sort_keys=True).encode()).hexdigest()


def export_ar_ghost(path: Path, output: Path, *, model_xml: str | None = None) -> dict:
    """Export the selected planning topology, without managed-model jaw corrections.

    Mesh paths are absolute local assets for the AR asset packer to ingest; the
    stable signature is independent of those resolved paths. Pass the live
    materialized model XML to include selected limits and native joint names.
    """
    signature = visual_signature(path, model_xml=model_xml)
    root = ET.parse(path).getroot() if model_xml is None else ET.fromstring(model_xml)
    for mesh in root.findall(".//mesh"):
        mesh.set("filename", str((path.parent / mesh.get("filename")).resolve()))
    output.mkdir(parents=True, exist_ok=True)
    ghost = output / "openyam-planning-ghost.urdf"
    ET.indent(root)
    ghost.write_text(ET.tostring(root, encoding="unicode") + "\n")
    record = {
        "schema_revision": 1,
        "visual_signature": signature,
        "topology": "legacy-fixed-jaw",
        "tcp_m": 0.120,
        "collision_fingertip_extent_m": 0.1668425,
        "source_model_sha256": sha256(path),
        "ghost_sha256": sha256(ghost),
    }
    (output / "openyam-planning-ghost.json").write_text(json.dumps(record, indent=2) + "\n")
    return record


def prepare_ar_model_asset(path: Path, model_xml: str) -> dict:
    """Bake the actual selected legacy model to WebXR's served GLB asset.

    All vertices are baked in URDF link coordinates. The legacy visual profile
    therefore requires no managed-model root correction. Native describe_model
    provides the same visual signature used by ARManipulationRuntime.
    """
    import shutil

    import numpy as np
    from scipy.spatial.transform import Rotation
    import trimesh

    from dimos.ar.manipulation.model import describe_model

    verify_planning_assets(path)
    root = ET.fromstring(model_xml)
    for mesh in root.findall(".//mesh"):
        mesh.set("filename", str((path.parent / mesh.get("filename")).resolve()))
    resolved_xml = ET.tostring(root, encoding="unicode")
    asset_url = "/models/openyam-legacy.glb"
    descriptor = describe_model(resolved_xml, asset_url, visual_profile="openyam_legacy")
    scene = trimesh.Scene()
    for link in root.findall("link"):
        visuals = []
        for visual in link.findall("visual"):
            element = visual.find("geometry/mesh")
            if element is None:
                raise ValueError("Legacy planning model requires authored mesh visuals")
            mesh = trimesh.load_mesh(element.get("filename"), force="mesh")
            mesh.apply_scale([float(v) for v in element.get("scale", "1 1 1").split()])
            origin = visual.find("origin")
            if origin is not None:
                transform = np.eye(4)
                transform[:3, :3] = Rotation.from_euler(
                    "xyz", [float(v) for v in origin.get("rpy", "0 0 0").split()]
                ).as_matrix()
                transform[:3, 3] = [float(v) for v in origin.get("xyz", "0 0 0").split()]
                mesh.apply_transform(transform)
            visuals.append(mesh)
        if visuals:
            name = link.get("name")
            scene.add_geometry(trimesh.util.concatenate(visuals), node_name=name, geom_name=name)
    scene.metadata["visual_signature"] = descriptor["visual_signature"]
    scene.metadata["planning_asset_signature"] = visual_signature(path, model_xml=model_xml)
    storage = path.parent / "ar-assets"
    storage.mkdir(parents=True, exist_ok=True)
    glb = storage / "openyam-legacy.glb"
    glb.write_bytes(trimesh.exchange.gltf.export_glb(scene))
    record = {
        "asset_url": asset_url,
        "model_visual_profile": "openyam_legacy",
        "visual_signature": descriptor["visual_signature"],
        "planning_asset_signature": scene.metadata["planning_asset_signature"],
        "glb_sha256": sha256(glb),
        "source_model_sha256": sha256(path),
    }
    (storage / "openyam-legacy.json").write_text(json.dumps(record, indent=2) + "\n")
    # The Vite public directory is also copied verbatim into production builds.
    public = path.parent.parent / "vendor/dimos-ar/clients/webxr/public/models"
    if not public.is_dir():
        raise ValueError("Vendored WebXR public model directory is missing")
    shutil.copyfile(glb, public / glb.name)
    return record
