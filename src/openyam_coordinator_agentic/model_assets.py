"""Verify authored bench geometry and export the matching legacy AR display model."""

from __future__ import annotations

from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
from typing import TYPE_CHECKING
import xml.etree.ElementTree as ET

if TYPE_CHECKING:
    import trimesh


WEBXR_LINK_TRIANGLE_TARGET = 800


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


def _write_asset(path: Path, payload: bytes) -> None:
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temporary:
        target = Path(temporary.name)
        try:
            temporary.write(payload)
            temporary.close()
            target.chmod(0o644)
            target.replace(path)
        finally:
            target.unlink(missing_ok=True)


def _display_scene(root: ET.Element) -> trimesh.Scene:
    import numpy as np
    import open3d as o3d
    from scipy.spatial.transform import Rotation
    import trimesh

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
            mesh = trimesh.util.concatenate(visuals)
            if len(mesh.faces) > WEBXR_LINK_TRIANGLE_TARGET:
                surface = o3d.geometry.TriangleMesh(
                    o3d.utility.Vector3dVector(mesh.vertices),
                    o3d.utility.Vector3iVector(mesh.faces.astype(np.int32)),
                )
                reduced = surface.simplify_quadric_decimation(WEBXR_LINK_TRIANGLE_TARGET)
                mesh = trimesh.Trimesh(np.asarray(reduced.vertices), np.asarray(reduced.triangles))
            scene.add_geometry(mesh, node_name=name, geom_name=name)
    return scene


def prepare_ar_model_asset(path: Path, model_xml: str) -> dict:
    """Bake a low-poly display asset in the selected model's URDF link coordinates."""
    import trimesh

    from dimos.ar.manipulation.model import describe_model

    signature = visual_signature(path, model_xml=model_xml)
    root = ET.fromstring(model_xml)
    for mesh in root.findall(".//mesh"):
        mesh.set("filename", str((path.parent / mesh.get("filename")).resolve()))
    resolved_xml = ET.tostring(root, encoding="unicode")
    asset_url = "/models/openyam-legacy.glb"
    descriptor = describe_model(resolved_xml, asset_url, visual_profile="openyam_legacy")
    storage = path.parent / "ar-assets"
    storage.mkdir(parents=True, exist_ok=True)
    glb = storage / "openyam-legacy.glb"
    metadata = storage / "openyam-legacy.json"
    record = {
        "asset_url": asset_url,
        "model_visual_profile": "openyam_legacy",
        "visual_signature": descriptor["visual_signature"],
        "planning_asset_signature": signature,
        "display_triangle_target_per_link": WEBXR_LINK_TRIANGLE_TARGET,
        "source_model_sha256": sha256(path),
    }
    try:
        cached = json.loads(metadata.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        cached = {}
    if (
        isinstance(cached, dict)
        and all(cached.get(key) == value for key, value in record.items())
        and glb.is_file()
        and sha256(glb) == cached.get("glb_sha256")
    ):
        record = cached
    else:
        scene = _display_scene(root)
        scene.metadata["visual_signature"] = record["visual_signature"]
        scene.metadata["planning_asset_signature"] = signature
        payload = trimesh.exchange.gltf.export_glb(scene)
        record["glb_sha256"] = hashlib.sha256(payload).hexdigest()
        _write_asset(glb, payload)
        _write_asset(metadata, (json.dumps(record, indent=2) + "\n").encode())
    # The Vite public directory is also copied verbatim into production builds.
    public_subdir = Path("vendor/dimos-ar/clients/webxr/public/models")
    public = next(
        (parent / public_subdir for parent in path.parents if (parent / public_subdir).is_dir()),
        None,
    )
    if public is None:
        raise ValueError("Vendored WebXR public model directory is missing")
    served = public / glb.name
    if not served.is_file() or sha256(served) != record["glb_sha256"]:
        _write_asset(served, glb.read_bytes())
    return record
