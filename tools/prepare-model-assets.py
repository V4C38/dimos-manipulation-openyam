#!/usr/bin/env python3
"""Prepare the pinned native hardware source and matching legacy WebXR asset."""

from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path
import shutil
import subprocess
import tempfile

HARDWARE_URL = "https://github.com/dimensionalOS/dim_description"
HARDWARE_REVISION = "f9853344bbc9fa00aade6ff3ffb7db6532d185e1"


def git(*args: str) -> str:
    return subprocess.check_output(["git", *args], text=True).strip()


def prepare_hardware_source(root: Path, source_checkout: Path | None = None) -> Path:
    """Hydrate a strict committed baseline; an optional local clone stays read-only."""
    from dimos.robot.assets.git_cache import GitAssetCache

    cache = GitAssetCache(root / ".cache/robot-assets")
    key = sha256(f"{HARDWARE_URL}\0{HARDWARE_REVISION}".encode()).hexdigest()[:16]
    target = cache.cache_root / "sources" / key / "dim_description"
    if not target.exists() and source_checkout is not None:
        if git("-C", str(source_checkout), "rev-parse", "HEAD") != HARDWARE_REVISION:
            raise ValueError("Local hardware source must be at the exact pinned revision")
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = Path(tempfile.mkdtemp(prefix="hardware-source-", dir=target.parent))
        try:
            subprocess.run(
                [
                    "git",
                    "clone",
                    "--no-hardlinks",
                    "--no-checkout",
                    str(source_checkout),
                    str(temporary),
                ],
                check=True,
                stdout=subprocess.DEVNULL,
            )
            subprocess.run(
                ["git", "-C", str(temporary), "checkout", "--detach", HARDWARE_REVISION],
                check=True,
                stdout=subprocess.DEVNULL,
            )
            subprocess.run(
                ["git", "-C", str(temporary), "remote", "set-url", "origin", HARDWARE_URL],
                check=True,
            )
            temporary.rename(target)
        finally:
            if temporary.exists():
                shutil.rmtree(temporary)
    if not target.exists():
        target = cache.resolve(HARDWARE_URL, HARDWARE_REVISION)
    if git("-C", str(target), "rev-parse", "HEAD") != HARDWARE_REVISION:
        raise ValueError("Package-owned hardware source is not at the pinned revision")
    return target


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source-checkout",
        type=Path,
        help="Optional read-only committed local hardware model clone",
    )
    parser.add_argument("--workspace-profile", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = prepare_hardware_source(root, args.source_checkout)
    from dimos.robot.manipulators.openyam.config import OPENYAM
    from openyam_coordinator_agentic.collision_model import model_config
    from openyam_coordinator_agentic.config import load_workspace_config
    from openyam_coordinator_agentic.model_assets import prepare_ar_model_asset
    from openyam_coordinator_agentic.model_roles import select_model_roles

    profile = load_workspace_config(
        args.workspace_profile or root / "workspace-config/openyam_bench.json"
    )
    roles = select_model_roles(profile.collision_model, OPENYAM)
    roles.hardware_model.load()  # Resolve meshes in the isolated source, without hardware.
    roles.gravity_model.load()
    # Link-local legacy assets are shared across bench calibrations.
    reference = profile.model_copy(update={"planning_joint_zero_offsets_rad": {}})
    selected = reference.planning_model(model_config(profile.collision_model, robot="arm").model)
    asset = prepare_ar_model_asset(profile.collision_model, selected.load().xml)
    print(f"Hardware model: {source} @ {HARDWARE_REVISION}")
    print(f"WebXR legacy asset: {asset['asset_url']} ({asset['visual_signature']})")


if __name__ == "__main__":
    main()
