#!/usr/bin/env python3
"""Provision native dimOS model data from the pinned Git/LFS objects in this environment."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Callable

ROOT = Path(__file__).resolve().parents[1]
MODEL_ARCHIVES = {
    "yam_description": "data/.lfs/yam_description.tar.gz",
    "models_yoloe": "data/.lfs/models_yoloe.tar.gz",
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--with-perception", action="store_true", help="Also provision YOLOE weights")
    args = parser.parse_args()
    revision = json.loads((ROOT / "integration/ar-upstream.json").read_text())[
        "required_dimos_revision"
    ]
    # Native macOS data selection precedes XDG_DATA_HOME with VIRTUAL_ENV.
    # This makes native LfsPath use this isolated environment, never a user/base cache.
    os.environ["VIRTUAL_ENV"] = sys.prefix
    from dimos.utils.data import _get_user_data_dir

    data_home = _get_user_data_dir()
    repository = data_home / "repo"
    env = {**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"}

    def git(*args: str, capture: bool = False) -> str:
        result = subprocess.run(
            ["git", "-C", str(repository), *args],
            check=True,
            env=env,
            text=True,
            capture_output=capture,
        )
        return result.stdout.strip() if capture else ""

    from filelock import FileLock

    data_home.mkdir(parents=True, exist_ok=True)
    model_names = MODEL_ARCHIVES if args.with_perception else ("yam_description",)
    with FileLock(data_home / "repo.lock"):
        provision(repository, git, revision)
        verified = {
            name: verify_archive(repository, git, revision, MODEL_ARCHIVES[name])
            for name in model_names
        }

    # Exercise the native extractor, retaining its locking and path behavior.
    from dimos.utils.data import get_data

    for name, record in verified.items():
        record["model_directory"] = str(get_data(name))
    evidence = {"dimos_revision": revision, **verified["yam_description"]}
    if args.with_perception:
        evidence["perception_model"] = verified["models_yoloe"]
    (data_home / "integration-provenance.json").write_text(json.dumps(evidence, indent=2) + "\n")
    print(json.dumps(evidence, indent=2))


def verify_archive(
    repository: Path, git: Callable[..., str], revision: str, path: str
) -> dict[str, str | int]:
    pointer = git("show", f"{revision}:{path}", capture=True)
    fields = dict(line.split(" ", 1) for line in pointer.splitlines()[1:])
    oid = fields["oid"].removeprefix("sha256:")
    archive = repository / path
    prefix = b"version https://git-lfs.github.com/spec/v1\n"
    with archive.open("rb") as stream:
        is_pointer = stream.read(len(prefix)) == prefix
    if is_pointer:
        git("lfs", "fetch", "origin", revision, f"--include={path}", "--exclude=")
        git("lfs", "checkout", path)
    with archive.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    size = archive.stat().st_size
    if size != int(fields["size"]) or digest != oid:
        raise RuntimeError(f"Runtime model archive hash mismatch: {archive}")
    return {"archive": path, "sha256": oid, "bytes": size}


def provision(repository: Path, git: Callable[..., str], revision: str) -> None:
    repository.mkdir(parents=True, exist_ok=True)
    if not (repository / ".git").exists():
        git("init", "-q")
        git("remote", "add", "origin", "https://github.com/dimensionalOS/dimos.git")
    elif (
        git("remote", "get-url", "origin", capture=True)
        != "https://github.com/dimensionalOS/dimos.git"
    ):
        raise RuntimeError(f"Unexpected runtime-data origin: {repository}")
    try:
        current = git("rev-parse", "HEAD", capture=True)
    except subprocess.CalledProcessError:
        current = None
    if current != revision:
        # The native installed-package resolver may have cloned moving main already.
        # This directory belongs solely to this integration environment.
        if current is not None:
            for name in MODEL_ARCHIVES:
                shutil.rmtree(repository / "data" / name, ignore_errors=True)
        git("fetch", "--depth=1", "origin", revision)
    if current != revision:
        git("checkout", "--detach", revision)
    # The isolated GraspGenX worker installs this pinned dimOS checkout as an
    # editable dependency. Keep the source tree present and fetch model LFS
    # objects individually below.
    git("sparse-checkout", "disable")


if __name__ == "__main__":
    main()
