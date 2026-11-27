#!/usr/bin/env python3
"""Provision native dimOS model data from the pinned Git/LFS objects in this environment."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Callable

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = "data/.lfs/yam_description.tar.gz"


def main() -> None:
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
    with FileLock(data_home / "repo.lock"):
        provision(repository, git, revision)
    pointer = git("show", f"{revision}:{ARCHIVE}", capture=True)
    fields = dict(line.split(" ", 1) for line in pointer.splitlines()[1:])
    oid = fields["oid"].removeprefix("sha256:")
    archive = repository / ARCHIVE
    if archive.read_bytes().startswith(b"version https://git-lfs.github.com/spec/v1\n"):
        git("lfs", "fetch", "origin", revision, f"--include={ARCHIVE}", "--exclude=")
        git("lfs", "checkout", ARCHIVE)
    data = archive.read_bytes()
    if len(data) != int(fields["size"]) or hashlib.sha256(data).hexdigest() != oid:
        raise RuntimeError(f"Runtime model archive hash mismatch: {archive}")
    # Exercise the native extractor, retaining its locking and path behavior.
    from dimos.utils.data import get_data

    model = get_data("yam_description")
    evidence = {
        "dimos_revision": revision,
        "archive": ARCHIVE,
        "sha256": oid,
        "bytes": len(data),
        "model_directory": str(model),
    }
    (data_home / "integration-provenance.json").write_text(json.dumps(evidence, indent=2) + "\n")
    print(json.dumps(evidence, indent=2))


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
            shutil.rmtree(repository / "data/yam_description", ignore_errors=True)
        git("fetch", "--depth=1", "origin", revision)
        git("sparse-checkout", "init", "--no-cone")
        git("sparse-checkout", "set", "--no-cone", f"/{ARCHIVE}", "/.gitattributes", "/.lfsconfig")
        git("checkout", "--detach", revision)


if __name__ == "__main__":
    main()
