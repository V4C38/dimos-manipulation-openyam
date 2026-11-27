#!/usr/bin/env python3
"""Manage the committed AR subtree; never touch the source checkout or base dimOS."""

from __future__ import annotations

import argparse
import fnmatch
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "integration/ar-upstream.json"
POINTER = b"version https://git-lfs.github.com/spec/v1\n"


def run(*args: str, capture: bool = False, env: dict[str, str] | None = None) -> str:
    result = subprocess.run(args, cwd=ROOT, check=True, text=True, capture_output=capture, env=env)
    return result.stdout.strip() if capture else ""


def git(*args: str) -> str:
    return run("git", *args, capture=True)


def load() -> dict:
    return json.loads(MANIFEST.read_text())


def pointers(revision: str, prefix: str = "") -> dict[str, tuple[str, int]]:
    """Read small committed blobs in one batch, retaining Git's exact path spelling."""
    listing = subprocess.check_output(
        ["git", "ls-tree", "-r", "--long", "-z", revision, "--", prefix or "."], cwd=ROOT
    )
    candidates = []
    for record in listing.split(b"\0"):
        if not record:
            continue
        metadata, path = record.split(b"\t", 1)
        _, kind, oid, size = metadata.split()
        if kind == b"blob" and int(size) <= 1024:
            candidates.append((os.fsdecode(path), oid))
    payload = subprocess.check_output(
        ["git", "cat-file", "--batch"],
        cwd=ROOT,
        input=b"".join(oid + b"\n" for _, oid in candidates),
    )
    stream = io.BytesIO(payload)
    records = {}
    for path, _ in candidates:
        header = stream.readline().split()
        data = stream.read(int(header[2]))
        stream.read(1)
        if data.startswith(POINTER):
            fields = dict(line.split(" ", 1) for line in data.decode().splitlines()[1:])
            records[path] = (fields["oid"].removeprefix("sha256:"), int(fields["size"]))
    return records


def fetch_lfs(remote: str, revision: str, include: str) -> None:
    """Retry transient LFS transport errors, preserving a failing final result."""
    for attempt in range(4):
        try:
            run("git", "lfs", "fetch", remote, revision, f"--include={include}", "--exclude=")
            return
        except subprocess.CalledProcessError:
            if attempt == 3:
                raise
            time.sleep(2 ** (attempt + 1))


def hydrate(revision: str | None = None, include: str = "*") -> None:
    manifest = load()
    revision = (
        revision or os.environ.get("AR_UPSTREAM_CANDIDATE_REVISION") or manifest["upstream_commit"]
    )
    # Fetching HEAD would use subtree-relative paths, which the upstream server does not own.
    fetch_lfs(manifest["remote"], revision, include)
    upstream = pointers(revision)
    current = {
        path: identity
        for path, identity in pointers("HEAD", manifest["prefix"]).items()
        if any(
            fnmatch.fnmatch(str(Path(path).relative_to(manifest["prefix"])), pattern)
            for pattern in include.split(",")
        )
    }
    storage = Path(git("rev-parse", "--git-common-dir"))
    if not storage.is_absolute():
        storage = ROOT / storage
    missing_fork = False
    for path, identity in current.items():
        relative = str(Path(path).relative_to(manifest["prefix"]))
        if upstream.get(relative) != identity:
            missing_fork = True
    if missing_fork:
        fetch_lfs("origin", "HEAD", f"{manifest['prefix']}/**")
    unchanged_paths = []
    for path, (oid, size) in current.items():
        target = ROOT / path
        source = storage / "lfs/objects" / oid[:2] / oid[2:4] / oid
        # Deliberate working deletions are preserved; a cold clone has pointer files.
        if not target.exists():
            continue
        if not source.exists():
            raise RuntimeError(f"Missing LFS content: {path} ({oid})")
        data = source.read_bytes()
        if len(data) != size or hashlib.sha256(data).hexdigest() != oid:
            raise RuntimeError(f"Invalid LFS content: {path}")
        if target.read_bytes().startswith(POINTER):
            target.write_bytes(data)
        if target.read_bytes().startswith(POINTER):
            raise RuntimeError(f"Unhydrated LFS pointer: {path}")
        # Manual pointer hydration changes file size without updating Git's stat cache.
        # Refresh only when all three blobs match, preserving staged and working edits.
        expected = git("rev-parse", f"HEAD:{path}")
        index_result = subprocess.run(
            ["git", "rev-parse", f":{path}"],
            cwd=ROOT,
            check=False,
            capture_output=True,
            text=True,
        )
        if index_result.returncode:
            continue  # An intentional staged deletion has no stage-zero blob.
        indexed = index_result.stdout.strip()
        filtered = git("hash-object", f"--path={path}", str(target))
        if indexed == expected == filtered:
            unchanged_paths.append(path)
    if unchanged_paths:
        run("git", "add", "--", *unchanged_paths)


def update(revision: str) -> None:
    if git("status", "--porcelain"):
        raise RuntimeError(
            "Update requires a clean integration worktree, including untracked files"
        )
    manifest = load()
    run("git", "fetch", manifest["remote"], revision)
    resolved = git("rev-parse", "FETCH_HEAD^{commit}")
    if resolved != revision:
        raise RuntimeError("--revision must be the full explicit upstream commit SHA")
    run("git", "merge-base", "--is-ancestor", manifest["upstream_commit"], resolved)
    requirement = git("show", f"{resolved}:.dimos-revision")
    if requirement != manifest["required_dimos_revision"]:
        raise RuntimeError(
            f"Upstream dimOS requirement changed to {requirement}; explicitly review the environment pin first"
        )
    # A conflict exits here with index and working files intact for deliberate resolution.
    env = {**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"}
    run("git", "subtree", "merge", f"--prefix={manifest['prefix']}", "--squash", resolved, env=env)
    hydrate(resolved)
    run(
        "bash",
        "tools/run-integration-ci.sh",
        "all",
        env={**os.environ, "AR_UPSTREAM_CANDIDATE_REVISION": resolved},
    )
    # Only a successful full gate advances the validated baseline.
    manifest["upstream_commit"] = resolved
    manifest["upstream_tree"] = git("rev-parse", f"{resolved}^{{tree}}")
    manifest["validation"] = {"status": "passed", "validated_upstream_commit": resolved}
    MANIFEST.write_text(json.dumps(manifest, indent=2) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status")
    command = sub.add_parser("update")
    command.add_argument("--revision", required=True)
    command = sub.add_parser("hydrate")
    command.add_argument("--include", default="*")
    args = parser.parse_args()
    if args.command == "status":
        manifest = load()
        print(
            json.dumps(
                {
                    **manifest,
                    "integration_revision": git("rev-parse", "HEAD"),
                    "worktree": git("status", "--short"),
                },
                indent=2,
            )
        )
    elif args.command == "hydrate":
        hydrate(include=args.include)
    else:
        update(args.revision)


if __name__ == "__main__":
    main()
