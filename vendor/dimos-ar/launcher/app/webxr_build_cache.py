"""Verify reusable WebXR production assets without booting the robot backend."""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import stat
import subprocess
import tempfile
from pathlib import Path, PurePosixPath
from zipfile import ZIP_STORED, BadZipFile, ZipFile

_MANIFEST = "webxr-build-manifest.json"
_GENERATED = frozenset({".vite", ".vite-temp"})
_RUN_ENVIRONMENT = frozenset({
    "DIMOS_WEBXR_RUN_DIST", "OPENYAM_SCAN_EVIDENCE_DIR", "OPENYAM_WORKSPACE_CONFIG",
})
_SCHEMA = 2


def build_environment(env: dict[str, str]) -> dict[str, str]:
    return {key: value for key, value in env.items() if key not in _RUN_ENVIRONMENT}


def _file_digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _tree_files(root: Path, excluded: frozenset[str] = frozenset()) -> list[Path]:
    if not root.is_dir():
        return []
    files = []
    for path in sorted(root.iterdir()):
        if path.name in excluded:
            continue
        if path.is_symlink() or path.is_file():
            files.append(path)
        elif path.is_dir():
            files.extend(_tree_files(path))
        else:
            raise OSError("Unsupported WebXR build input")
    return files


def _probe(argv: list[str], cwd: Path, env: dict[str, str]) -> str:
    result = subprocess.run(
        argv, cwd=cwd, env=env, check=True, stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL, text=True, timeout=5,
    )
    return result.stdout.strip()


def build_fingerprint(root: Path, env: dict[str, str]) -> str | None:
    """Include actual installed package contents as well as npm's declarations."""
    digest = hashlib.sha256()

    def add(value: object) -> None:
        digest.update(json.dumps(value, sort_keys=True, separators=(",", ":")).encode())
        digest.update(b"\0")

    clients = root / "clients"
    webxr, core = clients / "webxr", clients / "core"
    folders = (webxr, core)
    roots = tuple(folder.resolve() for folder in folders)
    try:
        if not (webxr / "node_modules").is_dir() or any(
            env.get(key) for key in ("NODE_PATH", "NODE_OPTIONS", "ESBUILD_BINARY_PATH")
        ):
            return None
        add((_SCHEMA, str(root.resolve()), env))
        tool_path = env.get("PATH", os.defpath)
        for name in ("node", "npm"):
            executable = shutil.which(name, path=tool_path)
            if executable is None:
                return None
            binary = Path(executable).resolve()
            add((name, executable, str(binary), _file_digest(binary)))
            add(_probe([executable, "--version"], webxr, env))
            if name == "npm":
                package = binary.parent.parent
                if (package / "package.json").is_file():
                    for path in _tree_files(package):
                        if path.is_symlink() and not path.resolve().is_relative_to(package):
                            return None
                        add((path.relative_to(package).as_posix(), _file_digest(path)))
                configs = _probe([executable, "config", "get", "userconfig", "globalconfig"], webxr, env)
                for setting in configs.splitlines():
                    key, separator, value = setting.partition("=")
                    if separator and key in {"userconfig", "globalconfig"} and value:
                        path = Path(value)
                        add((key, value, _file_digest(path) if path.is_file() else None))
        try:
            revision = _probe(["git", "rev-parse", "--short", "HEAD"], root, env)
            dirty = _probe(
                ["git", "--no-optional-locks", "status", "--porcelain"], root, env,
            )
            add((revision, bool(dirty)))
        except (OSError, subprocess.SubprocessError):
            add(None)

        manifest = root.parent.parent / "integration" / "ar-upstream.json"
        add(_file_digest(manifest) if manifest.is_file() else None)
        for folder in folders:
            add(folder.name)
            files = _tree_files(folder, frozenset({"node_modules", "dist"}))
            files += _tree_files(folder / "node_modules", _GENERATED)
            for path in files:
                relative = path.relative_to(folder).as_posix()
                if path.is_symlink():
                    target = path.resolve(strict=True)
                    if not target.is_file() or not any(target.is_relative_to(root) for root in roots):
                        # Linked packages outside these build inputs need a normal build.
                        return None
                    add((relative, os.readlink(path), _file_digest(target)))
                else:
                    add((relative, _file_digest(path)))
        return digest.hexdigest()
    except (OSError, RuntimeError, subprocess.SubprocessError):
        return None


def cache_path(root: Path, env: dict[str, str]) -> Path:
    base = Path(env["XDG_CACHE_HOME"]) if env.get("XDG_CACHE_HOME") else (
        Path(env.get("HOME") or Path.home()) / ".cache"
    )
    checkout = hashlib.sha256(os.fsencode(root.resolve())).hexdigest()
    return base / "dimos" / "webxr" / f"{checkout}.zip"


def read_build(cache: Path, fingerprint: str) -> dict[PurePosixPath, bytes] | None:
    """Verify one complete generation without writing into a cancellable run."""
    try:
        metadata = cache.lstat()
        if (
            not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.getuid()
            or metadata.st_mode & (stat.S_IWGRP | stat.S_IWOTH)
        ):
            return None
        with ZipFile(cache) as archive:
            manifest = json.loads(archive.read(_MANIFEST))
            if not isinstance(manifest, dict) or manifest.get("fingerprint") != fingerprint:
                return None
            files = manifest.get("files")
            if not isinstance(files, dict) or "index.html" not in files:
                return None
            members = archive.namelist()
            if len(members) != len(files) + 1 or set(members) != files.keys() | {_MANIFEST}:
                return None
            output = {}
            for name, expected in files.items():
                relative = PurePosixPath(name)
                if (
                    relative.is_absolute() or ".." in relative.parts
                    or not relative.parts or relative.as_posix() != name
                    or "\\" in name or name == _MANIFEST
                ):
                    return None
                data = archive.read(name)
                if hashlib.sha256(data).hexdigest() != expected:
                    return None
                output[relative] = data
    except (OSError, KeyError, ValueError, BadZipFile, RuntimeError):
        return None
    return output


def publish_build(cache: Path, dist: Path, fingerprint: str) -> bool:
    """Publish only a successful full build, atomically across launcher instances."""
    files = _tree_files(dist)
    if dist / "index.html" not in files or any(path.is_symlink() for path in files):
        return False
    cache.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(dir=cache.parent, prefix=".webxr-")
    os.close(fd)
    try:
        with ZipFile(temporary, "w", compression=ZIP_STORED) as archive:
            digests = {}
            for path in files:
                name = path.relative_to(dist).as_posix()
                if name == _MANIFEST:
                    return False
                data = path.read_bytes()
                archive.writestr(name, data)
                digests[name] = hashlib.sha256(data).hexdigest()
            archive.writestr(_MANIFEST, json.dumps({"fingerprint": fingerprint, "files": digests}))
        os.replace(temporary, cache)
        return True
    finally:
        Path(temporary).unlink(missing_ok=True)
