import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock
from zipfile import ZipFile

import pytest

import webxr_build_cache as cache
from armodule import ProcessManager


@pytest.fixture
def checkout(tmp_path, monkeypatch):
    root = tmp_path / "integration-checkout" / "vendor" / "dimos-ar"
    webxr, core = root / "clients" / "webxr", root / "clients" / "core"
    inputs = {
        webxr / "index.html": "<html></html>",
        webxr / "src" / "App.ts": "export const version = 1;",
        webxr / "public" / "marker.json": "{}",
        webxr / "package-lock.json": "{}",
        webxr / "node_modules" / "dependency" / "index.js": "export const value = 1;",
        core / "src" / "Client.ts": "export const client = 1;",
        core / "node_modules" / "types" / "index.d.ts": "export const value: number;",
        root.parent.parent / "integration" / "ar-upstream.json": '{"upstream_commit":"abc"}',
    }
    for path, content in inputs.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
    tools = {}
    for name in ("node", "npm"):
        binary = tmp_path / name
        binary.write_text(name)
        tools[name] = str(binary)
    monkeypatch.setattr(cache.shutil, "which", lambda name, *, path: tools[name])
    metadata = {"revision": "head", "dirty": ""}
    userconfig = tmp_path / "home.npmrc"

    def probe(argv, _cwd, _env):
        if argv[0] == "git":
            return metadata["revision" if argv[1] == "rev-parse" else "dirty"]
        if argv[1] == "config":
            return f"userconfig={userconfig}"
        return "22.0"

    monkeypatch.setattr(cache, "_probe", probe)
    inputs[userconfig] = "loglevel=error"
    userconfig.write_text(inputs[userconfig])
    return root, {"XDG_CACHE_HOME": str(tmp_path / "cache"), "NODE_ENV": "production"}, inputs, metadata


def test_fingerprint_covers_sources_installed_packages_and_environment(checkout):
    root, env, inputs, metadata = checkout
    initial = cache.build_fingerprint(root, env)
    assert initial is not None
    for path, content in inputs.items():
        path.write_text(content + "\n")
        assert cache.build_fingerprint(root, env) != initial
        path.write_text(content)
    for key in ("VITE_FEATURE", "AR_UPSTREAM_CANDIDATE_REVISION", "NODE_ENV", "npm_config_script_shell"):
        assert cache.build_fingerprint(root, {**env, key: "changed"}) != initial
    metadata["dirty"] = " M launcher/app/armodule.py"
    assert cache.build_fingerprint(root, env) != initial
    metadata["dirty"] = ""
    metadata["revision"] = "next"
    assert cache.build_fingerprint(root, env) != initial


def test_fingerprint_ignores_only_client_generated_outputs(checkout):
    root, env, _, _ = checkout
    initial = cache.build_fingerprint(root, env)
    for name in ("dist", "node_modules/.vite", "node_modules/.vite-temp"):
        generated = root / "clients" / "webxr" / name
        generated.mkdir()
        (generated / "asset.js").write_text("runtime output")
    assert cache.build_fingerprint(root, env) == initial


def test_build_archive_rejects_hash_changes_and_outside_paths(tmp_path):
    destination = tmp_path / "dist"
    destination.mkdir()
    (destination / "index.html").write_bytes(b"verified output")
    artifact = tmp_path / "cache.zip"
    assert cache.publish_build(artifact, destination, "one")
    assert cache.read_build(artifact, "two") is None
    assert list(cache.read_build(artifact, "one").values()) == [b"verified output"]
    with ZipFile(artifact) as archive:
        manifest = json.loads(archive.read("webxr-build-manifest.json"))
    with ZipFile(artifact, "w") as archive:
        archive.writestr("webxr-build-manifest.json", json.dumps(manifest))
        archive.writestr("index.html", b"replaced output")
    assert cache.read_build(artifact, "one") is None
    manifest["files"]["../escape"] = manifest["files"]["index.html"]
    with ZipFile(artifact, "w") as archive:
        archive.writestr("webxr-build-manifest.json", json.dumps(manifest))
        archive.writestr("index.html", b"verified output")
        archive.writestr("../escape", b"verified output")
    assert cache.read_build(artifact, "one") is None


def test_build_archive_rejects_group_writable_cache(tmp_path):
    destination = tmp_path / "dist"
    destination.mkdir()
    (destination / "index.html").write_bytes(b"verified output")
    artifact = tmp_path / "cache.zip"
    assert cache.publish_build(artifact, destination, "one")
    artifact.chmod(0o660)
    assert cache.read_build(artifact, "one") is None


@pytest.mark.asyncio
async def test_production_build_is_reused_and_corruption_rebuilds(tmp_path, checkout):
    root, build_env, _, _ = checkout

    async def build(argv, _label, _failure, *, env):
        assert "DIMOS_WEBXR_RUN_DIST" not in env
        assert "OPENYAM_SCAN_EVIDENCE_DIR" not in env
        assert "OPENYAM_WORKSPACE_CONFIG" not in env
        dist = Path(argv[argv.index("--outDir") + 1])
        (dist / "assets").mkdir()
        (dist / "assets" / "client.js").write_bytes(b"const client = true;")
        (dist / "index.html").write_bytes(b'<script src="assets/client.js"></script>')

    owner = SimpleNamespace(root=root, _append_log=Mock(), _run_webxr_command=AsyncMock(side_effect=build))
    for index in range(3):
        dist = tmp_path / f"run-{index}"
        dist.mkdir()
        if index == 2:
            cache.cache_path(root, build_env).write_bytes(b"truncated")
        await ProcessManager._build_webxr(owner, {
            **build_env,
            "DIMOS_WEBXR_RUN_DIST": str(dist),
            "OPENYAM_SCAN_EVIDENCE_DIR": str(tmp_path / f"scans-{index}"),
            "OPENYAM_WORKSPACE_CONFIG": str(tmp_path / f"workspace-{index}.json"),
        })
        assert (dist / "assets" / "client.js").read_bytes() == b"const client = true;"
    assert owner._run_webxr_command.await_count == 2
    assert any("Reusing verified" in call.args[0] for call in owner._append_log.call_args_list)
