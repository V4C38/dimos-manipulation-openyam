"""Exercise updater transactions with real local subtree repositories, without hardware."""

import importlib.util
import json
from pathlib import Path
import subprocess

import pytest

SPEC = importlib.util.spec_from_file_location(
    "ar_upstream", Path(__file__).resolve().parents[1] / "tools/ar_upstream.py"
)
ar = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ar)


def command(root, *args):
    return subprocess.check_output(args, cwd=root, text=True).strip()


def initialize(path):
    path.mkdir()
    command(path, "git", "init", "-q")
    command(path, "git", "config", "user.name", "Updater Test")
    command(path, "git", "config", "user.email", "updater@example.invalid")


def commit(path, message):
    command(path, "git", "add", ".")
    command(path, "git", "commit", "-qm", message)
    return command(path, "git", "rev-parse", "HEAD")


@pytest.fixture
def repositories(tmp_path, monkeypatch):
    upstream = tmp_path / "upstream"
    root = tmp_path / "integration"
    initialize(upstream)
    initialize(root)
    (upstream / ".dimos-revision").write_text("pinned-runtime\n")
    (upstream / "shared.txt").write_text("baseline\n")
    (upstream / "independent.txt").write_text("baseline\n")
    baseline = commit(upstream, "Baseline")
    (root / "root.txt").write_text("integration\n")
    commit(root, "Root")
    command(root, "git", "remote", "add", "ar-upstream", str(upstream))
    command(
        root,
        "git",
        "subtree",
        "add",
        "--prefix=vendor/dimos-ar",
        str(upstream),
        baseline,
        "--squash",
    )
    (root / "integration").mkdir()
    manifest = root / "integration/ar-upstream.json"
    manifest.write_text(
        json.dumps(
            {
                "upstream_commit": baseline,
                "required_dimos_revision": "pinned-runtime",
                "remote": "ar-upstream",
                "prefix": "vendor/dimos-ar",
                "validation": {"status": "pending"},
            }
        )
    )
    commit(root, "Manifest")
    monkeypatch.setattr(ar, "ROOT", root)
    monkeypatch.setattr(ar, "MANIFEST", manifest)
    monkeypatch.setattr(ar, "hydrate", lambda revision: None)
    real_run = ar.run
    calls = []

    def run(*args, **kwargs):
        if args[0] == "bash":
            assert kwargs["env"]["AR_UPSTREAM_CANDIDATE_REVISION"] == command(
                root, "git", "rev-parse", "FETCH_HEAD^{commit}"
            )
            calls.append(args)
            return ""
        return real_run(*args, **kwargs)

    monkeypatch.setattr(ar, "run", run)
    return upstream, root, manifest, calls


def test_update_retains_local_modification_and_records_after_gate(repositories):
    upstream, root, manifest, calls = repositories
    (root / "vendor/dimos-ar/shared.txt").write_text("local feature\n")
    commit(root, "Local feature")
    (upstream / "independent.txt").write_text("upstream update\n")
    revision = commit(upstream, "Update")
    ar.update(revision)
    assert (root / "vendor/dimos-ar/shared.txt").read_text() == "local feature\n"
    assert (root / "vendor/dimos-ar/independent.txt").read_text() == "upstream update\n"
    assert json.loads(manifest.read_text())["validation"]["validated_upstream_commit"] == revision
    assert calls == [("bash", "tools/run-integration-ci.sh", "all")]


def test_update_conflict_is_visible_without_advancing_baseline(repositories):
    upstream, root, manifest, calls = repositories
    before = manifest.read_text()
    (root / "vendor/dimos-ar/shared.txt").write_text("local feature\n")
    commit(root, "Local feature")
    (upstream / "shared.txt").write_text("upstream feature\n")
    revision = commit(upstream, "Conflicting update")
    with pytest.raises(subprocess.CalledProcessError):
        ar.update(revision)
    assert "<<<<<<<" in (root / "vendor/dimos-ar/shared.txt").read_text()
    assert command(root, "git", "diff", "--name-only", "--diff-filter=U")
    assert manifest.read_text() == before
    assert not calls


def test_changed_dimos_requirement_does_not_merge(repositories):
    upstream, root, manifest, calls = repositories
    before = command(root, "git", "rev-parse", "HEAD")
    (upstream / ".dimos-revision").write_text("different-runtime\n")
    revision = commit(upstream, "Runtime change")
    with pytest.raises(RuntimeError, match="requirement changed"):
        ar.update(revision)
    assert command(root, "git", "rev-parse", "HEAD") == before
    assert not calls


def test_dirty_worktree_does_not_fetch(repositories):
    _, root, _, _ = repositories
    (root / "untracked.txt").write_text("dirty\n")
    with pytest.raises(RuntimeError, match="clean integration"):
        ar.update("a" * 40)


@pytest.mark.parametrize("failures", [2, 4])
def test_lfs_fetch_retries_transient_errors_and_propagates_exhaustion(monkeypatch, failures):
    calls = []
    sleeps = []

    def run(*args):
        calls.append(args)
        if len(calls) <= failures:
            raise subprocess.CalledProcessError(1, args)
        return ""

    monkeypatch.setattr(ar, "run", run)
    monkeypatch.setattr(ar.time, "sleep", sleeps.append)
    if failures == 4:
        with pytest.raises(subprocess.CalledProcessError):
            ar.fetch_lfs("ar-upstream", "pinned-sha", "assets/**")
    else:
        ar.fetch_lfs("ar-upstream", "pinned-sha", "assets/**")
    assert len(calls) == min(failures + 1, 4)
    assert sleeps == [2, 4, 8][: len(calls) - 1]
    assert all(
        call
        == ("git", "lfs", "fetch", "ar-upstream", "pinned-sha", "--include=assets/**", "--exclude=")
        for call in calls
    )


def test_committed_pointer_catalog_preserves_paths_and_ignores_worktree(repositories):
    upstream, _, _, _ = repositories
    path = "assets/name with\nnewline.bin"
    asset = upstream / path
    asset.parent.mkdir()
    asset.write_text(
        "version https://git-lfs.github.com/spec/v1\noid sha256:" + "a" * 64 + "\nsize 42\n"
    )
    revision = commit(upstream, "Pointer fixture")
    ar.git("fetch", "ar-upstream", revision)
    asset.write_text("uncommitted source asset")
    assert ar.pointers(revision) == {path: ("a" * 64, 42)}


def test_validation_hydration_uses_candidate_without_changing_baseline(monkeypatch):
    fetches = []
    monkeypatch.setenv("AR_UPSTREAM_CANDIDATE_REVISION", "candidate-sha")
    manifest = {
        "remote": "ar-upstream",
        "upstream_commit": "validated-baseline",
        "prefix": "vendor/dimos-ar",
    }
    monkeypatch.setattr(ar, "load", lambda: manifest)
    monkeypatch.setattr(ar, "fetch_lfs", lambda *args: fetches.append(args))
    monkeypatch.setattr(ar, "pointers", lambda *args: {})
    monkeypatch.setattr(ar, "git", lambda *args: ".git")
    ar.hydrate()
    assert fetches == [("ar-upstream", "candidate-sha", "*")]
    assert manifest["upstream_commit"] == "validated-baseline"


def test_hydration_refreshes_clean_stats_and_preserves_staged_edits(tmp_path, monkeypatch):
    root = tmp_path / "integration"
    initialize(root)
    command(root, "git", "lfs", "install", "--local")
    prefix = "vendor/dimos-ar"
    path = f"{prefix}/assets/fixture.bin"
    asset = root / path
    asset.parent.mkdir(parents=True)
    (root / ".gitattributes").write_text("*.bin filter=lfs diff=lfs merge=lfs -text\n")
    asset.write_bytes(b"committed asset")
    revision = commit(root, "LFS baseline")
    manifest = root / "manifest.json"
    manifest.write_text(
        json.dumps({"upstream_commit": revision, "remote": "ar-upstream", "prefix": prefix})
    )
    monkeypatch.setattr(ar, "ROOT", root)
    monkeypatch.setattr(ar, "MANIFEST", manifest)
    monkeypatch.setattr(ar, "fetch_lfs", lambda *args: None)
    asset.write_bytes(subprocess.check_output(["git", "show", f"HEAD:{path}"], cwd=root))
    ar.hydrate()
    assert asset.read_bytes() == b"committed asset"
    assert command(root, "git", "status", "--short", "--", prefix) == ""
    asset.write_bytes(b"staged fork asset")
    command(root, "git", "add", "--", path)
    indexed = command(root, "git", "rev-parse", f":{path}")
    asset.write_bytes(b"unstaged work")
    ar.hydrate()
    assert asset.read_bytes() == b"unstaged work"
    assert command(root, "git", "rev-parse", f":{path}") == indexed
    command(root, "git", "rm", "--cached", "-f", "--", path)
    ar.hydrate()
    assert asset.read_bytes() == b"unstaged work"
    assert command(root, "git", "diff", "--cached", "--name-status", "--", path).startswith("D\t")
