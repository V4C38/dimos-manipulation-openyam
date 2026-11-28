# AR fork integration

`vendor/dimos-ar` started as a squashed subtree of upstream
`9e0e103773cea967536534b528512e3c50e7be86`. The scoped update through upstream
`815e959e9e8094e26d81ce246b042df369cd8059` applies the committed delta outside
`clients/specs`. `ar-upstream.json` is the compatibility and provenance record;
its pending validation status must not be represented as a passed gate.

Run `bash tools/setup-integration.sh` for a package-owned Python 3.12 environment.
This installs the pinned UI-less dimOS wheel (the AR fork supplies the interface) and the local fork without writing to `../dimos`.
Use Node 22 for clients. GraspGenX retains its separate Ubuntu GPU lock; no Mac
CPU grasp-inference environment is configured. `tools/start-ar.sh` always selects
that integration interpreter explicitly. Pass normal dimOS arguments and a blueprint;
it does not automatically start hardware. `tools/start-ar-launcher.sh` passes the same
explicit interpreter to the fork launcher startup script; its arguments use the
launcher format (`--blueprint`, `--config`). Neither command is run during setup.

When using the browser launcher on this bench, start it with the measured
workspace profile in its environment. The launcher inherits this value and
passes it to the blueprint when you press Start. From the integration root:

```bash
export OPENYAM_WORKSPACE_CONFIG="$PWD/workspace-config/openyam_bench.json"
export DIMOS_PYTHON="$PWD/.venv-integration/bin/python"
bash vendor/dimos-ar/launcher/scripts/start-launcher.sh
```

Run `python3 tools/ar_upstream.py status` for both revision identities.
After committing all integration changes, update with a full explicit SHA:

```sh
python3 tools/ar_upstream.py update --revision <40-character-upstream-commit>
```

The helper requires a clean worktree, fetches from `ar-upstream`, requires descent
from the baseline, and reports a changed dimOS pin instead of upgrading it. Git
subtree creates its own merge/import commits and preserves fork edits. Conflicts
remain in the index and worktree: resolve and commit them deliberately, then rerun
the same update command to run hydration and validation. No push is performed.
Only a successful full compatibility/integration gate advances the manifest's
validated baseline. Commit that manifest change separately after reviewing evidence.

For cold clones, skip automatic root-origin LFS smudging, configure `ar-upstream`,
fetch the recorded upstream commit, and run:

```sh
python3 tools/ar_upstream.py hydrate
```

The helper fetches upstream-relative LFS paths at the upstream SHA, maps content
into subtree paths, verifies content size and SHA-256, and preserves deliberately
deleted files. Fork-authored LFS identities are fetched from this repository's
`origin`. CI invokes the same helper; nested workflows are not root workflows.
Run `bash tools/run-integration-ci.sh all` for the final fork gate. Individual
`backend`, `launcher`, `core`, and `webxr` selectors share upstream checks.
The root wrapper sets `CI_CLIENT_SCOPE=webxr`, excluding Specs archive/native-metadata
checks and rejecting the Specs selector, as required by root AGENTS.md.

Native runtime model data is independently provisioned by
`tools/prepare-runtime-data.py` from the manifest's exact dimOS commit, including
its `yam_description` and YOLOE LFS archives. Their SHA-256 and byte size are
checked before extraction. Evidence lives at `dimos/data/integration-provenance.json`
inside the selected environment's site-packages. Native macOS data resolution
ignores `XDG_DATA_HOME`, so wrappers explicitly select `VIRTUAL_ENV` as well.
The setup also checks out the pinned dimOS source. GraspGenX installs that
checkout in its isolated environment, and RealSense uses it for the native
camera build. On Ubuntu, install Nix with flake support for the first live
RealSense launch.
This prevents the installed runtime's moving-main fallback clone from supplying
a different physical model. Package-owned XDG cache/data/state directories are
also selected by the wrappers. The original dimOS checkout remains read-only.
