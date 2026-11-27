# Integration validation

Development environment: macOS arm64, Python 3.12.12, Node 22.22.1. The isolated
integration environment installs dimOS `28dc6f2714484f9011218f3667007d740215d358`
and the local editable fork/package. The imported committed AR baseline is
`9e0e103773cea967536534b528512e3c50e7be86` (subtree import merge `462f944`).

Completed checks:

- Package acceptance suite: 71 passed, including actual blueprint dependency
  resolution, one execution owner, movement-tool inventory, publication races,
  command fencing, payload persistence, native payload collision behavior,
  exact trajectory previews, transform composition and presentation timeout.
- Fork backend: 1,129 passed, four tests deferred to its explicit native mock
  contract. Ruff and strict mypy passed across 74 source files.
  The explicit native mock contract then passed all four tests, and the camera
  calibration tools passed four tests.
- Launcher gate: 306 passed, two skipped; lint, types and static checks passed.
- WebXR gate: 395 unit tests and 11 browser scenarios passed; production build
  passed. The focused production placement scenario was repeated after task
  outcome UI changes and verifies actual XR input, rotated staging, explicit
  Place, at least 900 ms of rendered preview, terminal notification and no
  duplicate submission from a second Place press.
- Cold clone: 40 upstream LFS binaries hydrated and checksum verified from an
  independent empty cache. Nine updater tests include retained local edits,
  intentional visible conflicts, explicit pin changes and transient fetch errors.
- `uv pip check` reports a compatible combined installed dependency graph.

Core passed 644 tests and its type check; one Core architecture test still
requires native metadata for the two spatial source files. The fresh Specs gate
reports the Core archive stale and stops before host tests.

The full check pass on 2026-11-27 recovered the local CLAD distribution into
package-owned ignored storage (`.cache/ls515-runtime`), cloning the licensed
5.15.4 app without changing the original installation. The known pre-main
Rosetta hang was diagnosed from a process sample and bypassed with
`ROSETTA_DISABLE_AOT=1`. The editor loaded CLAD515 and briefly started MCP, but
then exited during the fork project import. macOS launchd reported termination
`(2, 11, 11)` (signal 11); MCP connections and the prescribed
`core_package.py sync` could not complete. The archive and native metadata were
not fabricated. The idle guard was released. Native package parity remains
blocked by this editor crash; the manifest's validated baseline remains unset.

The fresh review also fixed and tested:

- Native worker serialization now carries measured gains and package-owned
  hardware/gravity model definitions into a fresh worker process.
- Updater validation and build information use the candidate upstream revision
  while the validated manifest remains unchanged until successful validation.
- LFS hydration refreshes clean index stat data without overwriting staged or
  working edits or staged deletions. Forty binaries passed a fresh cold clone.
- The production browser fixture uses a stable capability selector instead of
  a constructor name that minification changes.

Fresh logs: `.cache/check-pass-package-final.log`,
`.cache/check-pass-backend.log`, `.cache/check-pass-launcher.log`,
`.cache/check-pass-core.log`, `.cache/check-pass-specs.log`,
`.cache/check-pass-webxr.log`, and `.cache/check-pass-webxr-final-fixed.log`.
The final production browser run passed all 11 scenarios and artifact checks,
including `source_unchanged: true`, after the fixture fix and source freeze.
Its evidence is under
`vendor/dimos-ar/Review Data/webxr/2026-11-27T12-39-46-603Z-99165/`.

The final `bash tools/run-integration-ci.sh all` passed package/backend/native
mock/launcher stages and stopped at the single Core metadata failure. Specs was
checked independently and reported the stale archive; WebXR was validated with
its separate complete job. Local detailed
reports live under `vendor/dimos-ar/Review Data/` and `.cache/`; generated reports
are ignored by Git. The browser placement screenshot is
`vendor/dimos-ar/Review Data/webxr/playwright/spatial-placement.png`.

No hardware validation was performed. Registration, RGB-D geometry, unloaded TCP
arrival and contact checks on the attended Ubuntu bench remain separately
requested deployment work. The original AR checkout and base dimOS checkout
were not edited.

## WebXR-only delivery scope

The user subsequently excluded all Specs client work and validation in root
`AGENTS.md`. Specs archive parity, native metadata and Lens Studio availability
are therefore outside delivery acceptance. The historical native failures above
remain evidence of those attempts, not WebXR blockers. Root CI now runs backend,
launcher, Core and WebXR jobs; only the Core test that requires Specs native
metadata is excluded. Metadata-parser unit tests remain enabled. These scope-only
CI changes were not rerun locally before the explicitly requested commit/push.
