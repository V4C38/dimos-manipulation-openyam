# Way of working

## Investigate and validate

- Reproduce the failure from evidence. Check saved logs, RGB-D frames, measured joint feedback, and known-good behavior before changing the code. Isolate the cause offline with [simulated tests](simulated-tests.md), then use an authorized [physical test](physical-tests.md) for behavior that needs the bench.
- Parallelize independent work with subagents. Give each agent a clear owner, a distinct file or question, and acceptance criteria. Run independent tests and reviews in parallel. Coordinate shared changes, verify combined behavior, and leave live motion and launcher ownership with the designated operator.
- Make repeated checks executable. Reuse existing runners or turn a repeated sequence into a documented script with inputs, assertions, stage timing, and an evidence directory. Keep runs comparable so performance changes can be measured.
- Keep one current batch summary with the build, reproduction command, outcome,
  stage timings, and paths to relevant evidence. Give reviewers and subagents
  the summary and a specific question. Filter logs locally by task or event
  and share the relevant records. Keep raw logs and RGB-D recordings on disk.
- Keep [bench findings and verification status](todo/bench-findings.md) current. Record shared changes that must reach the main ARModule in the [main ARModule fix tracker](MAIN_ARMODULE_FIXES.md), including the owning component, reproduction evidence, and upstream validation status.
- Follow the [review evidence policy](../vendor/dimos-ar/tools/integration-tests/README.md#review-evidence) for output, retention, and publication.

## Protect shared behavior

- Use a single motion policy for each attempt. When a step fails, use its
  existing retry budget and plan from fresh feedback with the same policy.
- Treat expected physical changes, such as a dropped object rolling across the bench, as new input to the next checked action. Reacquire from fresh observations and evaluate reachability and collision at the current position. Distance from the previous observation is irrelevant to retrying a uniquely identified object.
- Reuse the project's shaders, materials, UI components, and interaction patterns. Extend the shared implementation first. Document why a new implementation is needed when the existing one cannot meet the requirement. Exercise the normal browser or host entry point for changes visible to users and capture screenshots for visual changes.
- Show only Idle, Executing, Planning, or Stopped as robot states. Navigation following a path is Executing. Keep task steps, agent voice activity, telemetry availability, and error messages separate from robot state.
- Use supported dimOS interfaces with one owner per concern. Import the installed dimOS dependency and keep this integration's changes in this checkout. Add safeguards, fallbacks, or restart requirements only for a requested behavior or concrete dependency. Keep native navigation independent of advisory AR localization and keep mode and telemetry reports accurate.
- Ship the backend and clients as one version. Update the [protocol specification](../vendor/dimos-ar/dimos-ar/PROTOCOL.md), Python `websocket/protocol.py`, and Core `src/websocket/protocol.ts` together. Keep one protocol and remove superseded paths with the change.
- Follow the fork's [contribution guide](../vendor/dimos-ar/CONTRIBUTING.md) for architecture and scene wiring. Use four-space Python indentation, type annotations, Ruff's 100-character configuration, and strict mypy. Use two-space TypeScript indentation, double quotes, and semicolons. Keep host types and files in PascalCase, properties in camelCase, and protocol field names unchanged.

## ClientCore and Lens Studio

- Author portable Core only in [clients/core/src](../vendor/dimos-ar/clients/core/src). WebXR imports it directly. Keep platform APIs out of Core.
- Before any Lens Studio preparation or editor action, read the [Specs instructions](../vendor/dimos-ar/clients/specs/AGENTS.md) and acquire the Specs idle-lock guard immediately when the work is requested. Edit Lens scenes through Lens Studio MCP tools and keep Lens tests outside `Assets/`.
- After a Core change, run `python3 clients/specs/tools/core_package.py sync` from `vendor/dimos-ar` before validating Specs. Follow the [package workflow](../vendor/dimos-ar/clients/specs/AGENTS.md#specs-core-package-updates). The installed archive is generated and the read-only `check` command needs no editor.

## Commit and review

- During implementation, run a few focused tests that cover the behavior you changed. Broaden testing when the scope, risk, or results warrant it. A full suite can wait until the conversation's implementation work is complete, and small changes may need only focused checks.
- When final validation warrants the full suite, use [the integration gate](../tools/run-integration-ci.sh) with Python 3.12 and Node 22. The [fork gate](../vendor/dimos-ar/launcher/scripts/run-ci.sh) supplies the shared checks, including Specs when applicable. One final checkpoint covers committing and pushing the same changes. If a required gate fails, is interrupted, or is unavailable, hold the code commit and push unless the user explicitly instructs otherwise. Report any omitted or unavailable checks.
- Use short descriptive commit subjects. Describe behavior, verification, and relevant issues in PRs. Inspect GitHub Actions for the exact pushed commit and wait for every required job. If a job fails, diagnose it from its logs and verify the correction. If asked to amend pushed history, use `--force-with-lease`. Verify dependency-fetch changes with a cold cache and simulated transient failures.
- Keep native planning setup in the backend and WebXR CI jobs. Core runs its
  Node gate and the launcher builds its own Python environment. Each still
  runs its full gate on the checked-out revision.
