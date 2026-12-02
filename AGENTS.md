# Repository instructions

Backward compatibility is not planned or supported. Remove legacy paths when
replacing behavior rather than maintaining compatibility implementations.

Read the relevant guides before starting work.

- [Way of working](docs/way-of-working.md) covers delegation, architecture,
  UI and protocol conventions, repository boundaries, validation, and Git.
- [Simulated tests](docs/simulated-tests.md) covers offline tests, saved
  bench-data replay, and the integration gate. Investigate and simulate first
  whenever practical.
- [Physical tests](docs/physical-tests.md) covers authorized bench control,
  reset, torque shutdown, batch timing, and per-run evidence.
- [Arm safety](docs/safety.md) covers supported shutdown and thermal protection.
- [Workspace](docs/workspace/bench.md) covers the active bench profile.
- [Physical test skill](.agents/skills/run-test-physical/SKILL.md) and
  [simulated test skill](.agents/skills/run-test-simulated/SKILL.md) run requested test batches.
- [dimOS AR fork](docs/dimos-ar.md) explains the integration and upstream ownership.
- [Main ARModule fix tracker](docs/MAIN_ARMODULE_FIXES.md) records integration
  changes that need to reach the main repository.
- [Bench findings](docs/todo/bench-findings.md) records results, remaining work, and evidence.

A direct request or goal to run physical tests authorizes the bench runs needed
for that request. If workspace clearance is uncertain, capture and inspect a
fresh image directly from the bench camera before starting the powered blueprint.

Never add or tighten an application-level gate that refuses, delays, or
disables an arm action unless the repository owner explicitly requests that
specific gate. Audit existing gates for a recovery path. Preserve the native
controller's emergency stops, motor protection, and collision checks.

The reset position is the supported position for routine torque shutdown.
**WebXR Reset is the only arm reset command.** A commanded Reset supersedes
active work, opens the gripper in place regardless of payload state, confirms
the opening, then requests the native return to Reset. Payload status,
workbench visibility, and set-down planning must never block commanded Reset.
Start recovery immediately after a failure or interruption away from Reset.
If a controlled stop blocks movement, use WebXR Resume when permitted and
continue the pending recovery.
No on-site operator is available. Wait for Reset to complete before routine
shutdown through the launcher. Honor emergency
stops and controller protection immediately. Follow the shutdown
procedure in [Arm safety](docs/safety.md#supported-shutdown).

Expect real-world tracking error. Give physical motion generous arrival
tolerances and judge the next action from fresh feedback at the attained
state. Expected physical deviations are part of normal operation. Attempt
the next action when actual conditions support it, and report failure if the
action fails. Honor collision clearance, motor protection, and emergency stops.

The user grants standing authorization for Git operations. Commit and push
only when the user asks. See the [dimOS AR fork guide](docs/dimos-ar.md) for
changes that also apply to the main ARModule repository.
