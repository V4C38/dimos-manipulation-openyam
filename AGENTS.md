# Repository instructions

Read the relevant guides before starting work.

- [Way of working](docs/way-of-working.md) covers delegation, architecture,
  UI and protocol conventions, repository boundaries, validation, and Git.
- [Simulated tests](docs/simulated-tests.md) covers offline tests, saved
  bench-data replay, and the integration gate. Investigate and simulate first
  whenever practical.
- [Physical tests](docs/physical-tests.md) covers authorized bench control,
  reset, torque shutdown, batch timing, and per-run evidence.
- [Main ARModule fix tracker](docs/MAIN_ARMODULE_FIXES.md) records integration
  changes that need to reach the main repository.
- [Bench findings](ToDo/ToDo.md) records results, remaining work, and evidence.

Expect real-world tracking error. Give physical motion generous arrival
tolerances and judge the next action from fresh feedback at the attained
state. Expected physical deviations are part of normal operation. Attempt
the next action when actual conditions support it, and report failure if the
action fails. Honor collision clearance, motor protection, and emergency stops.

The user grants standing authorization for Git operations. Follow their
current instructions on what to commit, push, or change in another repository.
