---
name: run-test-simulated
description: Run a requested number of offline OpenYAM pick-and-place simulations for a specified object, optionally replaying saved recordings.
---

Read [the simulated test procedure](../../../docs/simulated-tests.md).
Use the requested object and number of iterations. Use fresh simulated or
recorded observations and the normal spatial command handlers with an
offline backend. Use the WebXR spatial placement fixture for browser input
checks. For recording-based checks, keep object identity, timestamps,
calibration and measured feedback paired.

Always use the browser launcher to start and stop any DimOS blueprint or
WebXR session needed for a simulated run. Run standalone offline replays,
fixtures, and test scripts directly.

Use the bench profile at 75% arm speed for simulated motion.
Use the same 100 mm destination shift, two retries per failed step, checked
return to simulated home, and 25 mm horizontal resting criterion when the
simulation provides resting pose. Count each iteration once and report the
scenario, input and outcome. Label geometry-only replay as such. Keep
simulated commands isolated from the live bench.
