# OpenYAM agentic manipulation

External dimOS package for fixed-camera RGB-D perception, checked GraspGenX pick/place,
and exact-pose AR manipulation. Personal calibration and authored collision assets live
in `docs/workspace/`. The updatable AR fork lives in `vendor/dimos-ar/`.

## Blueprint

`openyam-coordinator-agentic.openyam-ar-intent-agentic` provides task-bound AR
manipulation, exact-pose placement, and workbench scanning.

## Setup

Run `bash tools/setup-integration.sh` with Python 3.12 and Node 22. The setup
uses the pinned dimOS revision and local AR fork. GraspGenX uses its separate
locked Ubuntu GPU environment. Ubuntu RealSense startup requires Nix with
flake support.

For a cold clone, skip Git LFS smudging, configure `ar-upstream` using the
repository in `integration/ar-upstream.json`, fetch its recorded commit and
run `python3 tools/ar_upstream.py hydrate`. The same tool provides `status`
and `update --revision <full-sha>`. Run `bash tools/run-integration-ci.sh all`
for the integration gate. See [dimOS AR](docs/dimos-ar.md) for fork ownership and updates.

Start the browser launcher from the repository root:

```bash
export OPENYAM_WORKSPACE_CONFIG="$PWD/docs/workspace/openyam_bench.json"
export DIMOS_PYTHON="$PWD/.venv-integration/bin/python"
export XDG_DATA_HOME="${XDG_DATA_HOME:-$PWD/.cache/data}"
bash vendor/dimos-ar/launcher/scripts/start-launcher.sh
```

Read the [bench setup](docs/workspace/bench.md), [physical test procedure](docs/physical-tests.md),
[simulated test procedure](docs/simulated-tests.md), and [arm safety guide](docs/safety.md).

`OPENYAM_WORKSPACE_CONFIG` selects the measured bench profile. The planning model,
hardware model and gravity model have separate roles. The calibrated 120 mm TCP
and authored finger collision sweeps must remain intact. Camera calibration is an
explicit operation, never a startup side effect.

## AR behavior

### Bench camera and startup

Use the [physical test procedure](docs/physical-tests.md) to capture and
calibrate the bench with the arm powered off. Start the intent blueprint in
the browser launcher using the bench CAN source. Live startup enables the
arm. Open the launcher-provided WebXR address and localize against the bench
AprilTag. **Detect Objects** scans the workbench. Hover an observed box to
view its point cloud or the **Realsense d435i** marker to view depth.

The running blueprint also exposes the read-only `get_workbench_camera_frame`
RPC on `DenseObjectSceneRegistrationModule`. It returns a fresh JPEG and
capture timestamp. One WebXR session serves the entire powered batch.

### Manipulation

Grab an observed box to move and rotate a duplicate. The original box and its
point cloud stay on the workbench. Release the duplicate and hover it for
**Preview** and **Place**. Select the original box to reset the duplicate. Hover
an unmoved box for **Pick Up** and its own **Preview**. Preview plans and animates
the motion. Pick Up lifts the item 10 cm and holds it there. Place submits the
staged pose once, releases the item there, and returns the arm to its home pose.
Place checks the drop site in the planning RGB-D frame and uses that decision
through transfer, descent, and release at the selected destination.
A failed task attempts a checked return to home when the arm is able to move and
the payload state is known. Robot motion requires checked native plans,
presentation of each final trajectory, and native execution feedback.
The arm's end-effector marker supports manual target planning in either operating mode.

See the [bench notes](docs/todo/bench-findings.md) for observed lift and release results, measured
placement error, startup and CAN recovery findings, and remaining verification.
