# OpenYAM agentic manipulation

External dimOS package for fixed-camera RGB-D perception, checked GraspGenX pick/place,
and exact-pose AR manipulation. Personal calibration and authored collision assets live
in `workspace-config/`. The updatable AR fork lives in `vendor/dimos-ar/`.

## Blueprints

| Name | Function |
| --- | --- |
| `openyam-coordinator-agentic.openyam-ar-bench-scan` | Live WebXR bench scanning with the camera and the arm powered off |
| `openyam-coordinator-agentic.openyam-planner-coordinator-agent` | Native OpenYAM checked planner and agent |
| `openyam-coordinator-agentic.openyam-grasp-graspgenx-agent` | Fixed camera, GraspGenX pick/place and agent |
| `openyam-coordinator-agentic.openyam-ar-intent-agentic` | Task-bound AR manipulation and exact-pose placement |

Hardware starts only on explicit request. The existing `$run-grasp-blueprint` skill
starts the non-AR grasp blueprint on the Ubuntu bench. Do not run hardware-backed
blueprints as a development check.

## Development and ownership

Use the isolated Python 3.12 integration environment and Node 22 for the AR fork.
See [integration setup and upstream updates](integration/README.md) for reproducible
installation, LFS hydration, launcher commands and validation gates.
Use `uv` for Python dependency tooling. The adjacent `../dimos` installation and the
original `../spectacles-dimensional-os` checkout are read-only dependencies. Both the
Mac development checkout and Ubuntu deployment checkout are authorized; changes
belong in this package. Preserve the separately locked Ubuntu GPU environment for
GraspGenX; Mac development must not substitute CPU inference.

`OPENYAM_WORKSPACE_CONFIG` selects the measured bench profile. The planning model,
hardware model and gravity model have separate roles. The calibrated 120 mm TCP
and authored finger collision sweeps must remain intact. Camera calibration is an
explicit operation, never a startup side effect.

## AR behavior

### Scan with the arm powered off

After integration setup, run the camera-only blueprint from the repository root:

```bash
export OPENYAM_WORKSPACE_CONFIG="$PWD/workspace-config/openyam_bench.json"
bash tools/start-ar.sh run openyam-coordinator-agentic.openyam-ar-bench-scan
```

In a second terminal with Node 22 selected, start the WebXR service:

```bash
nvm use 22
cd vendor/dimos-ar/clients/webxr
npm ci
npm run dev -- --host 0.0.0.0
```

Open the HTTPS LAN address printed by Vite on Quest and localize against the
bench AprilTag. Choose **Detect Objects** to scan across the detector's vocabulary
without typing a label, or **Clear** to remove the detected boxes. Hover a box to
view its point cloud. The **Realsense d435i** marker shows depth when hovered and
keeps the overlay visible while selected. The camera-only blueprint needs no CAN
connection or LLM
API key. Stop it before starting a blueprint that also opens the camera.

### Manipulation

Grab an observed box to move and rotate a duplicate. The original box and its
point cloud stay on the workbench. Release the duplicate and hover it for
**Preview** and **Place**. Select the original box to reset the duplicate. Hover
an unmoved box for **Pick Up** and its own **Preview**. Preview plans and animates
the motion. Pick Up lifts the item 10 cm and holds it there. Place submits the
staged pose once, releases the item there, and returns the arm to its home pose.
A failed task attempts a checked return to home when the arm is able to move and
the payload state is known. Robot motion requires checked native plans,
presentation of each final trajectory, and native execution feedback.
The arm's end-effector marker supports manual target planning in either operating mode.

See the [bench notes](ToDo/ToDo.md) for observed lift and release results, measured
placement error, startup and CAN recovery findings, and remaining verification.
