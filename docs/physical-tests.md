# Physical tests

Use the physical arm when the user has authorized bench testing. Work through
the [simulated test guide](simulated-tests.md) first for checks that can run
offline. Group the remaining checks into one active bench session so startup,
localization, capture, and shutdown serve the whole batch.

## Physical run procedure

1. With torque off, start the [camera-only bench scan](../README.md#scan-with-the-arm-powered-off). Run the
   [AprilTag calibration script](../workspace-config/calibrate_workspace.py)
   against the live camera namespace using a copy of the bench profile.
   Use a Python environment with DimOS, OpenCV, and `pyrealsense2` installed.
   Set `CAMERA_NAMESPACE` to the prefix shown by the camera topic mapping
   for `color_image` and `camera_info` (typically `dimos` for the native
   bench scan). Require a valid tag pose before starting the motion blueprint.

   ```bash
   SETUP="$(mktemp -d)"
   PROFILE="$SETUP/profile.json"
   cp workspace-config/openyam_bench.json "$PROFILE"
   "$CALIBRATION_PYTHON" workspace-config/calibrate_workspace.py \
     --config "$PROFILE" --source-namespace "$CAMERA_NAMESPACE" --apply \
     >"$SETUP/calibration.log" 2>&1
   ```

2. Create `runs/run-id-<UTC timestamp>-<scenario>/` at the repository root.
   Save the calibration log, calibrated profile, run logs, camera images,
   and `summary.md` there for other agents. Keep the folder and record the
   reason if setup fails. Use the saved profile for the remainder of the run
   and start the passive CAN observer before enabling motion.
3. Release the camera from the camera-only stream. Start the
   `openyam-coordinator-agentic.openyam-ar-intent-agentic` blueprint with
   the calibrated profile via `OPENYAM_WORKSPACE_CONFIG`. Resolve relative
   asset paths against the original profile directory before launching
   with a profile saved in the run folder.
   Open the actual WebXR app and verify localization and supported reset
   position from fresh feedback. Use its controls or their normal command
   handlers throughout, including detection, box grab and drag, **Place**,
   and checked reset. Reuse the client connection.
4. Set the target label or label regex and iteration count as run inputs.
   For the apple test, use `^apple$` and ten iterations. Record both inputs
   in `summary.md`.

For each iteration:

1. Detect the configured object using fresh camera data.
2. Select its bounding box and drag it 10 cm to a clear destination.
3. Release the dragged box and select **Place**.
4. Wait for the matched pickup and placement result and capture the object
   on camera.
5. Return the arm to its supported reset position. If Place already
   returned it there, verify reset from fresh joint feedback.

Retry a recoverable failed operation up to twice after its initial attempt,
within the same iteration. A successful retry resumes at the next operation.
Retry a detection miss at detection and an IK or missing grasp pose failure
at Place. Refresh invalidated prerequisites and check the measured arm,
object, and gripper state before retrying. If both retries fail, record one
failed iteration, return to reset, verify home, and advance. Failures without
arm motion count toward the iteration total. Halt on uncertain physical
effects, lost feedback, or failure to verify reset.

Honor motor protection and emergency stops throughout the batch. On a
protection stop, halt the batch and follow the controller's permitted
recovery. If checked reset is blocked, disable torque at the attained pose.

Stop the blueprint and verify torque off after every batch, including a
failed or interrupted run. Record the shutdown in the summary.

## WebXR placement batch runner

The runner opens the WebXR app in Chromium with an emulated headset and live
camera input. It uses the WebXR Reset control when verified home feedback is
unavailable and the current state admits checked reset. It retries Place
from the existing staged box while its source and target revisions remain
valid. When prerequisites change, it obtains a fresh detection and restages.

Prepare a local JSON configuration with the following fields.

| Field | Value |
| --- | --- |
| `output` | New output directory inside the run folder |
| `webxr_url` | HTTPS origin of the local WebXR installation |
| `live_color_file`, `camera_pose_file` | Live camera JSON and calibrated pose JSON |
| `group`, `home_joints` | Manipulator group and reset joint values by joint name in radians |
| `attempts` | One entry per requested run with unique `id`, object-label regex `target`, and XYZ `shift_m` |
| `attempts[].initial_try` | Optional next try number when resuming an interrupted iteration after verifying it is safe to continue |
| `attempts[].authorization` | `{"mode":"workspace","min_m":[...],"max_m":[...]}` for checked XYZ bounds |
| `attempts[].alternatives` | Optional array of additional `shift_m` and `authorization` pairs with checked workspace bounds |
| `attempts[].preferred_destination_m` | Optional XYZ point used to rank the checked 10 cm destinations by distance |

File paths are relative to the configuration. Keep bench-specific settings in
the local configuration. Run with the project's Node version and the WebXR
dependencies installed.

```bash
node tools/run-webxr-bench.mjs "$CONFIG"             # Advisory Preview only
node tools/run-webxr-bench.mjs "$CONFIG" --execute   # Authorized physical batch
```

The runner connects and localizes once. Its stdout and `batch.jsonl` record
stage events. Its atomic `summary.json` records task IDs, outcomes, home
feedback, and interruptions. Report completed iterations in the run summary
and retain motion-bearing attempt counts as diagnostics.
Workspace alternatives take the first configured 10 cm shift that keeps the
fresh detection and destination inside checked bounds, or the valid shift
closest to the optional preferred destination. Use a region that can
accommodate both directions. After a loaded-path planning failure without
arm motion, prefer a different checked destination on the next try when
one is available. Press Place directly. Native motion starts
when its checked plan is admitted and the executed preview runs alongside it.
An explicit advisory Preview sends no motion.
After Place reports completion, measure the resting object with a fresh scan
and save the synchronized RGB-D evidence for replay. Score placement against
the 10 mm horizontal criterion. If a measured miss leaves the object within
30 mm of the original destination and inside the checked workspace, use an
available retry to place it at that same destination.
Stop the blueprint and turn off the motors when the runner exits.

Generate a compact batch report from the saved backend and control logs.
Optional RGB-D capture directories can be indexed without decoding all frames.
Add `--export-frames` to save image pairs at indexed stages.

```bash
.venv-integration/bin/python tools/summarize-webxr-bench.py \
  --batch "$BATCH" --backend "$BACKEND_LOG" --rgbd "$RGBD_DIR"
```

## Save evidence

Give each iteration and its retries separate evidence under the run directory.
Keep failed and incomplete iterations for replay.

```text
runs/run-id-<UTC timestamp>-<scenario>/
  calibration.log
  profile.json
  batch.jsonl
  summary.md
  attempts/01/
    notes.md
    logs/
    images/
    rgbd/
    stage-index.json
```

Keep client, launcher, and backend logs for the attempt. Save RGB images,
synchronized RGB-D samples, raw depth with its units and precision, capture
timestamps, and camera intrinsics. Keep 16-bit depth PNGs when exporting
millimetre depth for inspection. Index the relevant captures against events
such as detection, plan, motion, contact, release, and reset. If one capture
stream serves the batch, reference the shared recording and each attempt's time
range in its index.

On Linux SocketCAN, start the passive observer before launching the bench
sequence and keep it running through final blueprint shutdown.

```bash
.venv-integration/bin/python tools/capture-openyam-can-stop.py \
  --interface can0 --output "$BATCH/can-stop.jsonl"
```

Wait for the observer's ready message before the batch. Stop the observer
after blueprint shutdown and save the recorded motor IDs. Its output proves
which disable commands reached the bus. Verify the arm is supported and the
motors are no longer holding as a separate check.

In each attempt's notes, record what happened, the failed stage or observed
result, relevant timings, retry count, and measured reset outcome. Summarize
the batch and verified motor shutdown in `summary.md`. Link durable findings
from [the bench tracker](../ToDo/ToDo.md).

## Position and contact checks

Measured stationary task arrival and the tail of a released manual move
allow 25 mm position and 8° orientation error. A placement uses the measured
payload transform and checks release height separately within 10 mm of the
planned height. Log measured placement error independently of controller
completion for bench scoring.

At stationary apple contact, evaluate fit against the calibrated jaw opening
and check the real closing sweep. A fit inside that opening can proceed when
both pads reach the apple and the sweep is clear, including when it exceeds
the conservative padded approach envelope. The loaded lift still checks
whether the grip holds. Collision, motor protection, and E-stop checks
continue to apply.
