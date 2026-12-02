# Physical tests

A direct request or goal to run physical tests authorizes the required bench
runs. If workspace clearance is uncertain, capture and inspect a fresh image
with the RealSense before starting the powered blueprint.
The image should cover the work area. The full arm may be outside the camera
frame. Work through
the [simulated test guide](simulated-tests.md) first for checks that can run
offline. Group the remaining checks into one active bench session so startup,
localization, capture, and shutdown serve the whole batch.

## Physical run procedure

**Every physical test run ends at the verified Reset position with the
gripper open, whether it succeeds, fails, is cancelled, or is stopped.**
Stop issuing placement commands and request WebXR Reset immediately when a
run ends. Verify fresh settled Reset feedback before routine torque shutdown.
If native protection or a real obstruction prevents movement, report the
interruption immediately and keep recovery controls and CAN monitoring active.

When the last client disconnects, the native controller confirms the stop
and starts the 30-second automatic Reset timer, including after a manual move.
An existing idle timer or a Reset already in progress stays active.

Always manage the intent blueprint and the WebXR service through the browser
launcher. Start the launcher using the repository setup, then use its controls
for blueprint startup and shutdown. Run supporting calibration, observation,
and batch scripts against the launcher-managed session.

The reset position is the supported position for routine torque shutdown.
**WebXR Reset is the only arm reset command.** All recovery is remote. No
on-site operator is available.
See [arm safety](safety.md#supported-shutdown).

1. Create a run folder under `tests/recordings/` and copy the bench profile.
   Resolve relative asset paths and the GraspGenX runtime environment against
   the original profile directory. The default environment there is
   `temp/graspgenx-venv`.
   With torque off, run the [AprilTag calibration script](workspace/calibrate_workspace.py)
   directly against the RealSense. Inspect the saved image for clearance.
   Use a Python environment with OpenCV, SciPy, and `pyrealsense2` installed.

   ```bash
   "$CALIBRATION_PYTHON" docs/workspace/calibrate_workspace.py \
     --config "$PROFILE" --direct-camera --image "$BATCH/preflight.jpg" \
     --optical-pose "$BATCH/camera-pose.json" --apply \
     >"$BATCH/calibration.log" 2>&1
   ```

2. Start the passive CAN observer. Set `OPENYAM_WORKSPACE_CONFIG` to the
   calibrated profile before starting the launcher. Select the intent
   blueprint and bench CAN interface, then start it. Live startup enables
   the arm and starts the camera and WebXR in the same blueprint.
3. Open WebXR and localize once. Keep the same client connected across all
   iterations, retries, and resets. Reconnect only if the connection is
   lost and recovery requires it. Save the profile, images, logs, and a
   `summary.md` in the run folder.
4. Use the bench profile at 75% arm speed. Set the target label or label regex and iteration count as run inputs.
   For the apple test, use `^apple$` and ten iterations. Record both inputs
   in `summary.md`.

For each iteration:

1. Detect the configured object using fresh camera data.
2. Select its bounding box and drag it 10 cm to a clear destination.
3. Release the dragged box and select **Place**.
4. Wait for the matched pickup and placement result and capture the object
   on camera.
5. With a calibrated Ready preset, verify the arm settles at Ready with open
   jaws and continue from that pose if the next motion is admitted within
   30 seconds. On expiry, the native arm runtime uses the checked Reset
   recovery. Without a Ready preset, verify the existing post-placement Reset.
   Use WebXR **Reset** for interruption recovery, cooldown when needed, and
   final shutdown. A commanded Reset opens the gripper in place, verifies open
   jaws, then requests the native collision-checked return.

Retry a recoverable failed operation up to twice after its initial attempt,
within the same iteration. A successful retry resumes at the next operation.
If the gripper reports fully closed during pickup and reopens successfully,
make a checked upward move of up to 8 cm, capped by the configured lift
distance, then a checked horizontal move of up to 8 cm away from the
camera-to-object sightline, without moving toward the camera. If the longer
path cannot be planned, try 5 cm; if neither plan moves, scan from the
attained pose. Capture a fresh
synchronized RGB-D pair, run object detection again, and plan a new grasp
while keeping the original placement destination. If the jaws close fully
after the lift, reuse the attained clearance or lift only enough to reach it,
then rescan and retry in the same Place request. A dropped apple can roll.
Reacquire a unique fresh detection of the requested object anywhere in the
camera view, including well away from the old grasp. The next grasp and
transport use normal workspace and collision checks from the new source.
If the retry cannot plan a pregrasp from the attained clearance and has
made no approach motion, it tries one checked sightline-clearing move
of up to 5 cm at that height. It rescans from the new pose before planning
the remaining grasp attempt.
The pickup workflow allows an initial grasp and two grasp retries per Place
request. Pregrasp planning has its own two retries before each grasp attempt.
If the first scan after a failed close or lost lift misses the object, try a
short checked retraction at the attained height and capture fresh RGB-D again.
Use up to two retries for each recoverable substep. Detection, staging,
pregrasp, grasp, loaded lift, preplace, placement approach, release, and
resting-position verification have separate budgets. A recoverable loaded-lift
arrival miss retries the same lift target from fresh attained feedback while the
grip remains established. It does not consume a grasp retry. A completed Place that misses the resting
position criterion can use up to two corrections toward the original target.
Exhaustion of a native substep ends the iteration.
Manual WebXR Place uses the same pickup retry workflow. After a recoverable
planning failure, it rescans from the attained pose. After contact or a
supported release, it clears the camera view before rescanning. These paths
preserve the original placement target.
Retry a detection miss at detection and a pregrasp IK or missing grasp pose
failure at pregrasp. Refresh invalidated prerequisites and check the measured arm,
object, and gripper state before retrying. If both retries fail, record one
failed iteration, use WebXR **Reset**, verify home with open jaws from fresh
feedback, and start the next iteration. Apply this sequence to
every failed step, including payload verification and failures without motion.
A matched task with an uncertain effect, or a sent Place whose terminal receipt
times out, ends that slot. Record the uncertainty, command Reset even if the
arm appears parked, and verify fresh open-jaw Reset feedback before starting
the next slot with a fresh observation. Keep unresolved recovery, a changed
control connection, contradictory task identity, and operator interruption
visible as batch interruptions.
Follow controller protection and emergency stops during the checked return.

If a failure or interruption leaves the arm away from Reset, stop placements
and command WebXR **Reset** immediately. Prioritize recovery over logging and diagnosis. If the interruption disconnects the last client and triggers a
controlled stop, reconnect to the same WebXR session. If protection has latched
a stop, use **Resume** when the controller allows it, then continue **Reset**.
An ordinary confirmed Stop does not require Resume. If native recovery is blocked, report the
reason and keep WebXR recovery available.
Follow [Arm safety](safety.md#supported-shutdown) for recovery and
shutdown.

## WebXR placement batch runner

After camera calibration and workspace inspection, use the physical supervisor
with an idle browser launcher configured for the run's workspace profile.

```bash
node tools/run-physical-bench.mjs "$CONFIG"
```

The supervisor uses the launcher controls for startup and shutdown. It starts
the CAN observer and synchronized RGB-D recorder, then passes the launcher
WebXR URL to the batch runner. It saves logs and captures beside the input
configuration, including `resolved-config.json` and `supervisor.jsonl`.
The default launcher is `http://127.0.0.1:8790/`. Pass a different local
launcher URL as the second argument. Set `OPENYAM_BENCH_CAN_INTERFACE` if
the bench uses an interface other than `can0`.

The supervisor requires fresh joint and open-gripper feedback from the same
native runtime before stopping the blueprint. The launcher confirms supported
Reset again through the native controller and quiesces in place. If the
launcher is lost, the supervisor can request WebXR Reset at the last
launcher-issued endpoint after confirming the original runtime identity.
Keep the recovery service and passive recordings available until recovery
and motor-disable evidence are verified.

If a stale controller prevents startup or owns the bench camera, verify the
arm is supported at Reset and the gripper is clear. Use live feedback or
inspect a fresh image when the stale controller cannot provide feedback.
Once supported Reset and open jaws are verified, terminate the identified
old controller and restart through the launcher as part of the requested run.
The owner's standing restart instruction covers this handoff. A non-resumable fault can leave its
last joint reading frozen away from Reset. Use the operator’s confirmation
and fresh bench evidence for this handoff. Do not wait for the failed
controller to publish a new joint reading. Stop its orphaned workers, verify
they released the camera and local service ports before starting the fresh
session. Keep CAN observation active during the restart.
Treat a controller that still owns a suspended arm as a recovery incident
and follow the arm safety procedure.

Use the direct WebXR runner when you already have an active launcher-managed
bench session and camera capture.

The runner opens the WebXR app in Chromium with an emulated headset and live
camera input. Its Reset path checks fresh home and open-gripper feedback
and saves a camera image.

Prepare a local JSON configuration with the following fields.

| Field | Value |
| --- | --- |
| `output` | New output directory inside the run folder |
| `webxr_url` | HTTPS origin of the local WebXR installation |
| `live_color_file`, `camera_pose_file` | Live camera JSON and calibrated pose JSON |
| `group`, `home_joints` | Manipulator group and reset joint values by joint name in radians |
| `batch` | Provide `object`, `count`, `distance_m`, and workspace `authorization`. Optional `bearing_deg` fixes the bearing from workbench +X toward +Y. Optional `range_m` sets the allowed minimum and maximum distances. Optional `speed_scale` checks the active placement speed. Use either `batch` or `attempts`. |
| `attempts` | One entry per requested run with unique `id`, object-label regex `target`, and XYZ `shift_m` |
| `attempts[].scan_label` | Optional literal detector label matching `target`, used for acquisition and resting verification |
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

With a `batch` displacement, the runner requests an advisory plan from the
blueprint's loopback MCP service and stages the checked destination through
WebXR. The result is tied to the observed object's revision. Omitting
`range_m` requires the exact requested distance, and an alternative returned
for review does not authorize Place. The launcher loads the speed from
`arm_speed_scale` in the workspace profile selected by
`OPENYAM_WORKSPACE_CONFIG`. For the 75% bench profile, use
`"speed_scale": 0.75` to check the native speed before staging.

The runner connects and localizes once. Each completed iteration records
`cycle_s` from its first sensing step through resting verification and any
retries or cooldown. Ready arrival, Reset settling and Execute-to-first-motion
latency are recorded separately. Launcher startup and teardown are timed separately.
Its stdout and `batch.jsonl` record
stage events, process IDs, and the failed condition when dispatch is rejected.
Run the client under a supervisor that will stay up for the full batch,
including retries and cooldown. Avoid command timeouts that terminate the
browser together with the runner. The interruption handler requests WebXR
Reset, which opens the gripper before returning home. The `--reset` mode connects to the launcher-managed session for the same
recovery. Give it a new evidence output directory.
Its atomic `summary.json` records task IDs, outcomes, home
feedback, and interruptions. Report completed iterations in the run summary
and retain motion-bearing attempt counts as diagnostics.
Workspace alternatives take the first configured 10 cm shift that keeps the
fresh detection and destination inside checked bounds, or the valid shift
closest to the optional preferred destination. Use a region that can
accommodate both directions. Select the destination on the first staging
of each trial. After a failed try and Reset, scan again and keep that
destination even if the apple moved. Press Place directly. Native motion starts
when its checked plan is admitted and the executed preview runs alongside it.
An explicit advisory Preview sends no motion.
After Place reports completion, measure the resting object with a fresh scan
and save the synchronized RGB-D evidence for replay. Score placement against
the 25 mm horizontal criterion. A measured miss inside the checked workspace
can use an available retry to place the object at the original destination,
regardless of the distance it rolled.
After the runner exits, follow [Supported shutdown](safety.md#supported-shutdown).

Generate a compact batch report from the saved backend and control logs.
Optional RGB-D capture directories can be indexed without decoding all frames.
Add `--export-frames` to save image pairs at indexed stages.

```bash
.venv-integration/bin/python tools/summarize-webxr-bench.py \
  --batch "$BATCH" --backend "$BACKEND_LOG" --rgbd "$RGBD_DIR"
```

### Between-iteration cooling

Before the first attempt and after every attempt, including retries, the runner
checks the hottest MOS or rotor temperature and the controller's warning state.
At 62 °C or above or on a controller thermal derate, it returns the arm to Reset if needed and confirms the
arm is at Reset before beginning cooldown. It keeps the WebXR connection
open and continues when fresh readings are 55 °C or lower and controller
protection is normal. Controller stops and faults take effect immediately.
See [Arm safety](safety.md#thermal-protection).

## Save evidence

Give each iteration and its retries separate evidence under the run directory.
Keep failed and incomplete iterations for replay.

```text
tests/recordings/run-id-<UTC timestamp>-<scenario>/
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
from [the bench tracker](todo/bench-findings.md).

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
