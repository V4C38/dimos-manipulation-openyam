# Physical tests

Use the physical arm when the user has authorized bench testing. Work through
the [simulated test guide](simulated-tests.md) first for checks that can run
offline. Group the remaining checks into one active bench session so startup,
localization, capture, and shutdown serve the whole batch.

## Run and reset

1. Prepare the test sequence, evidence capture, and reset verification before
   powering the arm. Record the build, loaded calibration, start pose, target
   object, and expected outcome. Keep one operator or script in control of
   motion. Other agents can prepare tests and analyze saved evidence in parallel.
2. Check live motor protection, fresh arm feedback, and the workspace before
   motion. Use the connected RGB-D camera to inspect the arm, verify poses, or
   check object positions as needed.
3. Plan and run at least three attempts per physical test session using one
   connected WebXR client. Start every pick or place attempt with fresh object
   detection and stage from the new observation. After each attempt, including
   a failure, reset and verify fresh feedback at the supported home pose.
   A stable pose slightly short of reset is
   acceptable if the arm stalls near the end and can be safely supported. Keep
   the blueprint and motors running between immediately consecutive attempts.
   If a required clearance, feedback, or motor protection check stops the
   session early, record the reason and the number of attempts completed.
4. Allow small tracking errors. Check whether the measured arm has settled and
   whether the bus, object, and scene still support the next action. Replan from
   the attained pose when needed.
5. At the end of the batch, or before an idle interval for analysis, code
   changes, or offline planning, reset and support the arm, stop the
   blueprint, disable motor torque or power, and verify the motors are no
   longer holding. If protection reports a thermal warning or pause, stop
   testing and let the arm cool. If a thermal pause prevents reset, use on-site
   support to secure the arm before removing power.

Use executable scripts for recurring setup, capture, reset verification, and
attempt sequencing. Reuse the client session and capture stream when possible.
Advance immediately when the required feedback is available. Keep log export
and review off the motion path.

## WebXR placement batch runner

On an authorized bench, start at the supported home pose with one running
blueprint and the live color feed and camera pose used for localization.
Prepare a local JSON configuration with the following fields.

| Field | Value |
| --- | --- |
| `output` | New output directory under `.cache/physical-tests/` |
| `webxr_url` | HTTPS origin of the local WebXR installation |
| `live_color_file`, `camera_pose_file` | Live camera JSON and calibrated pose JSON |
| `group`, `home_joints` | Manipulator group and reset joint values by joint name in radians |
| `attempts` | Three or more entries with unique `id`, object-label regex `target`, and XYZ `shift_m` |
| `attempts[].authorization` | `{"mode":"workspace","min_m":[...],"max_m":[...]}` for checked XYZ bounds, or `{"mode":"permit","source_m":[...],"destination_m":[...]}` for replay-verified positions |
| `attempts[].alternatives` | Optional array of additional `shift_m` and permit `authorization` pairs |
| `attempts[].preview` | Optional `true` to run advisory Preview before a workspace-authorized Place |

File paths are relative to the configuration. Keep bench-specific settings in
the local configuration. Run with the project's Node version and the WebXR
dependencies installed.

```bash
node tools/run-webxr-bench.mjs "$CONFIG"             # Advisory Preview only
node tools/run-webxr-bench.mjs "$CONFIG" --execute   # Authorized physical batch
```

The runner connects and localizes once, checks home feedback in that same
connection, repeats detection and staging for each attempt, and stops if the
connection changes or it cannot verify a safe state. Its stdout and
`batch.jsonl` report machine-readable stage events. In permit mode, a successful
advisory Preview emits a `ready` event with the current source, destination, and
one-time token. An authorized operator accepts that exact preview by writing
the token to `attempts/<id>/execute.permit` under the output directory. Both
positions must remain within 2 mm of the verified configuration by default.
A larger `tolerance_m` requires independently verified `min_m` and `max_m`
bounds for that attempt. When alternatives are configured, all choices use a
permit and exactly one must match the new detection and shifted destination.
This allows a checked return after success or a checked retry from the original
position after failure within the same connection. The ordinary WebXR and native dispatch checks still
apply. The runner does not start or stop the blueprint or operate torque
controls. Follow the reset and shutdown steps above when the batch exits.

Generate a compact batch report from the saved backend and control logs.
Optional RGB-D capture directories can be indexed without decoding all frames.
Add `--export-frames` to save image pairs at indexed stages.

```bash
.venv-integration/bin/python tools/summarize-webxr-bench.py \
  --batch "$BATCH" --backend "$BACKEND_LOG" --rgbd "$RGBD_DIR"
```

## Save evidence

Give every attempt its own folder under a timestamped batch directory. For new
batches, default to the ignored `.cache/physical-tests/` directory.
Existing explicit output paths may be reused. Keep failed and incomplete
attempts for replay.

```text
.cache/physical-tests/<timestamp>-<scenario>/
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

In each attempt's notes, record what happened, the failed stage or observed
result, relevant timings, retry count, and measured reset outcome. Summarize
the batch and verified motor shutdown in `summary.md`. Link durable findings
from [the bench tracker](../ToDo/ToDo.md).
