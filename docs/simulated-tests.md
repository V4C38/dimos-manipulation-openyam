# Simulated and offline tests

Start with logs, replay, and simulation whenever they can answer the question. Use the same workflow when the bench is unavailable. Keep the physical arm supported with motors off during offline-only work, or use a separate offline environment while an authorized bench sequence is underway. Run offline tools against fixtures, recordings, or simulated services so they cannot dispatch commands to the live arm.

Use the bench profile at 75% arm speed when running simulated arm motion.

## Run focused checks in parallel

From the integration repository root, run the smallest checks that cover the affected behavior. These commands use the existing integration environment prepared by `tools/setup-integration.sh`.

```bash
.venv-integration/bin/python -m pytest tests/test_checked_motion.py tests/test_contact_settling.py
.venv-integration/bin/python -m pytest tests/test_grasp_quality.py tests/test_snapshot_lifting.py
./tools/run-integration-ci.sh core
./tools/run-integration-ci.sh webxr
```

Run independent checks concurrently in separate processes or delegate them to subagents. Serialize runs that share a launcher, port, mutable fixture, output directory, or scarce device. Run the full `./tools/run-integration-ci.sh` at the checkpoint required by [the working guide](way-of-working.md).

## Replay bench evidence

1. Pick a recorded pass and failure from the [physical test evidence](physical-tests.md). Read the run notes and align the RGB-D frame timestamps, encoder feedback, commanded poses, and controller events. Match the workspace profile, calibration, collision model, and scene revision to the recording.
2. Reproduce the observed failure first. Replay settled pose offsets, tracking errors, object and support geometry, stale feedback, and cancellation as relevant. Compare nominal targets with measured endpoints and check results through the full sequence, including retry, release, and return to home when applicable.
3. Use or write executable replay scripts with explicit file inputs, reproducible parameters, and separate output paths. Save the exact command and compared outcomes alongside the notes. Avoid redoing manual setup between cases.

For contact geometry, `tools/replay-grasp-contact.py` applies recorded translation and rotation errors to grasp candidates. The archive is a NumPy `.npz` containing `timestamp`, `points`, `scene`, `matrix`, and `scores`. Supply backend JSONL files with matching grasp-target and attained-contact events. Add `--log` once per recording.

```bash
.venv-integration/bin/python tools/replay-grasp-contact.py \
  --workspace docs/workspace/openyam_bench.json \
  --archive "$GRASP_ARCHIVE" --log "$BACKEND_LOG" \
  --limit 20 --output "$REPLAY_OUTPUT"
```

Record separately what was replayed from measured data, what was simulated, and what actually happened on the bench. A checked trajectory or a passing replay demonstrates the modeled behavior. Successful physical grip, placement, and recovery require physical evidence.

When replaying placement scoring, use the same 25 mm horizontal resting
error threshold as the [physical batch](physical-tests.md#webxr-placement-batch-runner).

## Compare WebXR planning and execution wait

After formatting each batch, run the timing tool on the formatted run directory.

```bash
python3 tools/measure-webxr-bench.py "$BATCH"
```

Compare the same input and outcome across builds. Preview compute runs from
the request to the first advisory motion payload. Execute wait runs from the
request to its matching terminal result, less the union of commanded arm
trajectory intervals. This includes planning, presentation, settling, and
control handoffs. Report incomplete attempts separately. Do not compare a
shorter failure to a completed placement as evidence of a speedup.

## Saved recordings

`tests/recordings/run-id-20261130T072924Z-source-check-iwrl/replay/` has selected aligned RGB-D frames,
camera pose, calibration, and matching contact and hold events from the
latest bench recording. Frame stems are capture timestamps. Each archive
contains millimetre depth, color JPEG, intrinsics, and sensor timestamps.
Use these frames to replay the two grip-loss cases and the lifted apple at
the terminal hold rejection.

Replay visible apple height before lift, during the confirmed drop, and at
the terminal hold rejection:

```bash
.venv-integration/bin/python tools/replay-apple-lift.py tests/recordings/run-id-20261130T072924Z-source-check-iwrl/replay
```
