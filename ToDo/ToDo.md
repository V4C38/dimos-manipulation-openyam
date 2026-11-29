# OpenYAM bench follow-up

## Reset lock after grip loss

- The live run reported two successful E-stop resumes. The native arm returned to Idle, but the spatial task retained an uncertain apple attachment after the lift failed its sustained-hold check. The native payload lock rejects Reset until the attachment is resolved.
- Live gripper feedback read 0.0022 against fully closed 0.0. The D435i showed the apple on the bench beneath the empty gripper. A headset and strap were visible in the workspace.
- The task now clears a failed lift's payload record only after three distinct, fresh samples at fully closed while the task still owns the arm. Ambiguous grip feedback retains the payload. The WebXR state explains the interlock instead of displaying Idle.
- Successful Resume now reconciles retired task state using fresh empty-jaw evidence from the native runtime. Payload identity must match, and motion or an active task prevents detachment. A genuinely held object continues to block a normal joint reset.
- Still open: verify E-stop and Resume on hardware during closure, lift, and task retirement. See [the Reset incident log](Reset-lock-2026-11-28.md).

## Pickup and placement

- See [the offline investigation](Bench-offline-investigation-2026-11-28.md) for the run-by-run failure analysis, native planner replays, and measured contact-error stress tests.
- A WebXR run physically lifted the apple after the payload-plan lease fix. Later runs showed jaw loss and contact-position error before placement. The commanded 5 cm release remains unverified.
- Recent checked approach failures were about 9 mm from target. The new ranking favors grasps with capture margin and bench clearance. Retain the existing attained-pose checks.
- A loaded preplace path crossed joint 4's safety margin. Test alternate candidates without widening the safety margin.
- The offline planner checked 64 archived pickup and 5 cm placement paths from four saved starts, with each path checked through retreat. The verified local calibration profile is `.cache/openyam-bench-folded-constrained-verified.json`. The factory profile is still the comparison baseline.
- Inward-facing jaw half-turns are tried early when the generated equivalent points strongly outward. This changes the search order and leaves the checked alternatives available.
- Fresh offline GraspGenX runs showed the score threshold was excluding usable poses. The bench now draws 1,600 proposals at a 0.55 score floor. The difficult view produced 18 of 20 checked 5 cm paths. Additional archived views produced 12 of 12 geometry passes at this floor.
- Small settled contact drift is accepted when fresh feedback still places the jaws around the object with enough clearance. A failed contact is not retried at the same target with a shorter standoff. A verified empty close can retry after a checked retreat and fresh depth for the same accepted object.
- The runtime now gives the native joint endpoint hold time to finish before using its near-pose fallback. Offline tests exercise a lagging joint, missing status, bounded fallback, and stop behavior.
- Count jaw samples at the native connection acquisition boundary. The installed driver exposes acquisition timestamps and normalized position through its calibrated travel. It currently lacks independent per-motor CAN response sequence metadata.

### Physical test conditions

- Wait for hardware access and confirmation that the bench sweep is clear. Record the loaded calibration profile and confirm fresh arm feedback and normal motor protection.
- Start with the same apple and a measured source mark on the bench. Mark the 5 cm target in the calibrated world frame. Keep the camera and bench fixed through the series.
- Set `OPENYAM_SCAN_EVIDENCE_DIR` to a local directory in the runtime environment before launching. The opt-in scan recorder saves the aligned BGR and depth arrays, original and eroded masks, per-frame timestamps, intrinsics and optical-to-world transform together. Keep the separate execution trace for the live pickup depth check and motion.
- Save the aligned RGB, depth, segmentation mask, intrinsics, and camera-to-base transform from the exact frame used for each plan. Preserve plan ID, commanded joints, measured joints, and jaw aperture with timestamps through closure, lift, release, and retreat.
- Read the `OpenYAM lift hold rejected` record on hold failure. It records the baseline and attained aperture, feedback age, distinct jaw sample count, and acceptance limits. The task-bound hold check counts jaw observations by their own timestamps.
- Begin with open-jaw, checked approaches to measure fingertip alignment without trying to hold the apple. Then check distinct stages using RGB-D evidence of the apple leaving the surface and settling at the target.
- Start with the 120 mm standoff above the apple's highest point and zero world yaw. Projection into the recorded D435i image places at least 53% of each physical finger mesh's vertices in frame, compared with about 5% on the less-visible finger at the original 160 mm pose. This is a field-of-view estimate and does not account for occlusion. The calibrated planner checked this pose and the return to reset from both saved starts with an enlarged apple obstacle in the scene. Replan from live joints and the live scene once hardware is authorized. See `.cache/camera-visible-probe.log`.
- Recheck camera framing with the live apple position. In the recorded camera model, shifts up to 5 mm along each horizontal axis and yaw variation of ±10° left at least 41% of each finger mesh in frame. At 40 mm shifts that minimum fell to 5%, so the older framing should not be assumed at a relocated apple.
- Count ten consecutive attempts, including planning rejections and aborted motions. Record the phase of each failure and verify the apple's displacement and release independently of the task result. Park and verify torque-off between attempts.

### Ten-attempt scoring

The current calibrated replay profile is
`.cache/openyam-bench-folded-constrained-verified.json` with SHA-256
`ee238c16756ae04cb3e2ac236feb9cb003c177d48ef3fd714ce6ad0a2f8155c1`.
It uses the nonzero bench-specific joint offsets and the current
1,600-draw GraspGenX settings. Its collision URDF,
`workspace-config/yam_collision.urdf`, has SHA-256
`75016298d9bb81c9fcfdc0e989c40dd209e765b93adf2a78004d1917328ea10e`.
Record the loaded profile hash at bench startup so the ten physical
attempts can be tied to the configuration actually tested.

- Count one operator Execute request as one attempt. Record automatic retries under that request. Reset the apple to the source mark and restore the supported start pose between attempts.
- Score success when the apple visibly leaves the bench, stays in the jaws through transit, is released under control, and comes to rest within 10 mm horizontally of the marked target after retreat. Use the same target and tolerance throughout the series.
- For each request, record its task ID, calibration profile, retry count, furthest verified stage, final horizontal target error, and the paths to its runtime log and before/after frames. Record an unobservable outcome as unverified and include it in the denominator.
- Report the number of verified successes out of ten. Setup probes and previews run before the first Execute request are outside the series.

### Physical attempt on November 29

- Task `9202e82cf1a54a79ad4bff06840d502f` used the 1,600-sample calibrated profile. The first approach failed its attained collision check and retreated. A later candidate closed successfully, verified a sustained hold, and completed placement and retreat.
- Depth detections put the source at world XY (−27.0, −345.7) mm and the resting apple at (+54.1, −350.0) mm. The requested offset was +50 mm world X. The resting error was 31.4 mm horizontally by independent post-release detection, so this counts as a placement miss under the 10 mm criterion despite the application returning “Placement verified.”
- The final placement TCP was within about 5 mm of its commanded position by encoder FK. Compare the held apple's measured position before release with the rigid attachment estimate and the resting position before changing the placement target.
- A template from the lower visible apple matched at image row 277 before motion and row 190 at both the terminal frame and the later resting frame. The near-placement frame with the gripper still over the apple matched row 189. The visible shift was already present by release or early retreat. Future capture should include closure and the start of lift to distinguish contact displacement from attachment or calibration error.
- Evidence is retained under `.cache/bench-authorized-attempt-01-*`. After the attempt, checked Reset completed within 0.020 rad by encoder feedback and the blueprint was stopped.

### Reliability rerun

- The ten-iteration WebXR batch verified two placements within 10 mm. Four
  Places completed and reset. The other two landed 12.1 and 13.3 mm from
  target. Grip loss later rolled the apple past the checked region.
- Replaying the two resting misses qualifies both for retry at the original
  target. The next build also compensates measured XY residual before
  release and preserves Reset ownership through unrelated box edits.
- The first setup Reset dispatched a trajectory, then returned an ownership
  rejection. The subsequent launch verified home. The records and stage
  evidence are in `runs/run-id-20261129T201422Z-reliability-apple-10/`.

## Hardware thermal protection

- Joint 2 continued to apply holding effort during the thermal pause. Rotor telemetry reached 65°C. E-stop holds the arm and should be treated as powered time.
- Return to supported reset and verify torque-off between runs. Monitor the temperature and use on-bench support if the controller cannot return to reset.

### Launcher recovery and cancelled spatial tasks

The restarted launcher reported HTTP 200. SocketCAN status reported no `can0`, so configuration could be checked only through launcher unit tests. Both launcher checkouts now keep Set up CAN available for missing, unconfigured and failed status when the runtime is idle and dimOS is installed. Reload the browser tab to pick up the new assets.

The bench log recorded coordinator E-stop latching and clearing. The UI could still retain the planning status or wait on trajectory data after a stop. Spatial cancellation now retires advisory preview work and reports cancellation. Core clears retained trajectory data on a terminal task and ignores late packets. WebXR compares displayed status content so repeated equivalent updates no longer restart toast timers. Recheck box drag and both stop controls from the headset on the next bench run.

After reboot, USB port 1-2 enumerated as STM32 DFU (0483:df11). Reconnecting the same adapter brought up CANable 2 over gs_usb (1d50:606f). Both launchers now report the DFU state when CAN is missing. The launcher restart also needed the measured bench profile in OPENYAM_WORKSPACE_CONFIG for the live blueprint to load.


### Headset discrepancy and planning latency

The headset run loaded the factory joint origins after the PC restart, while
the earlier physical attempt used the measured offsets. The WebXR mesh had a
separate 100 mm tracking-space lift that left its base and TCP controls in a
different frame. Removing the lift made the mesh appear 100 mm low in the
headset. Restored the visual and picking offset only, while keeping measured
planning, base, TCP, and localization coordinates. The active AprilTag mount differed from the measured
profile by about half a degree of yaw, equivalent to about 3.5 mm at 400 mm.

The headset runtime recorded grasp batch preparation up to 28.17 s and
a successful payload path check in about 5.1 s. An earlier contact ended with
empty jaws despite a 5.3 mm encoder-derived error. Another reached contact
with 7.9 mm error and was rejected by the attained-pose geometry check.
Independent RGB-D frames from that attempt are in
`.cache/bench-user-followup-131916/`. Motion remains unverified on the new build.

### Calibrated headset-path replay and physical trial

- The checked path for one warm candidate took about 0.25 s, compared with
  2.4 s with a subprocess created for each carried model. On three archived
  apple scenes, the end-to-end replay before lazy preview improved 2.5–4.6×.
  The constrained scene needed the full 1,600-draw fallback. All three
  also produced a collision-checked home path with the placed-object obstacle
  retained. The 10× end-to-end target remains open.
- In run `20261129-133837-9e0e`, motor protection was normal and the
  5 cm WebXR Preview completed. Execute reused that candidate and checked the
  loaded path in 0.68 s. The arm reached the contact pose with a 7.6 mm encoder
  FK discrepancy. Geometry accepted the attained pose, but the jaws closed
  empty. The retry depth check correctly refused outdated source geometry.
- Independent RGB-D red-surface medians shifted from roughly (31.5, −368.4)
  mm to (3.5, −351.7) mm, about 33 mm horizontally. This measures the visible
  surface and supports displacement or rolling during the attempt. The initial
  scan and later synchronized frames do not cover the exact close, so the
  initiating contact is unconfirmed. See the [run evidence](Calibrated-headset-run-2026-11-29.md).
- The arm retreated, returned to its configured home pose, then confirmed Reset
  within 0.020 rad and shut down through the native motor-disable path.

## Five consecutive Place attempts on 2026-11-29

- [Bench series and evidence](Five-physical-attempts-2026-11-29.md). All five
  returned home. One close reached the apple and lost its grip on lift.
  Four requests failed measured contact checks before closing.
- The slipped apple moved approximately 13 mm. Fresh confirmed-empty
  recovery must revalidate the same source before one automatic retry.
- Compare fingertip and true physical pad overlap to find a checked grip that
  holds through lift. The red DUPLO provides a simpler geometry comparison
  once a targeted catalog observation is available.

### Ten-attempt apple batch, 17:42 CET

In run `20261129-174205-ee9d`, the first 100 mm Place held the apple through
lift and transport, released it, and completed the scoped retreat trajectory.
The measured retreat endpoint still failed the full-scene home planner.
Explicit Reset returned the same start-in-collision rejection without motion.
The batch stopped after one attempt, with zero verified complete placements.
The resting target was not scored because the arm was still away from home.
See `.cache/physical-tests/20261129-ten-apple-10cm/summary.md` and its 72
synchronized stages. The relevant distinction is measured release/retreat
clearance against the restored full collision scene before handing off to
reset. Keep the placed-object scope and other obstacles checked.

The follow-up checks full collision clearance from fresh measured feedback
before handing off to home. If the first retreat still overlaps, the same
task can use one checked continuation in the original retreat direction
against only the scoped released-object finger contact, then recheck the
full scene. Archived proxy reconstruction showed that a 2 mm per-side
increase could recreate finger contact. The exact live proxy was absent
from the log. The follow-up has offline regression coverage and awaits a
bench run after the arm has been supported, powered down and cooled.

### Direct Place batch with fresh detections

Run `20261129-181327-c7bc` submitted ten Place requests. Four reached a
physical pickup approach (01, 02, 08, and 10). The other six failed planning
without pickup motion. No placement succeeded. After the apple rolled
outside the initial test box, attempts 02–10 reused one new client and
staged from each fresh detection. The 02–03 transition took 105 ms from
the terminal result to the next detection request and 1.54 s to Place.
The visible pause was planning after Place. Every dispatched request
verified home, and all seven motor-disable commands were captured.
Evidence is under `.cache/physical-tests/` in the `20261129-ten-direct-*`
batch, with separate initial and continuation logs.
