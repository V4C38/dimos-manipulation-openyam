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

- Check that hardware is available and the bench sweep is clear. Use a fresh camera-only image when clearance is uncertain. Record the loaded calibration profile and confirm fresh arm feedback and normal motor protection.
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
`docs/workspace/yam_collision.urdf`, has SHA-256
`75016298d9bb81c9fcfdc0e989c40dd209e765b93adf2a78004d1917328ea10e`.
Record the loaded profile hash at bench startup so the ten physical
attempts can be tied to the configuration actually tested.

- Count one operator Execute request as one attempt. Record automatic retries under that request. Reset the apple to the source mark and restore the supported start pose between attempts.
- Score success when the apple visibly leaves the bench, stays in the jaws through transit, is released under control, and comes to rest within 25 mm horizontally of the marked target after retreat. Use the same target and tolerance throughout the series.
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
  rejection. The subsequent launch verified home.

## Hardware thermal protection

- Joint 2 continued to apply holding effort during the thermal pause. Rotor telemetry reached 65°C. E-stop holds the arm and should be treated as powered time.
- Return to supported reset and verify torque-off between runs. Monitor the temperature and follow the autonomous recovery procedure in [arm safety](../safety.md) if checked reset is blocked.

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

### November 30 physical batch at 25 mm

- The WebXR batch staged 100 mm moves through the AR intent agentic blueprint. Attempt 01 exhausted its retries after two confirmed grip losses and a detection timeout. Attempt 02 stopped the batch when the jaw aperture changed by 0.052 after lift, briefly exceeding the 0.05 hold-verification limit while the apple was visible at the jaws. No placements were verified before the stop.
- CAN captured disable commands for all seven motors. A subsequent camera-only image showed the gripper still against the apple on the bench. Resume only from an autonomously verified supported home with the apple clear of the gripper.
- Evidence is in `tests/recordings/run-id-20261130T072924Z-source-check-iwrl/`, including the runner log, synchronized RGB-D captures, terminal frame, CAN trace, and `post-stop.jpg`.

### Launcher-managed apple batch and contact hold

- Iterations 01 and 02 passed at 4.0 mm and 9.7 mm. Iteration 03 initially
  dropped the apple after lifting. Stop and Resume reconciled the empty jaw
  and allowed Reset. Its retry stalled during closure at the source and
  remained at contact. A thermal pause and a latched CAN feedback fault
  prevented remote recovery. The operator shut down and reset the arm on site.
- The workflow now attempts release at verified source support for a stalled
  close. After an unverified lift it checks fresh jaw feedback or performs a
  checked return to source support. The bench runner reports motor protection
  changes and warns after 30 seconds of an off-home stationary powered hold.
  These changes require physical validation.
- The run data and incident timeline are in
  [the launcher batch summary](../../tests/recordings/run-id-20261130T113529Z-launcher-apple10-Tjz2/summary.md).

### Borderline lift feedback

At the earlier lift rejection, the jaw read 0.588 against a closed baseline of
0.639. Recorded RGB-D placed the apple about 110 mm above the bench and it
remained elevated one second later. The verifier now allows one excursion
inside the held jaw band and requires at least three subsequent distinct,
fresh in-tolerance readings within the existing deadline. A second excursion
or an out-of-band reading still rejects the hold. The offline case uses the
measured excursion and simulated follow-up jaw readings.

### Ten-trial launcher baseline

At the original arm speed, 3 of 10 apple trials met the 25 mm horizontal
criterion. Verified errors were 2.7, 9.3, and 20.5 mm. An additional release
settled 32.3 mm away. Eight trials recorded arm motion. All ten ended at
reset and the CAN observer captured all seven motor-disable commands.

The first trial rejected all fitted contacts at scene insertion. A later
same-position scan yielded three fitted candidates. The pickup now tries
one fresh paired-depth frame for that rejection before learned fallback.
The grip-loss recordings showed shallow, off-center contact and confirmed
empty jaws after lift. The planner now tries checked deeper and centered
corrections together. The bench runner allows the recorded 32.3 mm miss to
be retried against the original target within checked workspace bounds.
The pass threshold remains 25 mm.

[Baseline report and evidence](../../tests/recordings/run-id-20261130T123148Z-apple10-preflight/summary.md)

Reaching nine verified placements requires improvements in both planning and pickup.
Trials 01, 09, and 10 were dominated by scene-insertion rejections. Trials
03, 04, and 05 failed during pickup, loaded-lift planning, or reacquisition.
Trial 02 completed a release and missed the target. Trials 07 and 08 passed
after retrying, so first-try losses also matter when assessing repeatability.

- **Insertion.** Trial 02 admitted three fitted grasps at the same source that
  trial 01 could not grasp. In the later interrupted 75% batch, the apple was
  clipped by the top of the RGB-D view and all 3,109 fitted candidates were
  rejected across 20 fits, including 10 fresh-depth retries. Replay the
  same-source pass and failures, plus the clipped scenes. Check bench framing
  and associate apple surface points using the matching color mask and depth.
  Verify that bench geometry and independent obstacles still reject insertion.
- **Pickup.** Four saved contact replays from trials 03 and 04 measured roughly
  40–45 mm bite depth and 10–11 mm pad imbalance at the attained pose.
  The deeper, centered candidates improve the modeled contact geometry.
  Replay them with measured pose errors, then check the loaded lift and
  retreat as well as the approach. After a confirmed empty close, retreat
  clear of the camera and reassociate the moved apple using fresh RGB-D.
- **Placement.** Trial 02 reached a release pose within 4.9 mm of the tool
  target. The RGB-D offset was present near release. Replay the held apple's
  center against the tool pose before release to test whether observed payload
  position can improve the placement target. The 40 mm correction range
  makes the recorded miss eligible for a retry at the original target.

The interrupted 75% batch completed three trials and dispatched no pickup
motion. It supplies planning evidence only. Verify any reliability gain in
one launcher-managed ten-trial batch on a single WebXR connection, using the
same 100 mm move and 25 mm resting-error threshold. The baseline runner
restaged destinations on pickup retries. Trial 07 still passed against its
original target at 23.3 mm. Trial 08 passed against its retry target and
finished about 161 mm from its original target. Scoring the original targets
yields 2/10. Retain each trial's initial target across retries and log the
resting error against it.

[Interrupted 75% batch](../../tests/recordings/run-id-20261130T124534Z-apple10-75pct/summary.md)

### Offline validation of the follow-up

The runner retains the first staged target through retries and takes a fresh
observation after Reset. Reapplying its 25 mm scoring function to the ten
recorded trials reproduced the 2/10 original-target score. The recorded
contact replay generated a deeper, better-centered candidate in each of the
four checked contacts from trials 03 and 04. The standalone WebXR spatial
placement fixture exercised staging and Execute with a simulated peer.

The production detector replay caught both clipped frames from the
interrupted batch with the two-pixel margin. The rim ownership refinement
reduced insertion rejections from 145 to 127 before trial 02 retained three
grasps. Trial 01 still retained zero. Ambiguous rays remain collision-checked.

When contact differs materially from the checked approach, the workflow
checks the loaded continuation from measured joints before closing. A
rejected continuation retreats and returns to Reset before another
candidate. For placement, the workflow samples the carried red apple 20 mm
above release and caps a checked lateral correction at 20 mm. In trial 02's
recorded near-release frames, the fitted apple center differed from the
modeled attachment by 33–37 mm. Those frames do not show the new elevated
observation pose.

## Five apple trials after WebXR Reset recovery changes

All five trials passed on `4df4b666` across seven Place requests at 75% arm
speed. Resting errors ranged from 7.7 to 17.3 mm, below the 25 mm limit.
The hottest sampled motor after a trial was 42 °C. The last trial returned
to Reset, and the blueprint stayed running for manual testing.

An empty close at contact recovered in the same Place request. The bench
build still returned to Reset before retrying a drop after lift. The follow-up
reuses the attained clearance for fresh RGB-D in that case, moving upward only
if needed. Offline tests cover the revised retry and preserved target.

[Five-trial evidence and timing review](../../tests/recordings/run-id-20261130T152416Z-apple5-reset/summary.md)

### Manual WebXR follow-up

The later manual session included repeated confirmed grip losses. The jaws
closed to approximately 0.001 after registering initial obstruction, and one
corrected contact failed loaded Cartesian collision validation. The five-run
runner supplied two additional Place requests when the first request failed
in trials 4 and 5. Manual Place exposed the narrower recovery coverage inside
each request. The workflow now uses fresh RGB-D and preserves the manual
target after safely recovered planning, contact and closure failures.
Offline tests exercise the additional branches. Physical reliability on these
manual targets remains unmeasured.

### Retry gates exposed by the rolled apple

The apple in the next batch moved about 152 mm on trial 1. The in-task
scan reached camera clearance, but its association used the catalog's
50 mm distance threshold. Pickup reacquisition now uses a unique fresh
label match from the whole camera view. The batch runner's separate 40 mm
placement-miss cutoff was removed as well.

Two remaining retry paths return to Reset before rescanning. One follows a
planning or contact failure. The other follows supported release of a
possibly held object. The batch runner also requires home before deciding
whether to retry a terminal task. These are workflow choices to consolidate
in pickup recovery. The live depth check can also report a moved object and
end the task without automatically trying a fresh detection at the attained
state. In the rolled-apple batch, the later runner rejections came from the
configured workspace bounds. Those bounds are independent of association.

### Five-iteration follow-up with radius-free reacquisition

The first two iterations finished without a verified placement. The runner
received SIGTERM during iteration 03, and the batch ended before 04 and 05.
Peak sampled temperature was 39 °C. WebXR Reset completed before launcher
shutdown, and CAN recorded disable commands for all seven motors.
See the local [batch report](../../tests/recordings/run-id-20261130T181400Z-apple5-radius-free/summary.md).

Three empty-close scans still had partial gripper occlusion after the
40 mm clearance move. The next build targets 80 mm. Two lost-lift retries
reacquired the apple with a clear view and failed later at pregrasp IK.
Replay those retries from the attained joints and compare checked approach
variants. Record the refreshed center to quantify roll within each retry.
On reconnect after the interrupted lift, WebXR still published uncertain
payload at Reset. The runner stopped at its pre-dispatch guard. Trace the
interruption and reconcile the payload state using fresh evidence before
retesting resumption.

### Independent retries and automated launcher baseline

The [five-run batch](../../tests/recordings/run-id-20261130T184452Z-apple5-per-step-reconnected/summary.md)
scored 4/5. Its fifth placement ended at a completed native approach after
the stationary check rejected a borderline joint-velocity report. The fix
preserves the task for a checked retry and uses encoder position stability
to corroborate a borderline velocity.

The [ten-run batch](../../tests/recordings/run-id-20261130T185234Z-apple10-settling/summary.md)
scored 9/10 at 75% arm speed. Trial 01 recovered a rejected contact and
missed scan. Trial 02 recovered an empty close and retried placement while
loaded. Both stayed in the original Place request. In trial 08 the
gripper still obscured the apple after the first retraction. All three
redetections failed before Reset. Automated startup cut backend-ready
to WebXR connect from 16.4 s to 3.0 s. Teardown verified all seven CAN
disable commands.

The speed baseline is 37.3 s median and 448.5 s total for ten complete
iteration windows, including retries. The clock starts at initial
detection and ends at the thermal check after resting verification.
Clean successful windows include about 15 s of commanded arm trajectory.
The current 3× target is about 12.4 s per cycle at the same arm speed.

The [first pace batch](../../tests/recordings/run-id-20261130T190308Z-apple5-pace/summary.md)
scored 5/5. Its clean cycles took 33.1–35.7 s and three pickup recoveries
raised the median to 53.3 s. Prewarming brought first detection from
12.2 s to 2.6 s. The next iteration can reuse the same fresh, uniquely
matched resting detection when it is still current in the scene.

The [short-lift batch](../../tests/recordings/run-id-20261130T190946Z-apple5-short-lift/summary.md)
scored 4/5 with a 33.7 s median and 29.6 s fastest cycle. Checked 60 mm
lifts reduced an observed ascent from 2.76 s to 1.77 s without changing
arm speed. Reset remained part of each cycle.

The [joined-pickup batch](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/summary.md)
scored 2/5, with verified cycles of 29.9 s and 31.0 s. The first cycle
used joined pregrasp and insertion. Both used fresh jaw samples from
the lift to verify the grip without an extra stationary wait. After the
empty close in trial 03, the workflow made two checked retractions and
tried three detections before Reset. The prompt-free model subsequently
classified the damaged apple as an otter. The same saved frame produced
an apple at 0.549 confidence when explicitly prompted, below the normal
0.6 threshold. The runner now retries immediately when a matched scan's
complete fresh scene arrives without the requested target.

Pickup recovery now tries a focused apple prompt on the same fresh RGB-D
snapshot when the broad detector misses an already accepted apple. The
saved post-failure frame reproduces the fallback detection at 0.549 with
the recovery threshold of 0.50. Association still requires a unique lifted
observation, followed by the usual grasp and native motion checks. General
Detect continues to use its original threshold. The fallback has offline
coverage and still needs a physical retry test.

A fresh camera-only preflight still showed the damaged fruit in the same
position. The broad detector labeled it as an otter, and the focused
prompt did not return an apple at 0.50 on this new frame. The arm stayed
unpowered during that check.

The observed route required 11.53 s of commanded arm trajectory and
about 3.61 s of serial clamp and release. The shortest route in the
offline sensitivity replay required 9.71 s of modeled arm motion and
13.32 s including those actuator intervals, before sensing and planning.
Its shorter standoff and lift have yet to pass a physical clearance
and grip repeatability test. These results bound the tested routes.

The [payload-model replay](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/replay-payload-overlay.log)
isolated planner world reconstruction after the jaws close. The baked
execution worker took 449 ms and the advisory overlay took 39 ms to produce
the same 178-sample lift. Both paths agreed on 1,124 configuration probes,
17 palm configurations, and 18 obstacle placements. The obstacle probes
included carried-only collisions that cleared on removal and returned on
remount. A second [replay through the opted-in execution worker](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/replay-execution-payload-overlay.log)
reproduced the match against a baked execution worker at 39 ms versus
440 ms. OpenYAM opts in to the overlay. A partial edit fails that request
and retires the worker. The next request supplies fresh inputs to a baked
worker. The timings and sampled collision results are offline evidence.

The joined batch's three recovery poses were followed by synchronized
captures timestamped 155 ms, 177 ms, and 47 ms later. A fixed 500 ms wait
before each scan left about 1.12 s between those capture times and the
old scan start times. This is potential retry savings before delivery
and processing time, separate from successful first-attempt cycle time.
Pickup retries now proceed as soon as the first synchronized post-motion
pair arrives, with the existing 500 ms fresh-frame timeout.

A [loaded-transfer replay](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/replay-joined-loaded-transfer.log)
joined transfer and final descent on two archived successful cycles.
It preserved both release joint targets and estimated savings of 1.00 s
and 1.15 s. Live execution still pauses at the observation pose for
fresh optical correction before descending.

A [retreat and Reset replay](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/replay-joined-retreat-reset.log)
checked both archived successful routes. Every sampled retreat
configuration passed scoped collision checking. The exact seam and
every Reset sample passed the ordinary full-scene check. Estimated
savings were 0.79 s and 0.73 s. This replay does not validate the
measured seam on the physical arm, so execution still checks the
attained retreat pose before handing off to Reset.

The resting apple center fit now supplies an analytic Jacobian to the
same bounded robust solver. Two offline visible-shell fixtures with
1,084 and 2,112 points had fit medians of 9.0 and 11.4 ms, down from
13.1 and 16.5 ms respectively, with effectively identical centers.
These results measure the center solve alone.

The two successful archived close sequences took 2.31 s and 1.99 s.
Opening and registering the release took 1.29 s and 1.18 s. The jaw
settle loop now consumes an already buffered first post-command reading
immediately after using the prior position to establish travel. It keeps
the configured poll interval for subsequent fresh samples and the same
arrival, movement, and stability checks. This removes one 50 ms poll
when the first fresh sample already shows travel. Lift recordings
showed roughly 135–141 jaw acquisitions per second, so changing to
three consecutive raw samples would materially shorten the existing
stability window. The archive lacks raw closure and release samples
for measuring the live savings.

A [lower-threshold replay of the damaged-apple preflight](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/continuation-detector-035.log)
found one focused apple detection at 0.471, with a matching image box
to the broad detector's otter label. The broad detector still missed
the apple at 0.35. This supports evaluating an explicit requested-label
scan with fresh depth and shape validation. Production thresholds and
the initial scan behavior are unchanged.

Known-apple pickup recovery now accepts focused detections down to
0.45 with a fitted RGB-D apple shell required below 0.50. The normal
scene scan and association rules are unchanged. The
[saved RGB-D replay](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/replay-weak-apple-depth.log)
recovered the damaged fruit in 11 of 12 pairs, including one at 0.493
whose reconstructed footprint was about 70 by 71 mm. One pair still
missed. This validates depth lifting and eligibility for association
on the archived frames. It does not measure physical pickup success.

The bench runner can now request a literal scan label for initial
acquisition and resting placement verification over WebXR. An explicit
apple scan uses the focused detector directly and applies the same
depth-shell check below 0.50. Unlabeled Detect retains the broad scan.
The [labeled scan replay](../../tests/recordings/run-id-20261130T191603Z-apple5-joined/replay-labeled-workbench-scan.log)
published apple observations for 11 of 12 archived RGB-D pairs through
the normal catalog commit. Live WebXR use and cycle timing remain unverified.

The [ten-iteration labeled batch](../../tests/recordings/run-id-20261130T194527Z-apple10-labeled/summary.md)
acquired and staged the damaged apple in all ten physical iterations.
All ten failed with `No clear grasp found`. The median failed cycle
was 52.55 s. After a 5.73 s cold scan, warm acquisitions took a median
of 0.87 s. The same WebXR client served all iterations at 75% arm speed.
The hottest between-cycle sample was 43 °C. Final WebXR feedback at Reset
and all seven CAN motor-disable commands were recorded.

The first trial replay reproduced 137 insertion collisions at the left
finger sweep. Removing near-bench points changed none of those results.
Collision witnesses were typically one pixel beyond the apple mask and
1.89 mm from its measured surface. Focused reannotation with an almost
identical broad duplicate mask removed still left those edge collisions.
The learned proposal fallback repeatedly returned zero survivors after
whole-batch checks that took up to 14 s in trial 02.

An [offline one-pixel ownership check](../../tests/recordings/run-id-20261130T194527Z-apple10-labeled/replay-trial01-focused-narrow.log)
recovered three fitted contacts in trial 01. It required two same-depth
neighbors from the known apple mask, proximity to the measured surface,
and exclusion from every distinct detector mask. The
[trial 09 replay](../../tests/recordings/run-id-20261130T194527Z-apple10-labeled/replay-trial09-focused-narrow.log)
also recovered three contacts with the same rule. These are fitted
candidates before native planning and measured contact validation.

Live pickup now claims a one-pixel rim only when two existing apple
pixels corroborate its depth, the point lies within 2 mm of the measured
apple cloud, and no distinct detection claims it. If the broad detector
misses the known apple, a focused mask can supply the fresh annotation
after matching the existing source depth. An almost identical broad
mask may be treated as a duplicate. The
[production-path replay](../../tests/recordings/run-id-20261130T194527Z-apple10-labeled/validate-production-apple-ownership.log)
ran through the scan, live snapshot, and grasp filtering. It recovered
three fitted contacts on both archived trials. Physical pickup behavior
with this change is unverified.

The [native route replay](../../tests/recordings/run-id-20261130T194527Z-apple10-labeled/validate-native-recovered-apple-routes.log)
accepted all six fitted candidates from the two archived trials, using
the recorded home feedback, calibrated model, and a checked 60 mm lift.
The joined approach trajectories ran 4.15–4.77 s in the planner.
The replay verifies native planning and collision admission from the
recorded states. It does not exercise measured jaw closure or placement.

The [five-iteration physical edge-ownership batch](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/summary.md)
verified three placements, with a 29.74 s median verified cycle. The
first passed after a measured placement retry. The next two passed on
their first Place. Trial 04 held the apple but missed release height by
13.77–14.39 mm in three placement attempts. The existing correction
changed XY while commanding the original Z. The arm returned to Reset
with jaw opening near 0.386. The next trial found no apple in the work
area across all three scans. The image and jaw feedback are consistent
with retained payload at Reset. The camera did not confirm the apple's
final location. The highest between-cycle motor temperature was 37 °C
and all seven motor-disable commands were observed at shutdown.

Release correction now commands up to 8 mm below the nominal target
when fresh feedback shows the payload is still high. It uses the same
loaded Cartesian collision validation and remeasures the attained pose
before opening. In the
[native release replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-trial04-release-height.log),
all three trial 04 attained states admitted the existing XY correction
plus that descent. The modeled payload ended 9.77 mm above the bench.
The same model rejected 10 mm of downward compensation. Physical tracking
and release after the correction remain unverified.

The [direct retreat replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-trial02-direct-retreat.log)
planned a single move to the existing extended retreat from trial 02's
measured release pose. All 237 scoped trajectory samples passed, the
endpoint passed the full-scene check, and Reset planned from there.
The 2.36 s direct plan would save an estimated 1.23 s against the
recorded two moves and intermediate wait. The nominal endpoint passed
full-scene checking in the planner while the corresponding attained
pose failed it, so predicted nominal clearance alone cannot choose the
fast route. The runtime keeps its measured clearance handoff.

Apple placement now prefers the direct extended retreat. If native
planning returns no route, it tries the nominal retreat before any
motion and preserves the usual measured extension from there. A
selected direct retreat uses the existing 25 mm extension and leaves
no second extension. The workflow verifies the selected endpoint and
requires fresh full-scene clearance before Reset. The replay estimates
1.23 s saved when the second move would have been needed and about
0.62 s added when the nominal move would have cleared. Net physical
timing remains unverified.

The existing startup detector warmup now warms the focused apple model
as well as the broad detector, without publishing an observation. It
yields to an active scan between models and leaves foreground loading
available if either warmup fails. The
[saved-frame GPU benchmark](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/benchmark-focused-detector.log)
measured 1.41 s to load and make the first focused prediction after
broad warmup, and 30 ms median for seven warm predictions. It measures
detector work alone. The bench's last cold scan took 6.10 s including
other work, and the startup overlap needs a physical timing check.

The learned-grasp fallback now reuses each candidate's pose and
recentering geometry across contact-depth variants. It also delays
normal projection until the existing capture checks pass. A
[synthetic preparation benchmark](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/benchmark-grasp-variant-transforms.log)
generated the same coordinates for 3,200 variants in 50 ms median,
down from 157 ms. That benchmark isolates candidate construction and
does not time collision checks. A separate
[palm prefilter replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/benchmark-palm-prefilter.log)
matched all decisions on three archived inputs but showed inconsistent
timing, so the existing palm check remains in use.

The shorter grasp approach now reuses collision results at exactly
matching sampled positions when the pose, geometry, and clearance
inputs match. Different sample positions and changed scene inputs
are checked normally. The
[paired sweep replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/benchmark-sweep-prefix.log)
preserved all 455 paired 60 mm and 40 mm decisions across three
archived scenes. Median paired check time changed from 252 to 132 ms,
448 to 228 ms, and 225 to 117 ms. These are timings for paired rejected
approaches, before retry planning and motion.

All five verified lifts in the edge run used a contact correction, which
previously prevented any grasp from entering the reuse history. The
workflow now records the commanded correction after the attained contact
checks and verified lift, and can try another stored seed if the nearest
one fails its fresh geometry checks. All native motion checks still run.
In the [history replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-verified-apple-history.log),
the prior corrected command passed the fresh geometry checks for trial
02. The other three subsequent scenes still needed a full fit. Trial 02
spent about 2.27 s on the full fit, which bounds the potential saving
before the fresh seed and native planning costs.

Automatic Preview geometry now waits 250 ms for an immediate Place and
is canceled when Place is accepted. Explicit Preview retains its direct
path. In the edge batch, Place followed the runner's staged receipt by
59–67 ms. The background source prep still ran during Execute and took
about 0.65–0.68 s. The amount of that work the live change avoids remains
unmeasured.

The [shell projection replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/benchmark-ellipsoid-projection.log)
preserved full grasp-fit reports and candidate order over seven repeats
per edge scene. It reused exact projections across translated candidates
and reduced individual fit medians by 4–39 ms. All comparison assertions
passed. Open3D reported one remaining allocation on interpreter teardown.

The [authorized destination replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-authorized-destination-routes.log)
planned the existing 100 mm alternatives for edge trials 02 and 03 at
75% speed, including pickup, loaded descent, retreat, and Reset. Moving
in +Y gave the shortest modeled nominal routes, 12.36 s and 12.32 s.
That saves 0.44 s and 0.15 s against the modeled directions used in the
physical runs, mostly in Reset. Those times are commanded motion alone.
Changing only the destination direction leaves too little time for jaw
travel, sensing, and settling to meet a 12.45 s cycle. The configured
destination policy remains the same.

At this checkpoint all 399 repository Python tests and 21 runner tests
passed. The [fresh bench image](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/route-preflight.jpg)
still showed no apple in the work area. No powered run was started.

The workflow can now reuse raw joint feedback from the matched native
Reset operation's final hold. It requires the configured home position
tolerance, stationary velocity, and at least three fresh samples covering
200 ms. Missing or insufficient history falls back to the existing
polling. The edge batch spent 0.32–0.49 s between native Reset arrival
and task completion. Savings from reusing that feedback are unmeasured.
The Reset history path now projects raw joint samples directly. It
returns the same encoded samples as the pose history without computing
forward kinematics for a joint-only check.

The [loaded lift and transfer replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-gated-loaded-lift-transfer.log)
accepted a stationary join in four archived attempts. Only 0.19–0.28 s
of the measured handoff remained after native settling. Actual lift
seam joints differed from the planned seam by 0.021–0.027 rad. A live
handoff would need the measured lift and grip check plus route
revalidation before lateral motion. The live handoff stays in place.

Native task arrival can now complete as soon as the existing 400 ms
raw endpoint window proves stationary arrival and the native controller
acknowledges completion. This path no longer waits for the separate
500 ms near-pose timer. The timer-based fallback, fault and timeout
behavior remain unchanged. The four successful edge Place commands
spent between 0.50 and 0.68 s total beyond the minimum hold windows
across their qualified arrivals. Those measurements are upper bounds
on the potential saving. The archive has terminal hold summaries and
lacks the earlier raw window for each arrival.

After an exhausted placement motion failure, the active task can now
attempt a checked setdown at the source where it picked up the still-held
object. It uses the normal loaded approach and measured release, then
retreats and returns to Reset. The original placement still counts as a
failure. If the setdown cannot be completed, the existing Reset recovery
continues. The
[trial 04 native planning replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-trial04-return-source-20mm.log)
admitted a 1.69 s loaded route to the original source through its 20 mm
observation pose. With the extended retreat and Reset, the modeled arm
motion took 6.80 s. The replay used the reconstructed payload and scene.
Measured setdown and availability for the next physical cycle are unverified.

The source setdown now checks fresh jaw obstruction and samples the
pickup footprint in current depth before attempting recovery. The
sampled area includes the 10 mm lateral release allowance. Before opening,
the measured payload must also be within that allowance and 10 mm
vertically of the original source. On five
[archived frames](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-source-support.log)
near the failure, the first three failed the footprint check and the
last two passed. A task-level regression covers returning to a refreshed
pickup pose, releasing, preserving the original failure, and returning
to Reset once.

A transient pickup depth failure before motion now has its own two
retries. Failed redetections count toward the same budget. The retries
keep the arm at its attained pose and leave the grasp-attempt budget
available. A replaced or cleared source still invalidates the task's
original observation.

The [short route grid](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-minimum-commanded-route.log)
found an 11.58 s commanded route for edge trial 02 using a 25 mm
standoff, 45 mm lift, and +Y placement through nominal retreat and Reset
at 75%. It kept the separate contact correction. Trial 03's two adjacent
archived frames rejected the tested approach geometries. Its exact
acquisition was not archived. The fastest approved modeled route leaves
0.87 s of the 12.45 s cycle target for all other work. The configured
motion distances remain unchanged.

The [release tracking replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/measure-release-hover-errors.log)
showed that trial 04 was 1.15 mm low at the observation pose and 14.41 mm
high after descent. The measured hover Z offset did not predict the
release error, so the existing correction stays based on attained release
feedback. A [fresh bench image](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/short-route-preflight.jpg)
still showed no apple in the work area.

The [partial-open finger replay](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/replay-partial-open-finger-sweep.log)
tested the current 80% pre-contact opening along the approach. None
of four archived fitted contacts cleared the modeled apple at that
opening. With the profile's tracking perturbations, the minimum
accepted openings were 96%, 85%, 88%, and 90%. The full pre-contact jaw
stage therefore stays after the checked approach. The archive did not
provide a fitted shell for trial 04's learned fallback.

The [wider infrared preflight](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/wide-bench-preflight.jpg)
also showed no apple on the work surface. Its final location remains
unconfirmed and the arm stayed unpowered.

Consecutive focused scans for the same label now wait for a synchronized
pair newer than both timestamps from the previous scan, when a new pair
is needed. The wait is limited to 500 ms. Logs retain both selected
capture timestamps. The last three zero-detection scans in edge trial
05 were about 300 ms apart, with the 6 Hz recorder receiving new frames
between them. Frame reuse is unlikely to explain that missing apple.

The [cycle timing audit](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/goal-timing-audit.json)
recomputed the 37.3365 s reference median and the 29.7430 s verified
median of the most recent physical batch at the same 75% arm speed.
The benchmark counts each iteration's detection, retries, Reset,
resting verification, and thermal check. The measured median improved
by 1.26×. The complete-cycle target remains 12.4455 s and at least four
of five verified placements. None of the tested motion routes plus
observed jaw travel fit that time, even before sensing and settling.

The current offline checkpoint passed 412 repository Python tests,
77 focused native tests, 30 launcher startup tests, Core type checking
and 679 Core tests, 427 WebXR unit tests, seven launcher browser tests,
and 17 WebXR browser tests with artifact validation. The combined
integration command stopped at OS dependency setup for lack of
noninteractive sudo. The focused jobs used the installed dependencies.
The [verification preflight](../../tests/recordings/run-id-20261130T200106Z-apple5-edge/goal-verification-preflight.jpg)
again showed no apple in the work area. A new physical batch and
verification of the latest recovery and timing changes remain blocked
on having a test object in reach.

After the apple was returned, the [resumed physical batch](../../tests/recordings/run-id-20261130T210910Z-apple5-resumed/summary.md)
verified all five placements on the first attempt. The median complete
cycle was 28.17 s at 75% arm speed, a 1.33× improvement against the
37.34 s reference. It meets the success-count target and remains above
the 12.45 s cycle target. The hottest between-cycle sample was 38 °C.
Final Reset and all seven motor-disable commands were verified.

### Placement handoff timing

The [resumed five-placement recording](../../tests/recordings/run-id-20261130T210910Z-apple5-resumed/summary.md)
at 75% arm speed provides the baseline for the next comparison.

| Recorded interval | Median |
| --- | ---: |
| Full cycle through Reset, resting verification and thermal check | 28.17 s |
| Execute to the full-scene check after verified release | 18.98 s |
| Commanded motion through the release check | 7.97 s |
| Execute to terminal, including Reset | 25.96 s |
| Commanded motion through Reset | 13.00 s |
| Execute elapsed time outside commanded trajectory intervals | 12.96 s |
| Controller trajectory complete to operation complete, summed across legs | 4.10 s |
| Request close to verified clamp | 2.38 s |
| Measured release pose to the full-scene clearance check | 1.14 s |

The endpoint interval is part of the time outside commanded motion. It
includes actual tracking settlement. Four cycles used a separate measured
contact correction, and all five required a retreat before Reset. Gripper
travel and planning also contribute to the interval outside commanded motion.
Halving the latest full cycle would require 14.09 s, leaving 1.08 s for
all work outside the recorded arm trajectories. The 2× threshold versus
the earlier 37.34 s full-cycle reference is 18.67 s. Execute to release
would need to reach 9.49 s at 2× against the latest placement baseline.
The recorded motion through release, clamp, and release handoff together
accounted for a median 11.32 s per cycle.

Task motion can now hand off after 200 ms of contiguous encoder feedback
with no more than 0.004 rad full-window span per joint. The same check
can certify a native completion if endpoint hold was already observed.
OpenYAM's phase-level check uses the shorter window and also checks
full-window encoder span. The apple jaw can advance from its precontact
waypoint as soon as fresh feedback confirms arrival while closing.
The contact stage, final clamp, and release still verify jaw settling.
The identical synthetic jaw trace advanced in 50 ms versus 150 ms.

Replay the handoff breakdown with `tools/measure-webxr-bench.py` against
the recorded `batch` directory. The offline checks exercise the new
feedback conditions. Whole-cycle improvement and grip repeatability
at the shorter handoffs remain unmeasured on the bench.

An offline rerun of edge trial 02's route grid with 1.5× the Cartesian
linear speed cap reduced the shortest checked route from 11.58 s to
10.85 s at the same 75% arm speed scale. The best replay used a 25 mm
standoff and 45 mm lift. These are trajectory timing estimates from the
archived geometry. The live speed profile and route settings retain their
existing values.

The follow-up uses a single checked 45 mm lift for an accepted placement.
Pickup-only actions keep their configured lift. A rejected route enters
the existing retry flow with the same lift height. The bench profile
uses a 25 mm fitted-apple standoff and a 60 mm/s Cartesian linear speed
cap, with the same acceleration limit and 75% arm speed scale.

On reconstructed routes from all five successful resumed placements,
the native offline planner accepted every route through Reset. Median
commanded motion fell from 12.64 s to 10.97 s through Reset and from
7.51 s to 6.42 s through the release pose. The geometry replay used
the archived measured Reset starts and modeled payload and release
poses. It does not measure optical correction, jaw travel, or tracking
on the revised route.

Lift hold verification now carries its continuous jaw sample interval
across the arrival timestamp. A simulated 750 ms lift needed 400 ms
after arrival to reach the existing evidence threshold, compared with
the old full 1 s wait. The latest 9.49 s Execute-to-release target
remains open.

### Ten-iteration short-lift hardware validation

The batch completed with zero verified placements. Iteration 01 grasped the
apple and reached about 29 mm of its 45 mm loaded lift. The 16 mm residual
exceeded the 11.25 mm arrival tolerance and the task went to Reset without
retrying lift. The apple then disappeared from the work-area view and the
remaining nine iterations exhausted their detection retries without motion.
No successful placement timing is available for comparison with the prior
18.98 s Execute-to-release median. Final Reset and seven CAN disable commands
were recorded.

[Batch summary](../../tests/recordings/run-id-20261201T144002Z-apple10-pace/summary.md)

The lift servo returned `EXECUTION_FAILED` before jaw verification ran.
Pickup recovery handled `HOLD_VERIFICATION_FAILED` and selected planning and
perception errors, so the lift arrival miss escaped without a retry. Keep
retry ownership at the loaded-lift step, use fresh attained pose and grip
feedback, and retry the original lift target up to twice. Treat a lost grip
as fresh pickup recovery. Exercise the recorded 16 mm miss in simulation
and assert that a held object is placed on supported bench surface and the
gripper is open before any routine Reset or shutdown after exhaustion.

Offline recovery replay from the recorded 29 mm lift found 74 camera-clear
footprints out of 374 candidates. With a fitted attachment proxy and
approximate recorded object bounds, the nearest camera-clear footprint was
134 mm laterally from the held apple. RoboPlan accepted the loaded set-down,
vertical retreat, and return to Reset from the first camera-clear candidate.
The modeled motion durations were 2.68 s, 1.40 s, and 2.94 s. This replay used
the archived RGB-D and joint data and did not dispatch hardware.

### Physical baseline with supported Reset

Four placements passed in ten iterations, with six motion-bearing iterations.
The verified-placement medians were 16.36 s from Execute through release
clearance and 24.19 s for the full cycle through Reset. Iterations 01 and 06
exhausted both loaded-lift retries with 12.05–12.39 mm stationary errors
against 11.25 mm tolerance. WebXR set the apple down before returning with
open jaws on both failures. The second set-down left the apple center
5–6 mm outside the batch’s configured source X minimum. Iterations 07–10
detected it but rejected staging before motion. The post-shutdown photo
confirms the apple remained supported on the workbench.

[Baseline report](../../tests/recordings/run-id-20261201T150408Z-apple10-supported-reset/summary.md)

### Ready and idle return simulation

The offline calibration compared 47 paired 50 mm pickup targets at 75% speed.
Three checked plans per target included transit and insertion. The selected
provisional preset, in arm joint order, was
`[-0.60, 0.05236, 0.616318, -0.407101, 0, 0]` radians. Modeled pickup median
and p90 were 3.625 s and 4.356 s from Ready, versus 3.739 s and 4.358 s from
Reset. The p90 margin was 1.43 ms. Checked post-release routes to Ready
were 2.344–2.971 s across four recorded placements. Ready to Reset modeled
1.300 s with the released object retained. Predicted shoulder and elbow
holding load magnitudes were 2.452 and 6.553 Nm.

The recorded failed lift replay found checked set-down, retreat and Reset
legs of 2.678 s, 1.400 s and 2.938 s. See the [offline commands](../simulated-tests.md).
Validation was offline as requested. The live profile leaves `ready_joints`
unset pending physical effort, temperature and clearance validation. The
16.36 s Execute-to-release clearance baseline still needs a measured
comparison on the revised workflow.

Ten modeled apple placements passed on archived geometry using the checked
planner and 100 mm shifts. Median commanded motion through retreat was
9.301 s and the median separate Ready leg was 2.718 s. Ten WebXR placement
fixture runs also passed with a simulated peer. The fixture exercises browser
drag, Preview and Execute with a cup. Fake-clock native tests exercise Ready
and held-object expiry, manual takeover, Stop and thermal cooldown.

### Physical ten-iteration apple batch on 9214dfb4

Nine placements passed the 25 mm horizontal resting-error criterion. All ten
dispatched motion. Iteration 01 exhausted grasp recovery and returned to Reset.
The run-local source X minimum was widened to −135 mm to admit the measured
starting apple. The live Ready preset remained disabled. Peak temperature was
30 °C and shutdown followed fresh Reset and open-jaw feedback, with CAN disable
commands recorded for every motor.

[Batch summary](../../tests/recordings/run-id-20261201T174317Z-apple10-idle-return/summary.md)

### Repeat ten-iteration apple batch

Eight of ten placements passed. Iteration 02 missed the resting tolerance at
29.4 mm and the correction found no reachable approach. Iteration 03 exhausted
loaded-lift retries. Both returned to Reset with open jaws. The live Ready
preset remained disabled. Peak temperature was 33 °C and CAN disable
commands were recorded for all seven motors after the verified final Reset.

[Batch summary](../../tests/recordings/run-id-20261201T175234Z-apple10-repeat/summary.md)

### Controller cutover evidence

The 20 cm recording reproduced a colliding start for ordinary Reset. The
backend trace also showed the original retreat exceeding joint 4's safety
margin. The offline release replay used the measured joints after the jaws
opened and a box reconstructed from the measured release center and recorded
source dimensions. The checked planner found a scoped withdrawal in 1.400 s
and a whole-scene Reset route in 3.753 s. The original release proxy rotation
was unavailable in the trace.

```bash
recording=tests/recordings/run-id-20261201T181503Z-apple10-20cm-live
.venv-integration/bin/python tools/replay-openyam-release-exit.py \
  --profile "$recording/profile.json" --backend-log "$(cat "$recording/backend-source.txt")" \
  --output .cache/openyam-20cm-release-replay.json

.venv-integration/bin/python tools/evaluate-openyam-ready.py \
  --recording tests/recordings/run-id-20261201T150408Z-apple10-supported-reset \
  --placements 02 03 04 05 --replay-count 10 \
  --output .cache/openyam-architecture-baseline-replay.json
```

All ten archived 10 cm planning cases passed at 75% speed. The median
commanded durations were 9.301 s through retreat, 2.718 s to Ready, and
1.300 s from Ready to Reset. The recorded pickup relabeling regression
retained identical grasp decisions for three labels. These were offline
planner and perception checks.

The current bench controller reported a non-resumable fault,
`OpenYAM feedback failed: send buffer full after retries`. A passive CAN
sample received no frames. The last motor report showed the arm away from
Reset with motors enabled. Fresh RGB-D showed the apple on the workbench
and only part of the arm in view. Current support and torque are unverified.
The controller and recovery service were left running. No new powered
placement or shutdown was dispatched. The camera and WebXR telemetry
snapshots are in `.cache/plan-bench-preflight/`.

The next pass added the agent's advisory displacement query against a selected
instance. It ranks candidates by distance error, covered destination clearance,
withdrawal joint-limit reserve, and total checked motion time. An alternative
outside the requested distance or range is returned for review without
admitting work. The ranked replay again passed all ten archived 10 cm planning
cases. The median time through retreat remained 9.301 s. A repeated measured
20 cm replay found the same 1.400 s withdrawal and 3.753 s Reset routes.

A new read-only native telemetry connection confirmed the same non-resumable
CAN fault. CAN counters remained stationary. A fresh camera view still showed
the apple on the workbench with only part of the arm visible. The native
runtime answered telemetry requests, while the launcher-hosted WebXR page did
not answer on its original port. No arm command was sent in this check.

Compact distance, bearing, and range batches now call the existing advisory
MCP skill for the current observation revision and stage its checked
destination through the normal WebXR controls. An optional speed checks the
active workspace profile. A rejected request leaves any nearby alternative
advisory. Release preparation now checks that the same scene, task ownership,
and measured joint positions still support the selected exit before recording
the pending release. Missing depth within an otherwise empty footprint keeps
the release proxy.

When the supervisor loses launcher status, it can attempt WebXR Reset through
the last launcher-issued endpoint only after the handshake confirms the
previously observed native runtime identity. Launcher shutdown still
requires both the launcher and fresh supported Reset evidence. The latest
read-only bench check again reported a non-resumable CAN fault.

The checked release now retains its withdrawal trajectory. Native dispatch
reuses it only for the same task, target, contact scope, planning scene, and
exact measured start. A no-effect start rejection permits one fresh
withdrawal plan. The native controller still checks whole-scene clearance
from measured feedback after motion. Focused tests cover changed starts
and scenes, retired generations, and the scoped fallback.

The scene registry now records the measured footprint when placement or
supported Reset confirms release. It retires the selectable instance until a
fresh camera observation uniquely matches the footprint and dimensions. That
scan atomically restores the instance ID with a new revision. Acquisition
before the latest confirmed release cannot commit over the catalog. A covered
empty footprint retires unmatched release evidence. Ambiguous detections
retain separate identities. Native replacement of occupied collision geometry
still needs pickup contact scoped to the selected instance.

Read-only native telemetry again showed the same non-resumable CAN fault.
CAN counters remained unchanged and no arm command was sent.

Occupied release footprints now replace the temporary collision proxy with
the fresh observed box at native scene commit. Covered empty footprints
remove their proxy. The pickup planner allows contact between the selected
observed box and the finger links while checking the remaining scene.
The verified attachment represents only that source while held. A lift can
retire the previous footprint after fresh depth confirms it is fully visible
and empty. Recovery from interrupted pickup can use a scoped exit only if
fresh open jaws and collision checks confirm that the selected finger contact
is the only blocker.

The recorded 10 cm paths failed at pregrasp under strict source-box collision
checking because of the conservative finger sweep volumes. The scoped source replay
passed 10/10 with a median 9.301 s through retreat. The separate bench
telemetry probe still reports a non-resumable CAN fault.

```bash
.venv-integration/bin/python tools/evaluate-openyam-ready.py \
  --recording tests/recordings/run-id-20261201T150408Z-apple10-supported-reset \
  --placements 02 03 04 05 --replay-count 10 --observed-sources \
  --output .cache/openyam-observed-source-replay-scoped.json
```

Release verification now also retains the checked return trajectory. The
native joint planner can reuse it for the same task, target, speed, unloaded
scene, and exact measured start. If the measured start changes after adoption,
Ready gets one fresh plan. The 20 cm replay again found a 1.400 s withdrawal
and a 3.753 s return to Reset. The combined application and AR Python suite
passed 1,709 tests with the vendor's asyncio mode. Read-only telemetry still
reported a non-resumable CAN feedback fault, with no change in CAN counters.

Task-bound Ready and home now share the same single retry when native
dispatch confirms that a checked joint start changed before any effect.
A retired task cannot retry. Priority WebXR Reset still plans its canonical
zero target within the new native recovery epoch, using its current speed
request and fresh release and joint evidence. The gateway and supported
Reset tests passed 183 cases. Read-only telemetry again reported the
non-resumable CAN feedback fault. No arm command was sent.

The WebXR integration gate exited successfully. It included 487 application
tests, 1,258 AR tests, 319 launcher tests, four mock manipulation contract
tests, Core and WebXR unit suites, seven launcher browser tests, and all
18 WebXR browser tests, including the persistent Reset blocker case.

Supported release during Reset now checks the return against the native
limit-clamped zero target. Ordinary placement still checks the configured
Ready or home preset. The supported Reset and native runtime tests passed
137 cases, and AR strict typing passed. The bench telemetry still reported
the non-resumable CAN feedback fault. No arm command was sent.

Release preparation now checks the Reset return at the request's effective
speed. The speed applies only to the recovery task reservation, and the
native Reset planner still checks fresh feedback at its own dispatch.
The application and native Reset suites passed 169 focused tests.

The 20 cm replay now calls the same joint-limit-clamped target calculation
as native Reset and records the speed and joint target in its output.
At the profile's 0.75 speed scale it again planned 1.400 s of withdrawal
and 3.753 s to Reset. The focused supported release and native runtime
suite passed 138 tests. The live CAN counters stayed unchanged and
read-only telemetry still reported the non-resumable feedback fault.

Placement and arm recovery now remain independent after release. A fresh
scene scan can verify a placement after a known return failure while the task
still owns the operation. Uncertain motion or a retired task skips this scan.
A failed return still stops the batch, and the receipt distinguishes a
confirmed placement from release alone. The gateway and supported Reset
suites passed 199 tests. Bench telemetry still reported the non-resumable
CAN feedback fault.

Priority Reset now reports the controller's exact protection reason and
waits for protection to clear before retrying the same request. The native
task runtime passed 33 tests, including a fault that ignored changed scene
evidence until protection cleared. The live controller still reported
`OpenYAM feedback failed: send buffer full after retries` as non-resumable.

Each distance query now shares one lazily generated pickup proposal sequence
across checked destinations, including advisory alternatives. Every
destination still gets its own motion checks. Fallback proposals stay lazy.
The placement-query, workflow gateway, and intent suites passed 205 tests.

The combined application and AR Python suite passed 1,736 tests and the
batch runner passed 27 tests. The 10 cm planning replay with observed-source
collision proxies again passed all ten cases. Read-only telemetry showed
a stopped arm and stale observations under the non-resumable CAN feedback
fault. The SocketCAN transmit queue was empty when inspected, with no change
in packet counts. The current arm position and torque state remain unverified.

The latest mock manipulation contract and combined Python suite passed
with the native jaw dispatch fence and prepared-release joint and scene
checks. Read-only telemetry showed advancing WebSocket measurement timestamps
over identical joint values while CAN packet counts remained fixed. The
controller still reported its non-resumable feedback fault. The timestamps
do not establish fresh physical feedback or a supported arm state.

The installed dimOS coordinator constructs each aggregate joint state with
the tick's wall-clock time in `dimos/control/tick_loop.py` and republishes
that timestamp. AR preserves the incoming timestamp. This explains how the
live WebSocket clock can advance while CAN counters and joint values are
unchanged. The integration now withholds the measurement timestamp for a
non-resumable controller fault and rejects that feedback for motion. The
dependency's timestamp semantics remain an upstream issue.

The updated evidence reporter read copies of both saved physical batches.
Recounting the final try of each slot with the current success criteria
gave 4/10 at 10 cm with a median Execute-to-terminal time of 22.128 s for
successful slots. At 20 cm, the result was 0/10 after one physical attempt
and nine unstarted slots. The 20 cm batch stopped because the withdrawal
start was in collision. These are historical physical baselines. The
10/10 planning replay is a separate offline result.

The 20 cm replay now accepts a world-frame obstacle through
`--obstacle-box X Y Z DX DY DZ`. An added box at
`0.055 -0.495 0.125 0.05 0.05 0.015` metres caused Cartesian collision
post-validation to reject the release before jaw opening. The same
recorded joints without that added box produced the 1.400 s withdrawal
and 3.753 s return. This is a changed-constraint planning replay.

The next physical 10 cm apple batch finished at 0/10 with two motion-bearing
attempts. A preview-selected grasp failed the live insertion collision check.
The second attempt completed pickup and lift, then stopped on destination
support evidence. Reset set down the apple near X = −171 mm. All remaining
previews exhausted their retry budget on support evidence. The arm reached
settled Reset with open jaws, and the passive observer recorded all seven
motor-disable commands. The run is `run-id-20261201T203831Z-apple10-metric`.

The next physical run, `run-id-20261201T204920Z-apple10-metric`, extended the
run-local X minimum to −220 mm and used the directly calibrated optical pose.
All ten requests were rejected before motion. Audit of the scan evidence
found eligible footprints in seven of the first nine captures. The full
route still failed to establish a clear grasp and destination. The recorded
optical transform matched the calibration export. Reset and open jaws were
confirmed before shutdown, with all seven motor-disable commands observed.

The physical run `run-id-20261201T210146Z-apple10-metric` reached motion
in three attempts. Two attempts reached contact, then exhausted retries
after the checked bite was too shallow or unbalanced. The fourth slot
lifted the apple and missed a positioning target by 15.7 mm. A set-down
height miss blocked the initial Reset. A second WebXR Reset recovered
in the same native session. Fresh Reset and open jaws preceded launcher
shutdown, and all seven motor-disable commands were observed. The batch
recorded zero verified placements, four failed slots, and six unstarted slots.

Calibrated forward kinematics of the final lift miss in
`run-id-20261201T210146Z-apple10-metric` reconstructed a 29.39 mm rise
against the 45.00 mm target. The 15.61 mm vertical shortfall dominated the
1.59 mm horizontal error. The newer transit tolerance does not admit this
case because the measured rise falls below the 33.75 mm clearance threshold.

The next physical run stayed at camera-only preflight
(`run-id-20261201T211358Z-apple10-metric`). The previous recovery left the
apple near the arm base at (−179.8, −17.6, +17.5) mm by registered box
center. Offline replay from fresh unpowered RGB-D verified no round-shell
contact and found no eligible destination into the batch area at the
tested distances from 100 to 350 mm. The launcher remained idle.
