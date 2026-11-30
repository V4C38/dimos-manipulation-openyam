# Five consecutive physical Place attempts, 2026-11-29

The tests used the production WebXR bounding-box leases and Place action
from one calibrated bench, with an emulated Quest browser and live
RealSense localization. Backend run `20261129-153215-f7bb`. Five operator
requests reached physical motion. The first two ran advisory Preview
before Place. The last three shared one browser and went directly to
Place, which still required the normal exact execution receipts.

| Attempt | Record | Place to result | Physical outcome |
| --- | --- | ---: | --- |
| 1 | a2 | 22.69 s | Jaw obstruction at 0.564, then aperture 0.002 after lift. Grip lost. |
| 2 | a3 | 27.58 s | First contact was 13.94 mm asymmetric. Second hit scene insertion clearance. No close. |
| 3 | r3 | 27.29 s | First attained contact hit scene clearance. Second was 14.71 mm asymmetric. No close. |
| 4 | r4 | 29.04 s | Both attained contacts hit scene insertion clearance. No close. |
| 5 | r5 | 27.78 s | Both attained contact point sets exceeded the accepted fit envelope. No close. |

All five returned home at 0.01993 rad maximum measured joint error.
Protection remained normal through the last attempt. The CAN monitor
recorded torque-disable commands for motor IDs 1–6 and 8. Launcher
returned ready and the blueprint stopped. The last two result-to-next
click intervals were 2.32 s and 2.15 s. The apple did not reach either drop
target. The DUPLO was visible in RGB-D but omitted by prompt-free Detect
Objects. An offline targeted scan labeled it `red object` at 0.806
confidence and produced checked plans. Physical grip remains unverified.

For the grasp that closed, the measured depth crop supported one visible
jaw (0 left and 179 right points). The fitted shell predicted bilateral
travel with 6.59 mm asymmetry. RGB at close shows the fingertips at the
apple's edge. Their oblique view and occlusion prevent a direct contact
area measurement. The object stayed on the bench during lift. The other
requests failed their attained-pose checks before gripper command.

Exact execution preview receipts took 0.43–0.59 s to render and then
usually 2–40 ms to dispatch. Initial planning took 2.39–3.58 s to first
exact frame. Repeated attempts often spent 1.5 s in native endpoint hold
before the separate fresh stationary check. The hold was confirmed 16
times. The useful improvements are to reuse fresh measured dwell evidence
and propose grasp candidates with contact farther onto both pads.

Local evidence is under `.cache/bench-five-{a2,a3,r3,r4,r5}/`.
`control.jsonl` is the WebXR wire trace, `backend.jsonl` the backend slice,
and `stages/index.json` aligns scan, request, preview, motion, feedback,
jaw and terminal events to RGB JPEGs and 16-bit millimetre depth PNGs.
The raw synchronized archive under `.cache/bench-five-rgbd/` retains the
camera intrinsics and both capture timestamps. A2's early frames may
come from `.cache/bench-five-01/rgbd/`. The motionless DUPLO scan is
excluded from the count. The second browser preview during the initial
setup is excluded too, before exclusive control was confirmed.

## Follow-up build

Added bounded staged Preview preparation, evidence-backed early endpoint
settling, 25 mm measured transit/retreat tolerance, a proportional lift
tolerance, one retry by default, and short contact failure reasons.
Grasp contact is still checked at the measured pose. A more precise
offline finger CAD bound admitted deeper modeled shell contacts, but the
measured obstacles or bench rejected them across three recorded scenes.
Those deeper grasps were excluded from the live build.

The repeat session `20261129-154701-7a52` first returned to home after
joint 0.35 rad sag during unpowered rest. Then two hardware Place requests
finished before the launcher received a shutdown. Request 1 ended
`No clear grasp found`; request 2 accepted a trajectory and reached two
contact poses. At 8.67 mm error the first conflicted with scene geometry.
At 11.02 mm the second cleared that geometry but had 12.74 mm modeled
jaw-travel imbalance. Both checks happened before close. Fresh home
returned at 0.02232 and 0.01993 rad error. Repeat evidence lies under
`.cache/bench-repeat-r{1,2}/` and `.cache/bench-five-repeat-rgbd/`.

Current acceptance target is at least 9 successful physical attempts out
of 10. An attempt begins with a fresh detection and a WebXR Place request,
and succeeds when the object leaves the bench securely, reaches the
marked destination, releases under control and the arm reaches home.
Automatic retries count inside their original Place request.

The restarted repeat session `20261129-155211-2735` ran the remaining
three requests. Each physically reached pregrasp and then timed out,
without an insertion or close. For the first, measured error at the
timeout was 4.78 mm and about 0.38°, with joint velocity at or below
0.0074 rad/s. The lifecycle log records a repeated
`AttributeError: 'list' object has no attribute 'unavailable'` in the
endpoint sample reader. Normal advancement was interrupted after native
trajectory completion. This build caught the instrumentation change
between its producer and consumer modifications. The three failure
times were 16.51, 17.14, and 15.70 s and do not establish expected
execution time on a consistent build.

All five repeated requests returned home. The final stop recorded
torque-disable commands to IDs 1–6 and 8. Color, depth, and stage logs
are in `.cache/bench-repeat-{r1,r2,r3b,r4b,r5}/`. The two interrupted
preflight scans did not issue Place and were excluded.

## Stable runtime and first live contact correction

The compatible endpoint sample reader passed the native timing and task
ownership regressions. The stable `20261129-155933-8a26` bench run
eliminated the lifecycle exception. In two apple attempts, the first
reached clear but asymmetric contact and performed the bounded correction.
The corrected actual pose differed 6.67 mm from its target and conflicted
with the measured scene before closure. It tried a second approach and
again found uneven contact. The second request failed on scene clearance.
Both returned home at 0.01993 rad maximum joint error. The measured
stationary fast-path samples looked stale because each read rebuilt a
native kinematic scratch context per sample, taking 80–226 ms.

The targeted DUPLO scan produced a regular WebXR box at
(−78.5, −441.5, 18.4) mm. Staged 40 mm toward negative X. The pipeline
rejected all 119 initial and 1,009 fallback proposals. The most frequent
reasons were approach angle, support-plane clearance, and absent observed
opposing contact. No insertion or close occurred. The checked reset
settled at 0.02232 rad, slightly beyond the old 0.020 rad workflow limit,
and the independent bench verifier recognized the supported home pose.
All seven torque-disable commands were recorded. Evidence is in
`.cache/bench-stable-{a1,a2,block-duplo}/` and
`.cache/bench-stable-rgbd/`. No stable-build physical placement passed.

The three batches are indexed under
`.cache/physical-tests/2026-11-29-openyam/` with per-attempt notes,
control/backend logs, verified home feedback, and stage image/depth pairs.
The index links the original captures so the replay paths keep working.

## Lateral correction and quicker measured settling

Run `20261129-161552-7ded` tested two further apple Place requests. The
same-datum measured feedback optimization activated ten times on the
physical arm. Verified endpoint holds were 0.410–1.051 s before the native
completion receipt, versus the older 1.5 s fallback. Both attempts still
failed actual insertion-clearance checks before close. Both returned home
at 0.01993 rad maximum joint error, and all seven CAN torque-disable
commands were observed. Color/depth event pairs are in
`.cache/bench-lateral-{a1,a2}/stages/`; synchronized frames in
`.cache/bench-lateral-rgbd/`.

The positive rectangular-object diagnostic relied on removing pixels at
which the original camera had no valid depth. Same-pixel depth agreement,
neighbor corroboration, and measurement-bounded ownership kept those
pixels in the scene. No pose passed all checks under that conservative
construction, so the diagnostic-only ownership change was removed. The
targeted scan itself remains a valid way to select the DUPLO for inspection.

## Stationary closure collision replay

The manufacturer meshes split into three connected pieces per finger.
Sweeping each piece through the entire calibrated jaw stroke preserves checks
for the bench, housing and non-target depth points without extending the
fingertips beyond their physical length. The larger authored geometry still
belongs to arm motion checks. On archived run `20261129-161552-7ded`, this
distinction cleared two attained contacts with usable modeled apple bite.
The other second-attempt contact still collided with a measured point in the
actual left finger sweep and must remain blocked. This result is an offline
geometry replay. Grip, loaded lift and placement still require verification.

RoboPlan also found a 100 mm attached lift from each replayed viable encoder
start with the original motion model. Use `tools/replay-grasp-contact.py
--stationary-close` to select the closing sweep in candidate replay. The
normal candidate screening still uses the approach sweep.

### Live stationary-close verification

Run `20261129-162311-0332` completed one of two WebXR Place attempts.
The first correction changed the measured bite from 42.23 to 34.11 mm,
closure settled at 0.675, and hold verification passed following a 100 mm
commanded lift. The apple was released and the arm reset at 0.01993 rad
maximum error. The next scan put the apple 5.7 mm horizontally from the
staged target. In attempt two, the 43.08 mm bite had 3.76 mm modeled
imbalance, so it closed without a correction. Closure settled at 0.542,
then fell to 0.002 during lift. The arm reset and all seven torque-disable
commands were observed. Color and depth are indexed at
`.cache/physical-tests/20261129-162311-stationary-close/`.

On the successful attempt the pregrasp trajectory ended 1.69 s before
insertion dispatch. The checked loaded path took 0.954 s, followed by a
0.700 s gap before the first arm dispatch. Removing duplicate full-state
reads saved about 0.19 ms in offline dispatch admission. Those numbers leave
substantial presentation, motion completion, and sequencing time to address.

The follow-up adds an optional depth correction for a balanced stationary
apple grasp measured shallower than the preferred 40 mm bite. A rejected
correction plan leaves the previously verified stationary grasp available.
A dispatched correction must still pass fresh attained-geometry checks
before closure. On B2, two adjacent frames allowed a 5.74 mm checked
correction in replay, while the exact recorded frame blocked the start.
The next live run will also log exact-preview presentation and native
admission durations separately.

The dispatch follow-up reuses scene, attachment and model references on the
retained plan while fresh native validation still checks them at dispatch.
The task ledger now publishes executing status only on the phase transition,
so later segment receipts avoid another synchronous status broadcast.
The exact visual receipt remains required for each segment. The follow-up
passed 91 focused tests and 246 Python integration tests.

### Far-position bench session

Run `20261129-163800-0803` sent one Place request. Fresh Preview passed,
but both measured contacts failed object fit at 5.76 and 5.58 mm tracking
error. The arm returned home at 0.01993 rad without closing. The next two
fresh detections shifted by more than the exact replay's 2 mm source
tolerance, so neither issued Place. This batch stopped short of three
physical attempts. All seven motor disables were recorded. Evidence is
under `.cache/bench-far-fresh{,-2,-3}/` and `.cache/bench-far-rgbd/`.

Seven complete retained previews took 471–656 ms (506 ms median).
The following native admission took 15–45 ms (24 ms median). Exact visible
playback is configured for 400 ms. The duplicate status broadcast and
plan-context lookup are gone, and the new split timing shows where the
remaining delay lies.

### 100 mm apple placement batch

The 16:53–16:56 CET batch on run `20261129-165218-6fe6` used one emulated
WebXR client and the physical arm and camera. Each issued Place used a fresh
detection and a successful full advisory Preview of a 100 mm world-X move.

| Attempt | Result | Home verification |
| --- | --- | --- |
| 01 | Measured grasp fit rejected before close. Execute to terminal took 25.9 s. | 0.01993 rad |
| 02 | Measured grasp fit rejected before close. Execute to terminal took 28.7 s. | 0.01993 rad |
| 03 | First measured preclose failed grasp fit. Launcher shutdown interrupted recovery before a client terminal result. | Final backend parking sample was 0.0203 rad |
| 04–05 | The launcher shut down before these attempts started. | — |

No apple was placed during this batch. The blueprint received SIGINT at
16:55:56.843 CET after the near-home sample. The initiating cause and
individual motor-disable frames were not captured.

Across 14 retained dispatches, median presentation was 626 ms and median
native admission was 39 ms. Evidence lives in
`.cache/physical-tests/20261129-five-apple-10cm/`. The batch formatter
matched 138 stage timestamps to RGB and depth frames and exported them
alongside the per-attempt logs. The complete local integration gate passed,
including all 17 Playwright browser integration tests.
