# Offline bench investigation, November 28

The attached arm was unavailable. The investigation used saved logs, encoder
snapshots, RGB-D data, recorded GraspGenX proposals, and hardware-free planning
workers. A checked trajectory demonstrates feasibility in its scene and model.
Actual grip friction, load retention, timing under CAN faults, and apple
placement require a separate physical test.

## What each bench run established

| Run (local clock) | Last verified stage | Failure |
| --- | --- | --- |
| 21:45 | Contact and provisional closure at 0.637 aperture | The loaded planning worker took about 8.4 seconds to start. The original reservation deadline expired even though the client renewed the same task. |
| 21:51 | Physical apple lift, confirmed in D435i imagery | The arm settled 12.45 mm from the lift target against a 10 mm tolerance. A later image showed the apple on the bench. |
| 21:55 | Preview and checked physical approach | Attained insertion collision at 11.76 mm pose error. The alternate pregrasp then failed settling. |
| 21:59 | Two physical approaches | Attained support-plane checks kept the jaws open. One retreat was rejected by collision post-validation. The left conservative finger sweep overlapped the modeled bench by 0.98 mm. |
| 22:42 | Detection and planning only | Pregrasp IK and loaded preplace joint 4 safety margin failures. No grasp motion. |
| 22:45 | Preview, two physical approaches, and both retreats | Neither attained pose kept enough apple points in the jaws at 8.77–9.37 mm tracking error. |
| 22:51 | Contact, provisional closure at 0.133 aperture, and a checked lift motion | Sustained hold failed. The later RGB-D image showed the apple on the bench and the jaws near closed. The stale payload lock subsequently blocked Reset. |
| 22:59 | Separate hardware stop | CAN reported a send buffer full after retries. Four requested E-stops in the preceding trace had resumed successfully. |

There is evidence of one physical apple lift and no verified 5 cm placement.
The 22:51 run's completed lift motion alone does not prove the apple moved with
the arm. The firmware's jaw position is normalized. The native joint travel is
48.65 mm per slider, with two mirrored fingers. The change in modeled jaw
separation from closed is therefore approximately 13 mm at a 0.133 reading and
59 mm at a 0.610 reading. This is a model-based conversion, not a measured grip
force or evidence that the apple was centered. Native configured grip current is
0.15 A. No measured force or friction data justifies changing it offline.

## Calibration and tracking are separate

At identical encoder vectors for three saved working poses, nominal versus
the folded-constrained trial disagreed on TCP position by 58–75 mm. A fourth
held-out RGB-D frame supported the constrained trial with a 3.8 mm median
distal surface residual. The post-calibration sustained pose errors are
typically much smaller. In the last physical run, pregrasp residuals were
2.2–5.2 mm and Cartesian endpoints were 3.5–10.6 mm. These residuals use the
active FK model and do not independently measure the physical TCP.

The trial offsets remain local to the recorded bench profile used during those
physical runs. The committed default profile still uses manufacturer joint
origins. Reproductions should record the specific profile loaded by the
launcher, rather than assuming the two models are interchangeable.
For offline reproduction, the trial's joint 1–6 origin offsets in radians
were `[-0.09706059, 0.01782618, 0.02241343, -0.31615661, -0.01780559, 0.09745578]`.
They are recorded here as evidence from this bench, pending independent
validation across more of the physical workspace.

## Native planner replay

The replay reconstructed the object boxes and grasp poses from the recorded
runs, started at a common folded encoder vector, and planned the same 5 cm
world-X shift through approach, loaded lift, loaded place, and unloaded
retreat. All workers ran without the hardware interface.

| Recorded source run (startup time) | Nominal | Folded-constrained trial |
| --- | --- | --- |
| 21:43:54 | 1,063 samples | 1,060 samples |
| 21:57:00 | Pink IK rejected both recorded orientations | 1,133 samples |
| 22:44:13 | 1,112 samples | 1,107 samples |
| 22:47:09 | 1,086 samples | 1,076 samples |

The later-run cases used logged poses and box bounds, since their raw
post-detection point clouds were not archived. The original archive repeated
the actual point-cloud grasp filters before planning. It checked a full
5 cm path (1,088 samples), a separate translated scene with the apple
10 cm farther along Y (1,092 samples), and the original scene with an
additional 20-degree destination yaw (1,069 samples). The translated case
shifted apple points and candidate transforms while keeping the fixed scene.

After the amend, the folded-constrained profile passed all 24 grid cases.
The grid used the two archived source positions, 5 cm in each of four
world XY directions, and destination yaw of −20°, 0°, or +20°. The
checked paths had 1,059–1,128 samples and 10.55–11.24 seconds of planned
motion. The detailed trace is `.cache/offline-pick-placement-grid.log`.

The cross-start run checked 64 of 64 paths through retreat, crossing four
archived apple locations, four measured starts and four 5 cm directions.
The raw-scene holdout checked 22 of 24. Two placements near the base were
rejected. One inspected Cartesian path intersected link 2 and the right
finger sweep. The updated preview reports the failure from the furthest
reached stage. See `.cache/offline-cross-start-placement.log` and
`.cache/offline-near-placement-diagnostic.log`.

Another 64 paths used 5 cm diagonal shifts and ±20° destination yaw.
The native planner checked 60. All four rejections were the same farther
southeast target at −20° from different starts. Shorter preplace, shorter
lift, and a checked opposite wrist orientation did not recover that exact
target. See `.cache/offline-diagonal-placement.log`.

The visible object box misses roughly 23 mm of underside in the original
D435i capture. All 16 paths in a conservative payload-envelope sweep still
passed on the flat bench, including the larger 86 × 82 × 59.8 mm proxy.
The independently fitted slope is about 2°. Bringing that surface into the
planner exposed millimeter-scale lift and placement conflicts with a
horizontal box. Orienting the box to the measured support plane restored the
+5 cm X route. The uphill route also needed a 2 mm modeled release gap.
These were sensitivity tests. The configured collision assets and bench
profile remain unchanged.

Both profiles also planned pickup from the saved encoder vector associated
with the Reset incident. That tests geometric feasibility from the vector.
It does not reproduce the stale payload state, hardware reset, or CAN fault.

A separate replay started the loaded planner at each of two attained lift
encoder vectors, using the measured contact transform and logged box bounds
to reconstruct the rigid payload. All six cases completed loaded transit,
placement and retreat for zero or ±5 cm world-X offsets. The +5 cm routes
required 415 and 446 samples. This checks that the recorded states had viable
remaining placement paths if the apple stayed attached. The log is
`.cache/attained-lift-placement.log`.

## Replay of attained contact errors

The replay took 11 complete observed target-to-encoder-FK errors from seven
runs with the active trial calibration. It applied each error, in tool
coordinates, to 13 nominally valid planning options regenerated from the
archived GraspGenX proposals and point cloud. Options include repeated
approaches to some identical contacts. Each case reran the actual jaw
capture and stationary collision checks. The median measured translation
was 8.77 mm. The tool-axis median offset was approximately
[-3.89, -2.29, +4.09] mm, but the sign changed across samples.

| Attained error used in replay | Passed | Insufficient capture | Scene collision |
| --- | ---: | ---: | ---: |
| Full recorded error | 18 | 78 | 47 |
| 75% | 24 | 78 | 41 |
| 50% | 33 | 76 | 34 |
| 25% | 64 | 43 | 36 |

This is a stress replay on one fixed scene. It proves that physically
plausible tracking error can invalidate a checked contact, not how often
any future physical test will work. Even quarter-scale error rejected a
majority of these options. Simply increasing placement tolerance or applying
one fixed TCP correction would not address the observed capture failures.
Evaluate capture and collision margin together and measure the result
before commanding closure.

Separating the two components of each recorded endpoint error on the same
143 pose/error pairs gave 14 passes with translation alone and 121 with
rotation alone, compared with 18 with both components. The rotation-only
failures were all scene collisions. Translation alone reproduced all 78
insufficient-capture counts. This replay points to position error as the
first variable to address on this archived scene. The errors are derived
from encoder FK, so this comparison does not establish where the real jaw
was relative to the apple. See `.cache/contact-error-components.log`.

Removing only the world vertical translation raised the pass count to
40 of 143 and reduced insufficient capture from 78 to 31. Removing
horizontal translation left all 78 insufficient-capture results and
14 passes. Removing only tool-axis translation also reduced capture
failures, from 78 to 30, but raised scene collisions from 47 to 77.
Improved vertical tracking is the first target in this scene, but
unconditionally commanding a deeper insertion would trade one failure
mechanism for another. See `.cache/contact-error-axis-ablation.log`.

The archived plan endpoint joints reproduce all 11 contact targets to the
logged precision under the folded-constrained model. Substituting the
planned value of joint 2 alone into each attained encoder vector reduced
median vertical TCP error from 6.28 to 2.33 mm, and median total error from
8.77 to 5.96 mm. Fixing joints 3 and 4 individually reduced median vertical
error to 4.76 and 5.71 mm. This identifies leverage for a controller-side
investigation, without assuming one correction offsets the different signs
of joint 2's error. See `.cache/contact-joint-contribution.log`.

Joint 2 lagged its commanded direction on all 11 approaches. Replacing only
half the measured joint 2 error in each endpoint produced 22 geometry passes
out of 143, versus 18 unmodified. Replacing the entire error produced zero
passes because the remaining joint errors changed the capture balance. This
rules out tuning one axis in isolation based solely on Cartesian error.
See `.cache/contact-q2-ablation.log`.

A separate 4,860-pose grid generated from the cloud center, with 0°, 16°,
and 28° tilt and independent yaw, offset, and height, found three poses
that could pass a 40 mm checked insertion. The best passed only one of
the eleven recorded endpoint errors. Favoring vertical poses is still
appropriate for candidate ordering, but dense grid search alone does
not solve the contact margin. See `.cache/contact-global-top-down.log`.

## Contact correction screening, November 29

An offline counterfactual tried inverting 25%, 50%, 75%, or 100% of each
observed error. It required both the modified command pose and the predicted
attained pose to pass the same stationary geometry check. Even with the
optimistic assumption that the first error repeated exactly, correction
increased passes from 18 to 28 out of 143. Applying a residual from a different
recorded run gave 166 passes out of 1,300 comparisons, including cases that
already passed before correction. This was an endpoint screen without
trajectory or grip physics. It does not support deploying inverse-error
correction for the 9-in-10 reliability target.

Tracing each of the 47 scene-collision rejections to its first intersecting
mesh found 27 left finger-sweep hits and 20 right finger-sweep hits. Every
case had an intersecting point within 6 mm of an observed apple point.
That proximity does not identify the point as apple. Compare the hits
against synchronized segmentation masks and support-plane samples before
changing scene exclusion. Keep palm and support-plane checks intact.

The exact proposal archive has no synchronized RGB-D mask in the saved
captures. The nearest preserved RGB-D frame is about 98 minutes away.
Enumerating all intersecting meshes yielded 70 mesh hits across those 47
cases. In 38 hits at least one point was more than 6 mm from the observed
apple surface. The lowest intersecting point was 30 mm above the modeled
bench. This excludes the modeled bench plane as the immediate cause in
these samples, while leaving individual point labels unresolved.

A translation grid at −6, 0, and +6 mm on each tool axis around existing
grasp contacts yielded 21 distinct poses that passed nominal geometry.
The best shifted and unshifted poses each passed 4 of 11 recorded errors.
Even allowing a different grid pose for each error, the union covered
only those same four errors. This does not justify deploying a larger
local translation search alone. Replays are saved under
`.cache/contact-collision-distribution.log` and `.cache/contact-local-grid.log`.

Adding ±15 degrees of tool roll and ±25 degrees of tool yaw to that
translation grid produced 22 distinct nominally valid poses. The best
pose still passed only four of the eleven recorded errors, and the union
across poses also covered just four. The replay used the same stationary
capture and collision checks and did not invoke motion planning.
See `.cache/contact-rotation-grid.log`.

The replay is repeatable with `tools/replay-grasp-contact.py`. Supply the
workspace JSON with `--workspace`, the archived GraspGenX scene NPZ with
`--archive`, one `--log` per JSONL run to include, and an `--output` JSON
path. The resulting contact matrix uses the same nominal proposal ordering
and attained-contact rules as the workflow. The sample here used
`.cache/live-apple-grasps-extended-20261128.npz` and the seven recorded runs
starting 21:39:26, 21:43:54, 21:49:53, 21:53:41, 21:57:00, 22:44:13,
and 22:47:09.

An exploratory MuJoCo replay used an ellipsoid proxy from four RGB-D shape
fits, manufacturer-derived distal pads, and an actuated virtual wrist. One
centered low-pose control reliably moved the proxy 5 cm. The model failed to
reproduce the photographed 21:51 lift at the attained encoder pose, so its
dynamic outcomes are unsuitable for production ranking or for estimating
grasp reliability. Logs are `.cache/offline-finger-physics-pad.log` and
`.cache/offline-finger-physics-known-lift.log`.

### Live depth verification replay

The updated live corroboration checks each projected pixel once. It accepted
all 12 directed repeat captures of the apple at the same location and
rejected all 18 cross-location comparisons. The six source captures use
the actual replayed YOLOE masks and measured D435i depths. See
`.cache/replay-live-pickup-depth.json`.

Raw-mask boundary experiments recovered some excluded apple pixels, but
the nearest proposed expansion also deleted points on a synthetic,
physically separate neighboring object. A narrow depth threshold did not
separate every occluding neighbor at the same rays and rejected a material
fraction of true fringe pixels across repeated D435i frames. Keep the
production exclusion footprint unless independent labeling can resolve
that ambiguity. See `.cache/offline-cal-boundary-exclusion.json` and
`.cache/offline-cal-neighbor-adverse.json`.

### Fresh GraspGenX inference on archived views

For the two seeds whose loaded lifts failed in both placement directions,
I replayed a different saved proposal batch from each identical RGB-D
capture. Seeds 828 and 149 recovered all four routes through retreat.
Preview already requests a second batch after exhausting the first.
This replay used selected replacement batches and does not estimate the
success rate of a random retry. See `.cache/offline-lift-retry.log`.

Across the full saved-seed matrix, there was at most one failing
proposal batch per capture. Pairing distinct seeds in every possible
order gives 228 two-batch route combinations that each contain a
checked path. This is a replay accounting bound. The live retry
deduplicates contacts and caps the second batch at 12 options, so the
pair count does not independently validate the runtime retry.
Replaying the two selected replacement batches with cross-batch
deduplication and the 12-option retry cap recovered all four routes.
The planner selected retry option 2 in each case. See
`.cache/offline-bounded-retry.log`.

Execute previously checked transit and insertion before grasping, then
planned the loaded lift after closing. Execute now uses the existing
Preview planner to check the loaded route before dispatching the approach.
An unreachable candidate leaves the jaws open while the search continues.
The loaded route is still planned from measured feedback after closure.
A gateway regression runs the pickup search with a rejected first loaded
lift and confirms that only the second candidate reaches dispatch.
The native planner took 6.30 seconds to reject the first direction's
seven-option archived failing batch. That measures the batch replay,
not the Execute overhead per candidate.
See `.cache/offline-preflight-timing.log`.

Timing one candidate at a time with the same native advisory planner
used by Execute took 0.24–0.38 s for pregrasp IK rejection, 2.24–2.28 s
for loaded-lift rejection, and 2.36–2.38 s for a full successful route.
These timings exclude RPC and Execute's separate live transit planning.
See `.cache/offline-execute-option-timing.log`.

The pinned GPU model produced new proposals from archived D435i apple clouds
and replayed YOLOE masks. On the difficult folded-holdout view, 1,600 draws
with a 0.70 confidence floor found usable geometry in zero of ten seeded
passes. Applying a 0.55 floor to the same sampled populations found geometry
in all ten and strict opposing-contact support in nine. The calibrated native
planner checked 18 of 20 complete +5 cm X and −5 cm Y routes. Both failures
belonged to one seed's loaded Cartesian lift.

Four additional archived views, each with three new seeds, produced usable
geometry in 7 of 12 passes at 0.70 and 12 of 12 at 0.55. The 0.55 results
included strict opposing-contact support in 11 passes and 22 of 24 full
native placement paths. The two failed paths shared one loaded lift.
Shorter lifts recovered one of two similar failures in the folded view
while exposing joint-limit and placement failures on the others. The
original 100 mm lift distance stays in the profile. Warm inference took
roughly 1.1 seconds for 1,600 draws, versus about 0.6 seconds for 800. The
bench profile now uses 1,600 draws and a 0.55 confidence floor. Jaw fit,
approach clearance, native joint limits, and attained-contact verification
remain the deciding checks. See `.cache/offline-rgbd-graspgen-thresholds.log`,
`.cache/offline-rgbd-graspgen-sweep-planning.log`, and
`.cache/offline-rgbd-graspgen-heldout-planning.log`.

The late provisional closure was from a 66.6-degree fallback approach.
It captured 25.9% of visible points, barely above the 25% floor, with a
22.6 mm inferred closing span and no support points on one observed side.
The photographed 21:51 lift used a 26.6-degree grasp, 40.8% capture, and a
50.8 mm inferred span. Both lacked fitted normal support on one side in
the single camera view. The difference supports prioritizing robust
capture, but the sample is too small to set a universal aperture threshold.

## Remaining verification

- Preserve the active calibration profile and independent D435i evidence
  with each run. Use planned joints, attained joints, and actual jaw TCP
  landmarks to separate tracking from calibration.
- Record actual jaw aperture and timestamp throughout close, lift, and
  hold. Verify retention before starting loaded transit. On the bench,
  measure grip force and apple movement before attributing the result
  to grip current or friction.
- Verify the resolved Reset path after a lost grip, including duplicate
  jaw feedback and an E-stop during closure. Distinguish ordinary E-stop
  recovery from a CAN feedback fault or thermal pause.
- Prove pickup, loaded transit, release and approximately 5 cm physical
  displacement using synchronized RGB-D. Planner, mocked WebXR, and
  synthetic hold signals cannot certify those physical effects.

Local evidence: `.cache/offline-pick-placement-{archive,logs,relocated,rotation,trial}.log`,
`.cache/attained-contact-scaled-report.json`, and the runtime `main.jsonl`
files named in [the Reset incident log](Reset-lock-2026-11-28.md).

## Endpoint holding and measured contact

The protected trajectory task commands its final sample until all joints
are within 0.02 rad for 0.5 s. Eight of eleven recorded approach endpoints
were within that per-joint band, while their encoder-derived TCP errors
ranged from 4.0 to 10.6 mm. Future probes should capture endpoint-holding
status alongside commanded and measured joints. The settling failure
record now includes the last fresh joint positions and velocities even
when detailed trace retrieval fails after task retirement.

Ten of those eleven contacts reported completion less than 0.5 s after
the native spline said it completed. Three had a joint-2 residual beyond
the native 0.02 rad band. The outer AR operation could cancel the still
holding native task while reporting success from its broader pose window.
Task-bound execution now gives the native holder a bounded chance to finish
before accepting a usable measured residual. See
`.cache/contact-native-completion-intervals.log`.

Reprojecting the apple's visible red surface from the saved 21:51 before
and after depth frames gave a median displacement of approximately
−55 mm world X and −51 mm world Y. The requested displacement was +50 mm
world X. This surface estimate is sensitive to apple rotation, but it
distinguishes that failed run from the commanded release even though the
apple moved by more than 50 mm overall. For the ten-attempt series, record
signed horizontal error relative to the target and verify controlled
release before counting a success.
